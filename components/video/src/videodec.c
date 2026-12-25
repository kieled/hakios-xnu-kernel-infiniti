/*
 * libhakios-videodec.dylib (2026-12-01): software H.264 + HEVC decoding for VideoToolbox on iOS 27.
 *
 * iOS 27's VideoToolbox has only the hardware decoders for 'avc1' and 'hvc1' (AppleAVD, AppleD5500): this phone has
 * neither, so every H.264/HEVC video failed to decode (Photos, Safari, apps). A process may register a decoder of its own
 * for a codec (VTRegisterVideoDecoder, as WebKit does for VP9 with libvpx: WebKitVP9Decoder.cpp is the model here);
 * this library registers FFmpeg's decoders (LGPL 2.1, static: external/ffmpeg/build.sh) for both at load.
 *
 * Frames: each VTVideoDecoderFrame rides through FFmpeg as its packet's opaque (AV_CODEC_FLAG_COPY_OPAQUE), so the
 * picture of a packet is emitted for that packet's frame whenever FFmpeg gives it out (display order, after the
 * decoder's reorder delay: emitted later, the frame is reported kVTDecodeInfo_Asynchronous). Frames FFmpeg never gives
 * out (errors, parameter sets only) are emitted dropped when they fall too far behind or at a flush.
 * Pictures: 8-bit 4:2:0 -> NV12 ('420v'/'420f'), 10-bit -> 'x420'/'xf20' (bi-planar, 10 bits in the high bits).
 * Log: "hakios: video: ..." on /dev/console.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <VideoToolbox/VideoToolbox.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <mach/mach_time.h>

#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
#include <libavutil/log.h>
#include <libavutil/pixdesc.h>

#include "vtpv_wire.h"

/* ---- VideoToolbox's decoder SPI (WebKit's VTVideoDecoderSPI.h + CMBaseObjectSPI.h, for arm64: CMBaseClassVersion is
 * pointer-sized, so no alignment pad) */
typedef struct OpaqueCMBaseObject *CMBaseObjectRef;
typedef struct OpaqueCMBaseClass *CMBaseClassID;
typedef FourCharCode FigVideoCodecType;
typedef struct OpaqueVTVideoDecoder *VTVideoDecoderRef;
typedef struct OpaqueVTVideoDecoderSession *VTVideoDecoderSession;
typedef struct OpaqueVTVideoDecoderFrame *VTVideoDecoderFrame;

typedef struct {
	uintptr_t version;
	size_t derivedStorageSize;
	Boolean (*equal)(CMBaseObjectRef, CMBaseObjectRef);
	OSStatus (*invalidate)(CMBaseObjectRef);
	void (*finalize)(CMBaseObjectRef);
	CFStringRef (*copyDebugDescription)(CMBaseObjectRef);
	void *copyProperty, *setProperty, *notificationBarrier, *protocolTable;
} CMBaseClass;
typedef struct {
	const void *reserved;
	const CMBaseClass *baseClass;
} CMBaseVTable;

typedef OSStatus (*VTVideoDecoderFunction_CreateInstance)(FourCharCode, CFAllocatorRef, VTVideoDecoderRef *);
typedef struct {
	uintptr_t version;
	OSStatus (*startSession)(VTVideoDecoderRef, VTVideoDecoderSession, CMVideoFormatDescriptionRef);
	OSStatus (*decodeFrame)(VTVideoDecoderRef, VTVideoDecoderFrame, CMSampleBufferRef, VTDecodeFrameFlags, VTDecodeInfoFlags *);
	void *copySupportedPropertyDictionary, *setProperties, *copySerializableProperties;
	Boolean (*canAcceptFormatDescription)(VTVideoDecoderRef, CMVideoFormatDescriptionRef);
	OSStatus (*finishDelayedFrames)(VTVideoDecoderRef);
	void *reserved7, *reserved8, *reserved9;
} VTVideoDecoderClass;
typedef struct {
	CMBaseVTable base;
	const VTVideoDecoderClass *videoDecoderClass;
} VTVideoDecoderVTable;

extern CMBaseClassID VTVideoDecoderGetClassID(void);
extern CVPixelBufferPoolRef VTDecoderSessionGetPixelBufferPool(VTVideoDecoderSession);
extern OSStatus VTDecoderSessionSetPixelBufferAttributes(VTVideoDecoderSession, CFDictionaryRef);
extern OSStatus VTDecoderSessionEmitDecodedFrame(VTVideoDecoderSession, VTVideoDecoderFrame, OSStatus, VTDecodeInfoFlags,
    CVImageBufferRef);
extern OSStatus VTRegisterVideoDecoder(FigVideoCodecType, VTVideoDecoderFunction_CreateInstance);
extern OSStatus CMDerivedObjectCreate(CFAllocatorRef, const CMBaseVTable *, CMBaseClassID, CMBaseObjectRef *);
extern void *CMBaseObjectGetDerivedStorage(CMBaseObjectRef);

/* ---- log */
static int console = -1;
static const char *me = "?";

static void
vsay(const char *format, va_list ap)
{
	char line[400];
	int n = snprintf(line, sizeof(line), "hakios: video: %s[%d]: ", me, getpid());

	if (n < 0) {
		n = 0;
	}
	if ((size_t)n >= sizeof(line) - 2u) {
		n = (int)sizeof(line) - 2;
	} else {
		int m = vsnprintf(line + n, sizeof(line) - (size_t)n, format, ap);
		if (m > 0) {
			n += m;
		}
		if (n > (int)sizeof(line) - 2) {
			n = (int)sizeof(line) - 2;
		}
	}
	line[n++] = '\n';
	if (console >= 0) {
		(void)write(console, line, (size_t)n);
	}
}

static void __attribute__((format(printf, 1, 2)))
say(const char *format, ...)
{
	va_list ap;

	va_start(ap, format);
	vsay(format, ap);
	va_end(ap);
}

/* (vtparavirt.c: VideoToolbox's paravirtualized decoders, answered here by FFmpeg too) */
void vtpv_start(void);
void photos_save_start(void);
void vtpv_say(const char *format, ...) __attribute__((format(printf, 1, 2)));

void
vtpv_say(const char *format, ...)
{
	va_list ap;

	va_start(ap, format);
	vsay(format, ap);
	va_end(ap);
}

static const char *
fourcc(uint32_t c, char out[5])
{
	out[0] = (char)(c >> 24);
	out[1] = (char)(c >> 16);
	out[2] = (char)(c >> 8);
	out[3] = (char)c;
	out[4] = 0;
	return out;
}

/* ---- one decoder */
#define PENDING_MAX 48          /* frames FFmpeg has not given out yet, before the oldest is given up as dropped */

struct pending {
	VTVideoDecoderFrame frame;
	uint64_t serial;
};

struct decoder {
	pthread_mutex_t lock;
	bool lock_made;
	VTVideoDecoderSession session;
	AVCodecContext *ctx;
	AVPacket *packet;
	AVFrame *picture;
	FourCharCode codec;
	/* the frames sent and not yet emitted, in the order sent */
	struct pending pending[PENDING_MAX];
	int npending;
	uint64_t serial;
	/* the pool's format */
	OSType format;
	int width, height;
	CVPixelBufferPoolRef pool;
	/* the decode call being made (emitting its own frame within it: not asynchronous) */
	VTVideoDecoderFrame current;
	bool current_emitted;
	/* counts */
	uint64_t decoded, dropped, failed;
	uint64_t busy_ticks;
	int said;
};

static struct decoder *
decoder_of(VTVideoDecoderRef ref)
{
	return CMBaseObjectGetDerivedStorage((CMBaseObjectRef)ref);
}

static void
emit(struct decoder *d, VTVideoDecoderFrame frame, OSStatus status, VTDecodeInfoFlags flags, CVPixelBufferRef pb)
{
	if (frame == d->current) {
		d->current_emitted = true;
	} else {
		flags |= kVTDecodeInfo_Asynchronous;
	}
	VTDecoderSessionEmitDecodedFrame(d->session, frame, status, flags, pb);
}

/* `frame' leaves the pending list: whether it was there */
static bool
unpend(struct decoder *d, VTVideoDecoderFrame frame)
{
	for (int i = 0; i < d->npending; i++) {
		if (d->pending[i].frame == frame) {
			memmove(&d->pending[i], &d->pending[i + 1], sizeof(d->pending[0]) * (size_t)(d->npending - i - 1));
			d->npending--;
			return true;
		}
	}
	return false;
}

static void
drop_all_pending(struct decoder *d)
{
	for (int i = 0; i < d->npending; i++) {
		emit(d, d->pending[i].frame, noErr, kVTDecodeInfo_FrameDropped, NULL);
		d->dropped++;
	}
	d->npending = 0;
}

static CFDictionaryRef
pixel_attributes(OSType format, int width, int height)
{
	int32_t f = (int32_t)format, w = width, h = height;
	CFNumberRef nf = CFNumberCreate(NULL, kCFNumberSInt32Type, &f);
	CFNumberRef nw = CFNumberCreate(NULL, kCFNumberSInt32Type, &w);
	CFNumberRef nh = CFNumberCreate(NULL, kCFNumberSInt32Type, &h);
	CFDictionaryRef surface = CFDictionaryCreate(NULL, NULL, NULL, 0, &kCFTypeDictionaryKeyCallBacks,
	    &kCFTypeDictionaryValueCallBacks);
	const void *keys[] = { kCVPixelBufferPixelFormatTypeKey, kCVPixelBufferWidthKey, kCVPixelBufferHeightKey,
	    kCVPixelBufferIOSurfacePropertiesKey };
	const void *values[] = { nf, nw, nh, surface };
	CFDictionaryRef d = CFDictionaryCreate(NULL, keys, values, 4, &kCFTypeDictionaryKeyCallBacks,
	    &kCFTypeDictionaryValueCallBacks);

	CFRelease(nf); CFRelease(nw); CFRelease(nh); CFRelease(surface);
	return d;
}

static CVPixelBufferRef
make_buffer(struct decoder *d, OSType format, int width, int height)
{
	CVPixelBufferRef pb = NULL;
	char cc[5];

	if (d->pool == NULL || d->format != format || d->width != width || d->height != height) {
		CFDictionaryRef attributes = pixel_attributes(format, width, height);
		OSStatus err = VTDecoderSessionSetPixelBufferAttributes(d->session, attributes);

		CFRelease(attributes);
		if (d->pool != NULL) {
			CFRelease(d->pool);
		}
		d->pool = VTDecoderSessionGetPixelBufferPool(d->session);
		if (d->pool != NULL) {
			CFRetain(d->pool);
		}
		d->format = format;
		d->width = width;
		d->height = height;
		say("%s %dx%d: pool %p (attributes %d)", fourcc(format, cc), width, height, (void *)d->pool, (int)err);
	}
	if (d->pool != NULL && CVPixelBufferPoolCreatePixelBuffer(NULL, d->pool, &pb) == kCVReturnSuccess) {
		return pb;
	}
	/* (no pool from the session: a buffer of our own) */
	CFDictionaryRef attributes = pixel_attributes(format, width, height);
	CVReturn r = CVPixelBufferCreate(NULL, (size_t)width, (size_t)height, format, attributes, &pb);

	CFRelease(attributes);
	return r == kCVReturnSuccess ? pb : NULL;
}

/* FFmpeg's planar picture into the bi-planar buffer */
static bool
fill(CVPixelBufferRef pb, const AVFrame *p, int depth)
{
	if (p == NULL || p->data[0] == NULL || p->data[1] == NULL || p->data[2] == NULL) {
		return false;
	}
	if (CVPixelBufferLockBaseAddress(pb, 0) != kCVReturnSuccess) {
		return false;
	}
	if (CVPixelBufferGetPlaneCount(pb) < 2) {
		CVPixelBufferUnlockBaseAddress(pb, 0);
		return false;
	}
	uint8_t *y = CVPixelBufferGetBaseAddressOfPlane(pb, 0);
	uint8_t *uv = CVPixelBufferGetBaseAddressOfPlane(pb, 1);
	size_t ys = CVPixelBufferGetBytesPerRowOfPlane(pb, 0);
	size_t uvs = CVPixelBufferGetBytesPerRowOfPlane(pb, 1);
	size_t pw = CVPixelBufferGetWidthOfPlane(pb, 0);
	size_t ph = CVPixelBufferGetHeightOfPlane(pb, 0);
	size_t uvw = CVPixelBufferGetWidthOfPlane(pb, 1);
	size_t uvh = CVPixelBufferGetHeightOfPlane(pb, 1);
	int w = 0, h = 0, cw = 0, ch = 0;

	if (y == NULL || uv == NULL ||
	    !vtpv_check_yuv_plane_bounds(p->width, p->height, depth,
	        p->linesize[0], p->linesize[1], p->linesize[2],
	        pw, ph, ys, uvw, uvh, uvs, &w, &h, &cw, &ch)) {
		CVPixelBufferUnlockBaseAddress(pb, 0);
		return false;
	}
	if (depth == 8) {
		for (int r = 0; r < h; r++) {
			memcpy(y + ys * (size_t)r, p->data[0] + p->linesize[0] * (ptrdiff_t)r, (size_t)w);
		}
		for (int r = 0; r < ch; r++) {
			const uint8_t *u = p->data[1] + p->linesize[1] * (ptrdiff_t)r;
			const uint8_t *v = p->data[2] + p->linesize[2] * (ptrdiff_t)r;
			uint8_t *o = uv + uvs * (size_t)r;

			for (int x = 0; x < cw; x++) {
				o[2 * x] = u[x];
				o[2 * x + 1] = v[x];
			}
		}
	} else {
		int shift = 16 - depth;

		for (int r = 0; r < h; r++) {
			const uint16_t *s = (const uint16_t *)(p->data[0] + p->linesize[0] * (ptrdiff_t)r);
			uint16_t *o = (uint16_t *)(y + ys * (size_t)r);

			for (int x = 0; x < w; x++) {
				o[x] = (uint16_t)(s[x] << shift);
			}
		}
		for (int r = 0; r < ch; r++) {
			const uint16_t *u = (const uint16_t *)(p->data[1] + p->linesize[1] * (ptrdiff_t)r);
			const uint16_t *v = (const uint16_t *)(p->data[2] + p->linesize[2] * (ptrdiff_t)r);
			uint16_t *o = (uint16_t *)(uv + uvs * (size_t)r);

			for (int x = 0; x < cw; x++) {
				o[2 * x] = (uint16_t)(u[x] << shift);
				o[2 * x + 1] = (uint16_t)(v[x] << shift);
			}
		}
	}
	CVPixelBufferUnlockBaseAddress(pb, 0);
	return true;
}

/* the pictures FFmpeg has ready, each emitted for its own frame */
static void
receive(struct decoder *d)
{
	for (;;) {
		int r = avcodec_receive_frame(d->ctx, d->picture);

		if (r < 0) {
			if (r != AVERROR(EAGAIN) && r != AVERROR_EOF) {
				say("receive_frame %d", r);
			}
			return;
		}
		VTVideoDecoderFrame frame = d->picture->opaque;
		bool known = frame != NULL && unpend(d, frame);
		const AVPixFmtDescriptor *desc = av_pix_fmt_desc_get(d->picture->format);
		int depth = desc != NULL ? desc->comp[0].depth : 0;
		bool full = d->picture->color_range == AVCOL_RANGE_JPEG || d->picture->format == AV_PIX_FMT_YUVJ420P;
		bool ok420 = desc != NULL && desc->log2_chroma_w == 1 && desc->log2_chroma_h == 1 && desc->nb_components == 3 &&
		    (desc->flags & AV_PIX_FMT_FLAG_PLANAR) && (depth == 8 || depth == 10);

		if (!known) {
			say("a picture for no frame we know (%p): not shown", (void *)frame);
			av_frame_unref(d->picture);
			continue;
		}
		if (!ok420) {
			if (d->said++ < 5) {
				say("picture format %s not handled: dropped", desc != NULL ? desc->name : "?");
			}
			emit(d, frame, kVTVideoDecoderBadDataErr, 0, NULL);
			d->failed++;
			av_frame_unref(d->picture);
			continue;
		}
		OSType format = depth == 8 ? (full ? kCVPixelFormatType_420YpCbCr8BiPlanarFullRange :
		    kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange) : (full ? kCVPixelFormatType_420YpCbCr10BiPlanarFullRange :
		    kCVPixelFormatType_420YpCbCr10BiPlanarVideoRange);
		CVPixelBufferRef pb = make_buffer(d, format, d->picture->width, d->picture->height);

		if (pb != NULL && fill(pb, d->picture, depth)) {
			emit(d, frame, noErr, 0, pb);
			if (d->decoded++ == 0) {
				say("first picture %dx%d %s", d->picture->width, d->picture->height, desc->name);
			}
		} else {
			emit(d, frame, kVTAllocationFailedErr, 0, NULL);
			d->failed++;
		}
		if (pb != NULL) {
			CFRelease(pb);
		}
		av_frame_unref(d->picture);
	}
}

static void
release_decoder_resources(struct decoder *d)
{
	avcodec_free_context(&d->ctx);
	d->npending = 0;
	av_packet_free(&d->packet);
	av_frame_free(&d->picture);
	if (d->pool != NULL) {
		CFRelease(d->pool);
		d->pool = NULL;
	}
}

static OSStatus
start_session(VTVideoDecoderRef ref, VTVideoDecoderSession session, CMVideoFormatDescriptionRef description)
{
	struct decoder *d = decoder_of(ref);
	char cc[5];
	OSStatus err = noErr;

	if (d == NULL || description == NULL) {
		return kVTParameterErr;
	}
	if (d->lock_made) {
		pthread_mutex_lock(&d->lock);
	}
	release_decoder_resources(d);
	d->session = session;
	d->codec = CMFormatDescriptionGetMediaSubType(description);
	CMVideoDimensions dim = CMVideoFormatDescriptionGetDimensions(description);
	const AVCodec *codec = avcodec_find_decoder(d->codec == kCMVideoCodecType_H264 ? AV_CODEC_ID_H264 : AV_CODEC_ID_HEVC);

	d->ctx = codec != NULL ? avcodec_alloc_context3(codec) : NULL;
	d->packet = av_packet_alloc();
	d->picture = av_frame_alloc();
	if (d->ctx == NULL || d->packet == NULL || d->picture == NULL) {
		say("start %s: no FFmpeg decoder", fourcc(d->codec, cc));
		err = kVTVideoDecoderMalfunctionErr;
		goto fail;
	}
	/* the configuration record (avcC / hvcC) as FFmpeg's extradata: the samples are then length-prefixed, as here */
	CFDictionaryRef atoms = CMFormatDescriptionGetExtension(description,
	    kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms);
	CFDataRef record = NULL;

	if (atoms != NULL && CFGetTypeID(atoms) == CFDictionaryGetTypeID()) {
		record = CFDictionaryGetValue(atoms, d->codec == kCMVideoCodecType_H264 ? CFSTR("avcC") : CFSTR("hvcC"));
	}
	if (record != NULL && CFGetTypeID(record) == CFDataGetTypeID() && CFDataGetLength(record) > 0) {
		CFIndex rec_len = CFDataGetLength(record);
		if (rec_len > (CFIndex)VTPV_MAX_EXTRADATA_BYTES) {
			err = kVTVideoDecoderBadDataErr;
			goto fail;
		}
		size_t n = (size_t)rec_len;

		d->ctx->extradata = av_mallocz(n + AV_INPUT_BUFFER_PADDING_SIZE);
		if (d->ctx->extradata == NULL) {
			err = kVTAllocationFailedErr;
			goto fail;
		}
		memcpy(d->ctx->extradata, CFDataGetBytePtr(record), n);
		d->ctx->extradata_size = (int)n;
	} else {
		say("start %s: no configuration record (Annex B samples?)", fourcc(d->codec, cc));
	}
	d->ctx->width = dim.width;
	d->ctx->height = dim.height;
	d->ctx->flags |= AV_CODEC_FLAG_COPY_OPAQUE;
	/*
	 * Every picture out as soon as it is decoded, in decode order (as Apple's hardware decoders): VideoToolbox's
	 * clients wait for the first picture before sending more (all64/all65 12-01, YouTube in videocodecd: one packet,
	 * no picture, nothing more). AV_CODEC_FLAG_LOW_DELAY is OUR FFmpeg's decode order (external/ffmpeg/ffmpeg-n7.1.patch),
	 * not upstream's (which drops out-of-order pictures). Frame threads would hold pictures back too: slices only.
	 */
	d->ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
	d->ctx->thread_count = 4;
	d->ctx->thread_type = FF_THREAD_SLICE;
	int r = avcodec_open2(d->ctx, codec, NULL);

	say("start %s %dx%d record %ld bytes: open %d (%d threads)", fourcc(d->codec, cc), dim.width, dim.height,
	    record != NULL ? (long)CFDataGetLength(record) : -1L, r, d->ctx->thread_count);
	if (r < 0) {
		err = kVTVideoDecoderMalfunctionErr;
		goto fail;
	}
	if (d->lock_made) {
		pthread_mutex_unlock(&d->lock);
	}
	return noErr;
fail:
	release_decoder_resources(d);
	d->session = NULL;
	if (d->lock_made) {
		pthread_mutex_unlock(&d->lock);
	}
	return err;
}

static OSStatus
decode_frame(VTVideoDecoderRef ref, VTVideoDecoderFrame frame, CMSampleBufferRef sample, VTDecodeFrameFlags flags,
    VTDecodeInfoFlags *info)
{
	struct decoder *d = decoder_of(ref);
	OSStatus status = noErr;

	if (info != NULL) {
		*info = 0;
	}
	if (d == NULL || d->ctx == NULL) {
		return kVTParameterErr;
	}
	CMBlockBufferRef block = CMSampleBufferGetDataBuffer(sample);
	size_t size = block != NULL ? CMBlockBufferGetDataLength(block) : 0;

	pthread_mutex_lock(&d->lock);
	uint64_t t0 = mach_absolute_time();

	d->current = frame;
	d->current_emitted = false;
	if (d->serial == 0) {
		say("first decode: %zu bytes, flags 0x%x", size, (unsigned)flags);
	}
	if (size == 0 || size > VTPV_MAX_FRAME_BYTES || av_new_packet(d->packet, (int)size) < 0 ||
	    CMBlockBufferCopyDataBytes(block, 0, size, d->packet->data) != kCMBlockBufferNoErr) {
		av_packet_unref(d->packet);
		emit(d, frame, kVTVideoDecoderBadDataErr, 0, NULL);
		d->failed++;
		goto out;
	}
	CMTime pts = CMSampleBufferGetPresentationTimeStamp(sample);
	d->packet->pts = CMTIME_IS_VALID(pts) ? pts.value : AV_NOPTS_VALUE;
	d->packet->opaque = frame;
	if (CMSampleBufferGetNumSamples(sample) > 0) {
		CFArrayRef att = CMSampleBufferGetSampleAttachmentsArray(sample, false);
		CFDictionaryRef a = att != NULL && CFArrayGetCount(att) > 0 ? CFArrayGetValueAtIndex(att, 0) : NULL;

		if (a == NULL || !CFDictionaryContainsKey(a, kCMSampleAttachmentKey_NotSync)) {
			d->packet->flags |= AV_PKT_FLAG_KEY;
		}
	}
	/* the oldest frame given up when too many wait */
	if (d->npending == PENDING_MAX) {
		emit(d, d->pending[0].frame, noErr, kVTDecodeInfo_FrameDropped, NULL);
		d->dropped++;
		memmove(&d->pending[0], &d->pending[1], sizeof(d->pending[0]) * (PENDING_MAX - 1));
		d->npending--;
	}
	d->pending[d->npending++] = (struct pending){ frame, ++d->serial };
	bool key = (d->packet->flags & AV_PKT_FLAG_KEY) != 0;
	int r = avcodec_send_packet(d->ctx, d->packet);

	if (r == AVERROR(EAGAIN)) {
		/* (FFmpeg full: take its pictures, then again) */
		receive(d);
		r = avcodec_send_packet(d->ctx, d->packet);
	}
	av_packet_unref(d->packet);
	if (r < 0 && r != AVERROR(EAGAIN)) {
		if (d->failed++ < 5) {
			say("send_packet %d (%zu bytes)", r, size);
		}
		if (unpend(d, frame)) {
			emit(d, frame, kVTVideoDecoderBadDataErr, 0, NULL);
		}
	}
	receive(d);
	if (d->serial <= 8) {
		say("decode %llu: %zu bytes, flags 0x%x, key %d: send %d; %llu pictures so far, %d waiting",
		    (unsigned long long)d->serial, size, (unsigned)flags, key, r,
		    (unsigned long long)d->decoded, d->npending);
	}
out:
	if (info != NULL && !d->current_emitted) {
		*info |= kVTDecodeInfo_Asynchronous;
	}
	d->current = NULL;
	d->busy_ticks += mach_absolute_time() - t0;
	if (d->serial % 600 == 0) {
		mach_timebase_info_data_t tb;

		mach_timebase_info(&tb);
		say("%llu frames: %llu shown, %llu dropped, %llu failed, %.2f ms each", (unsigned long long)d->serial,
		    (unsigned long long)d->decoded, (unsigned long long)d->dropped, (unsigned long long)d->failed,
		    (double)d->busy_ticks * tb.numer / tb.denom / 1e6 / 600);
		d->busy_ticks = 0;
	}
	pthread_mutex_unlock(&d->lock);
	return status;
}

static OSStatus
finish_delayed(VTVideoDecoderRef ref)
{
	struct decoder *d = decoder_of(ref);

	if (d == NULL || d->ctx == NULL) {
		return noErr;
	}
	pthread_mutex_lock(&d->lock);
	if (d->said < 8) {
		d->said++;
		say("finish delayed frames: %d waiting, %llu pictures so far", d->npending, (unsigned long long)d->decoded);
	}
	if (avcodec_send_packet(d->ctx, NULL) >= 0) {
		receive(d);
	}
	drop_all_pending(d);
	avcodec_flush_buffers(d->ctx);
	pthread_mutex_unlock(&d->lock);
	return noErr;
}

static Boolean
can_accept(VTVideoDecoderRef ref, CMVideoFormatDescriptionRef description)
{
	struct decoder *d = decoder_of(ref);

	return d != NULL && CMFormatDescriptionGetMediaSubType(description) == d->codec;
}

static OSStatus
invalidate(CMBaseObjectRef object)
{
	struct decoder *d = CMBaseObjectGetDerivedStorage(object);

	if (d == NULL) {
		return noErr;
	}
	if (d->lock_made) {
		pthread_mutex_lock(&d->lock);
	}
	if (d->ctx != NULL) {
		say("end: %llu frames, %llu shown, %llu dropped, %llu failed", (unsigned long long)d->serial,
		    (unsigned long long)d->decoded, (unsigned long long)d->dropped, (unsigned long long)d->failed);
	}
	release_decoder_resources(d);
	if (d->lock_made) {
		pthread_mutex_unlock(&d->lock);
	}
	return noErr;
}

static void
finalize(CMBaseObjectRef object)
{
	struct decoder *d = CMBaseObjectGetDerivedStorage(object);

	invalidate(object);
	if (d != NULL && d->lock_made) {
		pthread_mutex_destroy(&d->lock);
		d->lock_made = false;
	}
}

static CFStringRef
describe(CMBaseObjectRef object)
{
	(void)object;
	return CFSTR("HakiOS software decoder (FFmpeg)");
}

static const CMBaseClass base_class = {
	.version = 1,
	.derivedStorageSize = sizeof(struct decoder),
	.invalidate = invalidate,
	.finalize = finalize,
	.copyDebugDescription = describe,
};
static const VTVideoDecoderClass decoder_class = {
	.version = 1,
	.startSession = start_session,
	.decodeFrame = decode_frame,
	.canAcceptFormatDescription = can_accept,
	.finishDelayedFrames = finish_delayed,
};
static const VTVideoDecoderVTable vtable = { { NULL, &base_class }, &decoder_class };

static OSStatus
create(FourCharCode codec, CFAllocatorRef allocator, VTVideoDecoderRef *out)
{
	VTVideoDecoderRef ref = NULL;
	char cc[5];

	if (out == NULL) {
		return kVTParameterErr;
	}
	OSStatus err = CMDerivedObjectCreate(allocator, &vtable.base, VTVideoDecoderGetClassID(), (CMBaseObjectRef *)&ref);

	say("create %s: %d", fourcc(codec, cc), (int)err);
	if (ref == NULL) {
		return err != noErr ? err : kVTAllocationFailedErr;
	}
	if (err != noErr) {
		CFRelease(ref);
		ref = NULL;
	} else {
		struct decoder *d = decoder_of(ref);

		memset(d, 0, sizeof(*d));
		pthread_mutex_init(&d->lock, NULL);
		d->lock_made = true;
		d->codec = codec;
	}
	*out = ref;
	return err;
}

static void
ffmpeg_log(void *avcl, int level, const char *format, va_list ap)
{
	static int lines;
	char line[300];

	(void)avcl;
	if (level > AV_LOG_ERROR || lines >= 40) {
		return;
	}
	lines++;
	vsnprintf(line, sizeof(line), format, ap);
	line[strcspn(line, "\n")] = 0;
	say("ffmpeg: %s", line);
}

__attribute__((constructor)) static void
start(void)
{
	const char *name = getprogname();

	me = name != NULL ? name : "?";
	console = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
	if (access("/private/var/tmp/video-off", F_OK) == 0) {
		say("off (/private/var/tmp/video-off)");
		return;
	}
	av_log_set_callback(ffmpeg_log);
	/* (first: VideoToolbox asks for the paravirtual host once, and registering a decoder can be what makes it ask) */
	vtpv_start();
	OSStatus h264 = VTRegisterVideoDecoder(kCMVideoCodecType_H264, create);
	OSStatus hevc = VTRegisterVideoDecoder(kCMVideoCodecType_HEVC, create);

	say("registered avc1 %d, hvc1 %d", (int)h264, (int)hevc);
	if (strcmp(me, "assetsd") == 0) {
		photos_save_start();   /* screen recordings into Photos (photos_save.c) */
	}
}
