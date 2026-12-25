/*
 * vtparavirt.c (2026-12-18): VideoToolbox's paravirtualized decoders, answered inside the process, by FFmpeg.
 *
 * iOS 27's VideoToolbox carries the guest half of the video codecs Apple's virtual machines offer
 * (ParavirtualizedVideoDecoder_*): once VTParavirtualizationIsRunningInGuest says yes, it asks the host for its decoder
 * list and registers each entry as "paravirtualized:<ID>" at the rating the host gives (400, above every other decoder),
 * reporting it as a hardware decoder. Its transport is VideoToolboxParavirtualizationSupport.framework, four functions:
 *   VTParavirtualizationGuestSupportSetUpWithHandlers(alloc, deliver, release)   0 = a host is there
 *       alloc(capacity, &object, &bytes): a container for one message from the host; deliver(object, length) hands it to
 *       VideoToolbox; release(object) lets it go (the framework's own queue-drain loop, read from the 24A437/24B119 dyld cache)
 *   VTParavirtualizationGuestSupportRegisterGuestUUID(uuid) / DeregisterGuestUUID(uuid)
 *   VTParavirtualizationGuestSupportSendRawMessageToHost(segments, count, surfaces, surfaceCount)
 *       segments = { pointer, length } pairs making one message; surfaces = IOSurfaceRefs that go with it
 * Here those four are taken over (their first instructions patched), and the host is this library, in the same process: what UniXNU's QcomIris does in its
 * kernel (VtHost.cpp, BSD-2-Clause-Patent, for its iris VPU) -- the message set and its parameters are taken from there:
 *   decs   the decoder list (,dec a property list, ,ver 6)        +dec  an instance (,err ,ver ,hin)
 *   dset dmul  taken          dsup/dcop  UsingHardwareAcceleratedVideoDecoder, true
 *   dsta   the format (,fds a QuickTime ImageDescription with avcC/hvcC): FFmpeg opened; Dpba (the pixel buffers to make) sent
 *   dfrm   a frame (,frm its ID, ,sbf a sample buffer whose sdat atom is the length-prefixed sample, ,dfl bit 0 = asynchronous)
 *   dfin   every frame given so far out, then answered        dinv  the session ended       -dec  the instance gone
 *   Dbuf   ours: a pixel buffer for a frame (the guest's reply carries its UUID and its IOSurface)
 *   Demt   ours: the frame, decoded into that pixel buffer (,inf bit 1 = dropped)
 * Decoding runs on a thread of each session's: the guest holds its lock across a send, and a Dbuf must be answered
 * through another send, so nothing the guest must answer is waited for on its own thread.
 * The wire format and message set follow UniXNU's QcomIris/kernel/VtWire.h and VtHost.cpp (SPDX-License-Identifier:
 * BSD-2-Clause-Patent; github.com/UniXNU/UniXNU).
 * Optional H.264 encoder gated behind HAKIOS_HAVE_OPENH264 (Cisco OpenH264, BSD-2-Clause).
 * Off with /private/var/tmp/vtpv-off (VideoToolbox then keeps its own decoders and ours registered by videodec.c).
 * Log: "hakios: video: paravirtual ..." on /dev/console.
 */
#include <Block.h>
#include <dlfcn.h>
#include <libkern/OSCacheControl.h>
#include <mach/mach.h>
#include <ptrauth.h>
#include <CoreFoundation/CoreFoundation.h>
#include <IOSurface/IOSurfaceRef.h>
#include <dispatch/dispatch.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
#include <libavutil/pixdesc.h>

#ifdef HAKIOS_HAVE_OPENH264
#include <wels/codec_api.h>
#endif

#include "vtpv_wire.h"

void vtpv_say(const char *format, ...) __attribute__((format(printf, 1, 2)));   /* videodec.c's console line */

#define CC VTPV_CC
#define HEADER_BYTES VTPV_HEADER_BYTES
#define FLAG_REQUEST VTPV_FLAG_REQUEST
#define FLAG_HOST_REQUEST VTPV_FLAG_HOST_REQUEST
#define FLAG_REPLY VTPV_FLAG_REPLY
#define FLAG_GUEST_REPLY VTPV_FLAG_GUEST_REPLY

/* a property list parameter, as a binary property list */
static void
w_plist(struct vtpv_writer *w, uint32_t key, CFPropertyListRef plist)
{
	CFDataRef data = plist != NULL ? CFPropertyListCreateData(NULL, plist, kCFPropertyListBinaryFormat_v1_0, 0, NULL) : NULL;

	if (data == NULL) {
		w->failed = true;
		return;
	}
	CFIndex len = CFDataGetLength(data);
	if (len < 0 || (uint64_t)len > VTPV_MAX_MSG_BYTES - 16u) {
		w->failed = true;
		CFRelease(data);
		return;
	}
	vtpv_w_para(w, key, CC('=', 'p', 'l', 's'), CFDataGetBytePtr(data), (uint32_t)len);
	CFRelease(data);
}

/* ---- the guest's side: its handlers, and the queue messages go to it on */
typedef int (^alloc_block)(size_t capacity, void **object, void **bytes);   /* (size_t: the framework passes 16384 in x0) */
typedef int (^deliver_block)(void *object, size_t length);
typedef void (^release_block)(void *object);

static alloc_block guest_alloc;
static deliver_block guest_deliver;
static release_block guest_release;
static dispatch_queue_t to_guest_queue;
static uint64_t sent_count, dropped_count;

/* the message written, to the guest -- always from the queue, never on the thread of the guest's own send */
static void
send_to_guest(struct vtpv_writer *w)
{
	if (w->failed || guest_alloc == NULL || w->bytes == NULL || w->length == 0) {
		free(w->bytes);
		w->bytes = NULL;
		return;
	}
	uint8_t *bytes = w->bytes;
	uint32_t length = w->length;

	w->bytes = NULL;
	dispatch_async(to_guest_queue, ^{
		void *object = NULL, *room = NULL;

		if (guest_alloc(length > 16384 ? (size_t)length : 16384, &object, &room) == 0 && room != NULL) {
			memcpy(room, bytes, length);
			guest_deliver(object, length);
			sent_count++;
		} else {
			dropped_count++;
		}
		if (object != NULL) {
			guest_release(object);
		}
		free(bytes);
	});
}

static void
reply_status(const struct vtpv_header *h, int32_t error)
{
	struct vtpv_writer w = { 0 };

	vtpv_w_header(&w, h->type, FLAG_REPLY, h->uuid, h->request);
	vtpv_w_s32(&w, CC(',', 'e', 'r', 'r'), error);
	send_to_guest(&w);
}

/* ---- sessions */
enum { ITEM_FRAME, ITEM_FINISH, ITEM_ENCODE, ITEM_ENCODE_FINISH };

struct item {
	struct item *next;
	int kind;
	int64_t frame;
	uint64_t request;       /* a synchronous frame's dfrm, or the dfin / ecfr, answered from the worker */
	bool sync;
	uint8_t *data;
	uint32_t size;
#ifdef HAKIOS_HAVE_OPENH264
	/* a frame to encode: its picture, its pixel buffer's UUID, its times (CMTime as the 'para' has it, big endian) */
	IOSurfaceRef surface;
	uint8_t uuid[16], pts[24], duration[24];
#endif
};

#define PENDING_MAX 16

struct session {
	struct session *next;
	uint8_t uuid[16];
	uint32_t codec;
	pthread_mutex_t lock;
	pthread_cond_t wake, replied_cond;
	pthread_t worker;
	bool worker_made, stopping;
	struct item *head, *tail;
	/* FFmpeg */
	AVCodecContext *ctx;
	AVPacket *packet;
	AVFrame *picture;
	int width, height, depth;
	/* frames given to FFmpeg, not out yet */
	struct { int64_t frame; uint64_t request; bool sync; } pending[PENDING_MAX];
	int npending;
	/* the host's request awaiting the guest's reply */
	uint64_t next_request, awaited;
	bool replied;
	int32_t reply_error;
	bool reply_has_uuid;
	uint8_t reply_uuid[16];
	IOSurfaceRef reply_surface;
	uint64_t dbuf_pause_until;
	/* counts */
	uint64_t frames_in, frames_out, frames_dropped;
	bool encoder;
#ifdef HAKIOS_HAVE_OPENH264
	/* an encoder's (+enc): openh264, the I420 picture it reads, the stream's parameter sets */
	bool described;
	ISVCEncoder *h264;
	uint8_t *yuv;
	uint8_t sps[256], pps[256];
	uint32_t sps_size, pps_size;
	uint32_t source_format;
	uint64_t encode_us, bytes_out;
	int want_bitrate, want_key_interval;
	float want_fps, want_key_seconds;
	volatile bool settings_changed;
#endif
};

static pthread_mutex_t sessions_lock = PTHREAD_MUTEX_INITIALIZER;
static struct session *sessions;

static struct session *
find_session(const uint8_t uuid[16])
{
	for (struct session *s = sessions; s != NULL; s = s->next) {
		if (memcmp(s->uuid, uuid, 16) == 0) {
			return s;
		}
	}
	return NULL;
}

static uint64_t
now_ms(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint64_t)t.tv_sec * 1000 + (uint64_t)t.tv_nsec / 1000000;
}

static CFNumberRef
number(int64_t v)
{
	return CFNumberCreate(NULL, kCFNumberSInt64Type, &v);
}

/* a request of ours (Dbuf, Demt) and the guest's reply to it, two seconds at most; the session's lock is NOT held */
static bool
host_request(struct session *s, struct vtpv_writer *w, uint64_t request)
{
	pthread_mutex_lock(&s->lock);
	s->awaited = request;
	s->replied = false;
	s->reply_has_uuid = false;
	if (s->reply_surface != NULL) {
		CFRelease(s->reply_surface);
		s->reply_surface = NULL;
	}
	pthread_mutex_unlock(&s->lock);
	send_to_guest(w);
	pthread_mutex_lock(&s->lock);
	struct timespec deadline;
	clock_gettime(CLOCK_REALTIME, &deadline);
	deadline.tv_sec += 2;
	while (!s->replied && !s->stopping) {
		if (pthread_cond_timedwait(&s->replied_cond, &s->lock, &deadline) != 0) {
			break;
		}
	}
	bool replied = s->replied;
	s->awaited = 0;
	pthread_mutex_unlock(&s->lock);
	return replied;
}

static void
answer_frame(struct session *s, uint64_t request, int64_t frame, int32_t error, bool sync)
{
	struct vtpv_writer w = { 0 };

	(void)frame;
	vtpv_w_header(&w, CC('d', 'f', 'r', 'm'), FLAG_REPLY, s->uuid, request);
	vtpv_w_s32(&w, CC(',', 'e', 'r', 'r'), error);
	vtpv_w_u32(&w, CC(',', 'i', 'n', 'f'), sync ? 0 : 1);
	send_to_guest(&w);
}

/* a frame handed over with no picture (dropped); a synchronous one's dfrm answered after it */
static void
hand_over_dropped(struct session *s, int64_t frame, uint64_t request, bool sync)
{
	struct vtpv_writer w = { 0 };
	uint64_t id = ++s->next_request;

	vtpv_w_header(&w, CC('D', 'e', 'm', 't'), FLAG_HOST_REQUEST, s->uuid, id);
	vtpv_w_s64(&w, CC(',', 'f', 'r', 'm'), frame);
	vtpv_w_s32(&w, CC(',', 'e', 'r', 'r'), 0);
	vtpv_w_u32(&w, CC(',', 'i', 'n', 'f'), (sync ? 0 : 1) | 2);
	s->frames_dropped++;
	if (sync) {
		host_request(s, &w, id);
		answer_frame(s, request, frame, 0, true);
	} else {
		send_to_guest(&w);
	}
}

/* FFmpeg's planar picture into the guest's bi-planar surface (420v, or x420 for 10 bits) */
static bool
copy_into(IOSurfaceRef surface, const AVFrame *p, int depth)
{
	if (p == NULL || p->data[0] == NULL || p->data[1] == NULL || p->data[2] == NULL) {
		return false;
	}
	if (IOSurfaceLock(surface, 0, NULL) != 0) {
		return false;
	}
	if (IOSurfaceGetPlaneCount(surface) < 2) {
		IOSurfaceUnlock(surface, 0, NULL);
		return false;
	}
	uint8_t *y = IOSurfaceGetBaseAddressOfPlane(surface, 0);
	uint8_t *uv = IOSurfaceGetBaseAddressOfPlane(surface, 1);
	size_t ys = IOSurfaceGetBytesPerRowOfPlane(surface, 0);
	size_t uvs = IOSurfaceGetBytesPerRowOfPlane(surface, 1);
	size_t pw = IOSurfaceGetWidthOfPlane(surface, 0);
	size_t ph = IOSurfaceGetHeightOfPlane(surface, 0);
	size_t uvw = IOSurfaceGetWidthOfPlane(surface, 1);
	size_t uvh = IOSurfaceGetHeightOfPlane(surface, 1);
	int w = 0, h = 0, cw = 0, ch = 0;

	if (y == NULL || uv == NULL ||
	    !vtpv_check_yuv_plane_bounds(p->width, p->height, depth,
	        p->linesize[0], p->linesize[1], p->linesize[2],
	        pw, ph, ys, uvw, uvh, uvs, &w, &h, &cw, &ch)) {
		IOSurfaceUnlock(surface, 0, NULL);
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
			const uint16_t *src = (const uint16_t *)(p->data[0] + p->linesize[0] * (ptrdiff_t)r);
			uint16_t *o = (uint16_t *)(y + ys * (size_t)r);

			for (int x = 0; x < w; x++) {
				o[x] = (uint16_t)(src[x] << shift);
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
	IOSurfaceUnlock(surface, 0, NULL);
	return true;
}

/* Dbuf for a decoded picture, the copy, then Demt */
static void
emit_picture(struct session *s, int64_t frame, uint64_t request, bool sync, const AVFrame *picture)
{
	/* only 4:2:0 planar pictures of the depth the session's surfaces were asked for (Dpba) */
	const AVPixFmtDescriptor *desc = av_pix_fmt_desc_get(picture->format);
	int depth = desc != NULL ? desc->comp[0].depth : 0;
	bool fits = desc != NULL && desc->log2_chroma_w == 1 && desc->log2_chroma_h == 1 && desc->nb_components == 3 &&
	    (desc->flags & AV_PIX_FMT_FLAG_PLANAR) && (depth == 8 || depth == 10) && (depth > 8) == (s->depth > 8);
	if (!fits || now_ms() < s->dbuf_pause_until) {
		if (!fits && s->frames_dropped < 3) {
			vtpv_say("paravirtual: picture format %s not for this session: dropped", desc != NULL ? desc->name : "?");
		}
		hand_over_dropped(s, frame, request, sync);
		return;
	}
	struct vtpv_writer w = { 0 };
	uint64_t id = ++s->next_request;

	vtpv_w_header(&w, CC('D', 'b', 'u', 'f'), FLAG_HOST_REQUEST, s->uuid, id);
	vtpv_w_s64(&w, CC(',', 'f', 'r', 'm'), frame);
	bool replied = host_request(s, &w, id);

	pthread_mutex_lock(&s->lock);
	IOSurfaceRef surface = s->reply_surface;
	s->reply_surface = NULL;
	bool good = replied && s->reply_error == 0 && s->reply_has_uuid && surface != NULL;
	uint8_t pixel_buffer[16];
	memcpy(pixel_buffer, s->reply_uuid, 16);
	int32_t error = s->reply_error;
	pthread_mutex_unlock(&s->lock);
	if (!good) {
		if (!replied) {
			s->dbuf_pause_until = now_ms() + 500;   /* each more would wait its two seconds behind it */
		}
		if (s->frames_dropped < 3) {
			vtpv_say("paravirtual: no pixel buffer for frame %lld (%s, error %d)", (long long)frame,
			    replied ? "answered" : "no answer", (int)error);
		}
		if (surface != NULL) {
			CFRelease(surface);
		}
		hand_over_dropped(s, frame, request, sync);
		return;
	}
	bool copied = copy_into(surface, picture, depth);
	CFRelease(surface);

	struct vtpv_writer e = { 0 };
	uint64_t emit = ++s->next_request;

	vtpv_w_header(&e, CC('D', 'e', 'm', 't'), FLAG_HOST_REQUEST, s->uuid, emit);
	vtpv_w_s64(&e, CC(',', 'f', 'r', 'm'), frame);
	vtpv_w_s32(&e, CC(',', 'e', 'r', 'r'), copied ? 0 : -12911);
	vtpv_w_u32(&e, CC(',', 'i', 'n', 'f'), sync ? 0 : 1);
	vtpv_w_uuid(&e, CC(',', 'u', 'u', 'i'), pixel_buffer);
	if (s->frames_out++ == 0) {
		vtpv_say("paravirtual: first picture %dx%d (%d bits)", picture->width, picture->height, s->depth);
	}
	if (sync) {
		host_request(s, &e, emit);
		answer_frame(s, request, frame, 0, true);
	} else {
		send_to_guest(&e);
	}
}

static bool
take_pending(struct session *s, int64_t frame, uint64_t *request, bool *sync)
{
	for (int i = 0; i < s->npending; i++) {
		if (s->pending[i].frame == frame) {
			*request = s->pending[i].request;
			*sync = s->pending[i].sync;
			memmove(&s->pending[i], &s->pending[i + 1], (size_t)(s->npending - i - 1) * sizeof(s->pending[0]));
			s->npending--;
			return true;
		}
	}
	return false;
}

static void
receive_pictures(struct session *s)
{
	for (;;) {
		int r = avcodec_receive_frame(s->ctx, s->picture);

		if (r < 0) {
			return;
		}
		int64_t frame = (int64_t)(intptr_t)s->picture->opaque;
		uint64_t request = 0;
		bool sync = false;

		if (take_pending(s, frame, &request, &sync)) {
			emit_picture(s, frame, request, sync, s->picture);
		}
		av_frame_unref(s->picture);
	}
}

/* the oldest frames FFmpeg never gave out, given up (dropped) past `keep` */
static void
drop_pending(struct session *s, int keep)
{
	while (s->npending > keep) {
		int64_t frame = s->pending[0].frame;
		uint64_t request = s->pending[0].request;
		bool sync = s->pending[0].sync;

		memmove(&s->pending[0], &s->pending[1], (size_t)(s->npending - 1) * sizeof(s->pending[0]));
		s->npending--;
		hand_over_dropped(s, frame, request, sync);
	}
}

static void *
worker_main(void *argument)
{
	struct session *s = argument;

	pthread_setname_np("vtpv decoder");
	for (;;) {
		pthread_mutex_lock(&s->lock);
		while (s->head == NULL && !s->stopping) {
			pthread_cond_wait(&s->wake, &s->lock);
		}
		if (s->stopping) {
			pthread_mutex_unlock(&s->lock);
			break;
		}
		struct item *it = s->head;
		s->head = it->next;
		if (s->head == NULL) {
			s->tail = NULL;
		}
		pthread_mutex_unlock(&s->lock);

		if (it->kind == ITEM_FRAME) {
			if (s->npending == PENDING_MAX) {
				drop_pending(s, PENDING_MAX - 1);
			}
			s->pending[s->npending].frame = it->frame;
			s->pending[s->npending].request = it->request;
			s->pending[s->npending].sync = it->sync;
			s->npending++;
			s->packet->data = it->data;
			s->packet->size = (int)it->size;
			s->packet->opaque = (void *)(intptr_t)it->frame;
			int r = avcodec_send_packet(s->ctx, s->packet);
			s->packet->data = NULL;
			s->packet->size = 0;
			if (r < 0 && r != AVERROR(EAGAIN)) {
				uint64_t request = 0;
				bool sync = false;

				if (take_pending(s, it->frame, &request, &sync)) {
					hand_over_dropped(s, it->frame, request, sync);
				}
			}
			receive_pictures(s);
			/*
			 * Our FFmpeg gives each picture out in decode order, at once: a frame that gave none now (parameter sets
			 * only, an error) never will. A synchronous one is handed over dropped at once -- its sender waits for the
			 * answer before it sends the next -- and asynchronous ones left behind long are given up too.
			 */
			uint64_t request = 0;
			bool sync = false;
			if (it->sync && take_pending(s, it->frame, &request, &sync)) {
				hand_over_dropped(s, it->frame, request, sync);
			}
			drop_pending(s, 8);
		} else {
			/* dfin: every frame given so far out, the decoder ready for more, then the answer */
			avcodec_send_packet(s->ctx, NULL);
			receive_pictures(s);
			drop_pending(s, 0);
			avcodec_flush_buffers(s->ctx);
			struct vtpv_header h = { .type = CC('d', 'f', 'i', 'n'), .request = it->request };
			memcpy(h.uuid, s->uuid, 16);
			reply_status(&h, 0);
		}
		free(it->data);
		free(it);
	}
	return NULL;
}

static void
enqueue(struct session *s, struct item *it)
{
	pthread_mutex_lock(&s->lock);
	if (s->tail != NULL) {
		s->tail->next = it;
	} else {
		s->head = it;
	}
	s->tail = it;
	pthread_cond_signal(&s->wake);
	pthread_mutex_unlock(&s->lock);
}

/* the session's decoder and worker gone (frames still queued: answered as an ended session's) */
static void
teardown(struct session *s)
{
	if (s->worker_made) {
		pthread_mutex_lock(&s->lock);
		s->stopping = true;
		pthread_cond_broadcast(&s->wake);
		pthread_cond_broadcast(&s->replied_cond);
		pthread_mutex_unlock(&s->lock);
		pthread_join(s->worker, NULL);
		s->worker_made = false;
	}
	for (struct item *it = s->head, *next; it != NULL; it = next) {
		next = it->next;
		if (it->kind == ITEM_FRAME && it->sync) {
			answer_frame(s, it->request, it->frame, -12903, true);
		}
#ifdef HAKIOS_HAVE_OPENH264
		if (it->surface != NULL) {
			CFRelease(it->surface);
		}
#endif
		free(it->data);
		free(it);
	}
	s->head = s->tail = NULL;
	for (int i = 0; i < s->npending; i++) {
		if (s->pending[i].sync) {
			answer_frame(s, s->pending[i].request, s->pending[i].frame, -12903, true);
		}
	}
	s->npending = 0;
	if (s->ctx != NULL) {
		avcodec_free_context(&s->ctx);
	}
	if (s->packet != NULL) {
		av_packet_free(&s->packet);
	}
	if (s->picture != NULL) {
		av_frame_free(&s->picture);
	}
	if (s->reply_surface != NULL) {
		CFRelease(s->reply_surface);
		s->reply_surface = NULL;
	}
#ifdef HAKIOS_HAVE_OPENH264
	if (s->h264 != NULL) {
		(*s->h264)->Uninitialize(s->h264);
		WelsDestroySVCEncoder(s->h264);
		s->h264 = NULL;
	}
	free(s->yuv);
	s->yuv = NULL;
#endif
	s->stopping = false;
#ifdef HAKIOS_HAVE_OPENH264
	if (s->frames_in && s->encoder) {
		vtpv_say("paravirtual: encoder session ended: %llu frames in, %llu out, %llu dropped, %llu ms each, %llu KB/frame",
		    (unsigned long long)s->frames_in, (unsigned long long)s->frames_out, (unsigned long long)s->frames_dropped,
		    (unsigned long long)(s->frames_out ? s->encode_us / s->frames_out / 1000 : 0),
		    (unsigned long long)(s->frames_out ? s->bytes_out / s->frames_out / 1024 : 0));
	} else
#endif
	if (s->frames_in) {
		vtpv_say("paravirtual: session ended: %llu frames in, %llu out, %llu dropped", (unsigned long long)s->frames_in,
		    (unsigned long long)s->frames_out, (unsigned long long)s->frames_dropped);
	}
	s->frames_in = s->frames_out = s->frames_dropped = 0;
#ifdef HAKIOS_HAVE_OPENH264
	s->encode_us = s->bytes_out = 0;
#endif
}

#ifdef HAKIOS_HAVE_OPENH264
/* ---- the encoder (openh264, optional) */
#define GUEST_MESSAGE_MAX 16384

struct atoms { uint8_t *out; uint32_t len, cap; bool ok; };

static void
a_bytes(struct atoms *a, const void *data, uint32_t n)
{
	if (!a->ok || n > a->cap - a->len) {
		a->ok = false;
		return;
	}
	if (n) {
		memcpy(a->out + a->len, data, n);
	}
	a->len += n;
}

static uint32_t
a_begin(struct atoms *a, uint32_t type)
{
	uint32_t at = a->len;
	uint8_t h[8] = { 0 };

	vtpv_put32(h + 4, type);
	a_bytes(a, h, 8);
	return at;
}

static void
a_end(struct atoms *a, uint32_t at)
{
	if (a->ok) {
		vtpv_put32(a->out + at, a->len - at);
	}
}

static void
a_leaf(struct atoms *a, uint32_t type, const void *data, uint32_t n)
{
	uint32_t at = a_begin(a, type);

	a_bytes(a, data, n);
	a_end(a, at);
}

static uint32_t
tiny_plist(uint8_t *out, uint32_t capacity, char kind, const void *data, uint32_t n)
{
	return vtpv_tiny_plist(out, capacity, kind, data, n);
}

static void
plist_leaf(struct atoms *a, uint32_t type, char kind, const void *data, uint32_t n)
{
	uint8_t buffer[VTPV_TINY_PLIST_BUF_SIZE];
	uint32_t size = tiny_plist(buffer, sizeof(buffer), kind, data, n);

	if (size == 0u) {
		a->ok = false;
		return;
	}
	a_leaf(a, type, buffer, size);
}

static void
string_key(struct atoms *a, const char *key)
{
	plist_leaf(a, CC('s', 't', 'r', 'k'), 's', key, (uint32_t)strlen(key));
}

static void
cmtime_little(const uint8_t *big, uint8_t *little)
{
	uint64_t value = vtpv_be64(big), epoch = vtpv_be64(big + 16);
	uint32_t scale = vtpv_be32(big + 8), flags = vtpv_be32(big + 12);

	memcpy(little, &value, 8);
	memcpy(little + 8, &scale, 4);
	memcpy(little + 12, &flags, 4);
	memcpy(little + 16, &epoch, 8);
}

static uint32_t
avc_record(const struct session *s, uint8_t *out, uint32_t capacity)
{
	return vtpv_avc_record(s->sps, s->sps_size, s->pps, s->pps_size, out, capacity);
}

static bool
describe_to_guest(struct session *s)
{
	uint8_t record[1024];
	uint32_t record_size = avc_record(s, record, sizeof(record));

	if (record_size == 0) {
		vtpv_say("paravirtual encoder: no parameter sets to describe (SPS %u, PPS %u bytes)", s->sps_size, s->pps_size);
		return false;
	}
	CFDataRef avcc = CFDataCreate(NULL, record, record_size);
	const void *ak[] = { CFSTR("avcC") };
	const void *av[] = { avcc };
	CFDictionaryRef atoms = CFDictionaryCreate(NULL, ak, av, 1, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	const void *ek[] = { CFSTR("FormatName"), CFSTR("SampleDescriptionExtensionAtoms") };
	const void *ev[] = { CFSTR("H.264"), atoms };
	CFDictionaryRef extensions = CFDictionaryCreate(NULL, ek, ev, 2, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	struct vtpv_writer w = { 0 };
	uint64_t id = ++s->next_request;

	vtpv_w_header(&w, CC('E', 'f', 'd', 's'), FLAG_HOST_REQUEST, s->uuid, id);
	vtpv_w_s32(&w, CC(',', 'c', 'o', 'd'), (int32_t)CC('a', 'v', 'c', '1'));
	vtpv_w_s32(&w, CC(',', 'w', 'd', 't'), s->width);
	vtpv_w_s32(&w, CC(',', 'h', 'g', 't'), s->height);
	w_plist(&w, CC(',', 'e', 'x', 't'), extensions);
	CFRelease(extensions); CFRelease(atoms); CFRelease(avcc);
	bool replied = host_request(s, &w, id);
	if (!replied || s->reply_error != 0) {
		vtpv_say("paravirtual encoder: Efds %s (error %d)", replied ? "refused" : "not answered", (int)s->reply_error);
		return false;
	}
	return true;
}

static void
emit_encoded(struct session *s, const struct item *f, const uint8_t *data, uint32_t size, bool key, int32_t error)
{
	uint32_t capacity = size <= VTPV_MAX_MSG_BYTES - 4096u ? size + 4096u : 0;
	uint32_t sbuf_size = 0;
	uint8_t *sbuf = (data != NULL && capacity != 0) ? malloc(capacity) : NULL;

	if (data != NULL && sbuf == NULL) {
		data = NULL;
		error = -12904;
	}
	if (data != NULL) {
		struct atoms a = { sbuf, 0, capacity, true };
		uint8_t pts[24], duration[24], timing[72] = { 0 };
		uint32_t one = 1, media = CC('v', 'i', 'd', 'e'), codec = CC('a', 'v', 'c', '1');
		int32_t dimensions[2] = { s->width, s->height };
		uint8_t record[1024];
		uint32_t record_size = avc_record(s, record, sizeof(record));
		uint32_t top = a_begin(&a, CC('s', 'b', 'u', 'f'));

		cmtime_little(f->pts, pts);
		cmtime_little(f->duration, duration);
		a_leaf(&a, CC('o', 'p', 't', 's'), pts, 24);
		memcpy(timing, duration, 24);
		memcpy(timing + 24, pts, 24);
		a_leaf(&a, CC('s', 't', 'i', 'a'), timing, 72);
		a_leaf(&a, CC('s', 'd', 'a', 't'), data, size);
		a_leaf(&a, CC('n', 's', 'm', 'p'), &one, 4);
		a_leaf(&a, CC('s', 's', 'i', 'z'), &size, 4);
		uint32_t fdsc = a_begin(&a, CC('f', 'd', 's', 'c'));
		a_leaf(&a, CC('m', 'd', 'i', 'a'), &media, 4);
		a_leaf(&a, CC('v', 'd', 'i', 'm'), dimensions, 8);
		a_leaf(&a, CC('c', 'o', 'd', 'c'), &codec, 4);
		uint32_t extn = a_begin(&a, CC('e', 'x', 't', 'n'));
		uint32_t dict = a_begin(&a, CC('d', 'i', 'c', 't'));
		uint32_t entry = a_begin(&a, CC('k', 'e', 'y', 'v'));
		string_key(&a, "SampleDescriptionExtensionAtoms");
		uint32_t atoms = a_begin(&a, CC('d', 'i', 'c', 't'));
		uint32_t atom_entry = a_begin(&a, CC('k', 'e', 'y', 'v'));
		string_key(&a, "avcC");
		plist_leaf(&a, CC('d', 'a', 't', 'v'), 'd', record, record_size);
		a_end(&a, atom_entry);
		a_end(&a, atoms);
		a_end(&a, entry);
		a_end(&a, dict);
		a_end(&a, extn);
		a_end(&a, fdsc);
		uint32_t sary = a_begin(&a, CC('s', 'a', 'r', 'y'));
		uint32_t array = a_begin(&a, CC('a', 'r', 'a', 'y'));
		uint32_t attachments = a_begin(&a, CC('d', 'i', 'c', 't'));
		if (!key) {
			uint32_t not_sync = a_begin(&a, CC('k', 'e', 'y', 'v'));
			string_key(&a, "NotSync");
			plist_leaf(&a, CC('b', 'u', 'l', 'v'), 'b', NULL, 1);
			a_end(&a, not_sync);
		}
		uint32_t depends = a_begin(&a, CC('k', 'e', 'y', 'v'));
		string_key(&a, "DependsOnOthers");
		plist_leaf(&a, CC('b', 'u', 'l', 'v'), 'b', NULL, key ? 0 : 1);
		a_end(&a, depends);
		a_end(&a, attachments);
		a_end(&a, array);
		a_end(&a, sary);
		a_end(&a, top);
		if (a.ok) {
			sbuf_size = a.len;
		} else {
			error = -12902;
		}
	}
	uint64_t id = ++s->next_request;
	uint32_t sent = 0;
	bool first = true;

	for (;;) {
		struct vtpv_writer w = { 0 };
		uint32_t room = first ? GUEST_MESSAGE_MAX - HEADER_BYTES - 24 - 20 - 20 - 32 - 16 : GUEST_MESSAGE_MAX - HEADER_BYTES - 16;
		uint32_t chunk = sbuf_size - sent < room ? sbuf_size - sent : room;
		bool last = sent + chunk == sbuf_size;

		vtpv_w_header(&w, CC('E', 'e', 'm', 't'), last ? FLAG_HOST_REQUEST : 0x10, s->uuid, last ? id : 0);
		if (first) {
			bool dropped = error != 0 || sbuf_size == 0;

			vtpv_w_s64(&w, CC(',', 'f', 'r', 'm'), f->frame);
			vtpv_w_s32(&w, CC(',', 'e', 'r', 'r'), error);
			vtpv_w_u32(&w, CC(',', 'e', 'f', 'l'), dropped ? 3 : 1);
			vtpv_w_uuid(&w, CC(',', 'u', 'u', 'i'), f->uuid);
		}
		if (chunk) {
			vtpv_w_para(&w, CC(',', 's', 'b', 'f'), CC('=', 's', 'b', 'f'), sbuf + sent, chunk);
		}
		sent += chunk;
		first = false;
		if (last) {
			if (!host_request(s, &w, id) && s->frames_dropped < 3) {
				vtpv_say("paravirtual encoder: Eemt of frame %lld not answered", (long long)f->frame);
			}
			break;
		}
		send_to_guest(&w);
	}
	free(sbuf);
}

static bool
picture_in(struct session *s, IOSurfaceRef surface)
{
	if (IOSurfaceLock(surface, kIOSurfaceLockReadOnly, NULL) != 0) {
		return false;
	}
	uint32_t format = IOSurfaceGetPixelFormat(surface);
	int w = s->width, h = s->height, cw = w / 2, ch = h / 2;
	uint8_t *Y = s->yuv, *U = Y + (size_t)w * h, *V = U + (size_t)cw * ch;
	bool done = false;

	if (s->source_format != format) {
		s->source_format = format;
		vtpv_say("paravirtual encoder: pictures in %c%c%c%c, %zux%zu", (char)(format >> 24), (char)(format >> 16), (char)(format >> 8),
		    (char)format, IOSurfaceGetWidth(surface), IOSurfaceGetHeight(surface));
	}
	if ((format == CC('4', '2', '0', 'v') || format == CC('4', '2', '0', 'f')) && IOSurfaceGetPlaneCount(surface) >= 2) {
		const uint8_t *y = IOSurfaceGetBaseAddressOfPlane(surface, 0), *uv = IOSurfaceGetBaseAddressOfPlane(surface, 1);
		size_t ys = IOSurfaceGetBytesPerRowOfPlane(surface, 0), uvs = IOSurfaceGetBytesPerRowOfPlane(surface, 1);
		size_t pw = IOSurfaceGetWidthOfPlane(surface, 0), ph = IOSurfaceGetHeightOfPlane(surface, 0);
		size_t uvw = IOSurfaceGetWidthOfPlane(surface, 1), uvh = IOSurfaceGetHeightOfPlane(surface, 1);
		int rw = w < (int)pw ? w : (int)pw, rh = h < (int)ph ? h : (int)ph;

		if (y != NULL && uv != NULL && rw > 0 && rh > 0 &&
		    ys >= (size_t)rw && uvs >= (size_t)(rw / 2) * 2u &&
		    (size_t)(rw / 2) <= uvw && (size_t)(rh / 2) <= uvh) {
			for (int r = 0; r < rh; r++) {
				memcpy(Y + (size_t)w * r, y + ys * (size_t)r, (size_t)rw);
			}
			for (int r = 0; r < rh / 2; r++) {
				const uint8_t *in = uv + uvs * (size_t)r;
				uint8_t *u = U + (size_t)cw * r, *v = V + (size_t)cw * r;

				for (int x = 0; x < rw / 2; x++) {
					u[x] = in[2 * x];
					v[x] = in[2 * x + 1];
				}
			}
			done = true;
		}
	} else if (format == CC('B', 'G', 'R', 'A')) {
		const uint8_t *p = IOSurfaceGetBaseAddress(surface);
		size_t stride = IOSurfaceGetBytesPerRow(surface);
		size_t pw = IOSurfaceGetWidth(surface), ph = IOSurfaceGetHeight(surface);
		int rw = (w < (int)pw ? w : (int)pw) & ~1, rh = (h < (int)ph ? h : (int)ph) & ~1;

		if (p != NULL && rw > 0 && rh > 0 && stride >= (size_t)rw * 4u) {
			for (int r = 0; r < rh; r += 2) {
				const uint8_t *a = p + stride * (size_t)r, *b = a + stride;
				uint8_t *ya = Y + (size_t)w * r, *yb = ya + w, *u = U + (size_t)cw * (r / 2), *v = V + (size_t)cw * (r / 2);

				for (int x = 0; x < rw; x += 2) {
					int sb = 0, sg = 0, sr = 0;
					const uint8_t *px[4] = { a + 4 * x, a + 4 * x + 4, b + 4 * x, b + 4 * x + 4 };
					uint8_t *out[4] = { ya + x, ya + x + 1, yb + x, yb + x + 1 };

					for (int k = 0; k < 4; k++) {
						int B = px[k][0], G = px[k][1], R = px[k][2];

						*out[k] = (uint8_t)(((66 * R + 129 * G + 25 * B + 128) >> 8) + 16);
						sb += B; sg += G; sr += R;
					}
					sb >>= 2; sg >>= 2; sr >>= 2;
					u[x / 2] = (uint8_t)(((-38 * sr - 74 * sg + 112 * sb + 128) >> 8) + 128);
					v[x / 2] = (uint8_t)(((112 * sr - 94 * sg - 18 * sb + 128) >> 8) + 128);
				}
			}
			done = true;
		}
	}
	IOSurfaceUnlock(surface, kIOSurfaceLockReadOnly, NULL);
	return done;
}

static void
hand_over_coded(struct session *s, const struct item *f, const SFrameBSInfo *info)
{
	struct vtpv_annexb_layer layers[MAX_LAYER_NUM_OF_FRAME];
	int layer_count = info->iLayerNum;

	if (layer_count < 0 || layer_count > MAX_LAYER_NUM_OF_FRAME) {
		emit_encoded(s, f, NULL, 0, false, -12904);
		s->frames_dropped++;
		return;
	}
	for (int l = 0; l < layer_count; l++) {
		layers[l].buf = info->sLayerInfo[l].pBsBuf;
		layers[l].nal_lengths = info->sLayerInfo[l].pNalLengthInByte;
		layers[l].nal_count = info->sLayerInfo[l].iNalCount;
	}
	uint32_t avcc_cap = 0u;
	if (!vtpv_avcc_measure_layers(layers, layer_count, VTPV_MAX_FRAME_BYTES, &avcc_cap)) {
		emit_encoded(s, f, NULL, 0, false, -12904);
		s->frames_dropped++;
		return;
	}
	uint8_t *avcc = avcc_cap > 0u ? malloc(avcc_cap) : NULL;
	uint32_t avcc_size = 0u;
	bool picture = false, key = false, ps_changed = false;

	if (avcc_cap > 0u && avcc == NULL) {
		emit_encoded(s, f, NULL, 0, false, -12904);
		s->frames_dropped++;
		return;
	}
	if (!vtpv_avcc_pack_layers(layers, layer_count, avcc, avcc_cap, &avcc_size, &picture, &key,
	    s->sps, &s->sps_size, s->pps, &s->pps_size, &ps_changed)) {
		free(avcc);
		emit_encoded(s, f, NULL, 0, false, -12904);
		s->frames_dropped++;
		return;
	}
	if (ps_changed) {
		s->described = false;
	}
	if (picture && !s->described) {
		s->described = describe_to_guest(s);
	}
	if (picture && s->described) {
		emit_encoded(s, f, avcc, avcc_size, key, 0);
		if (s->frames_out++ == 0) {
			vtpv_say("paravirtual encoder: first frame %dx%d, %u bytes%s", s->width, s->height, avcc_size, key ? " (key)" : "");
		}
		s->bytes_out += avcc_size;
	} else {
		emit_encoded(s, f, NULL, 0, false, 0);
		s->frames_dropped++;
	}
	free(avcc);
}

static float
encoder_fps(const struct session *s)
{
	return s->want_fps >= 1 && s->want_fps <= 60 ? s->want_fps : 60;
}

static int
encoder_key_period(const struct session *s)
{
	int period = (int)(encoder_fps(s) * 2);

	if (s->want_key_interval > 0) {
		period = s->want_key_interval;
	}
	if (s->want_key_seconds > 0 && (int)(s->want_key_seconds * encoder_fps(s)) < period) {
		period = (int)(s->want_key_seconds * encoder_fps(s));
	}
	return period < 1 ? 1 : period > 600 ? 600 : period;
}

static void
encoder_apply_settings(struct session *s)
{
	s->settings_changed = false;
	if (s->want_bitrate > 0) {
		SBitrateInfo rate = { SPATIAL_LAYER_ALL, s->want_bitrate > 20000000 ? 20000000 :
		    s->want_bitrate < 2000000 ? 2000000 : s->want_bitrate };
		(*s->h264)->SetOption(s->h264, ENCODER_OPTION_BITRATE, &rate);
	}
	float fps = encoder_fps(s);
	int period = encoder_key_period(s);
	(*s->h264)->SetOption(s->h264, ENCODER_OPTION_FRAME_RATE, &fps);
	(*s->h264)->SetOption(s->h264, ENCODER_OPTION_IDR_INTERVAL, &period);
}

static void
encoder_setting(struct session *s, const uint8_t *m, uint32_t n)
{
	static int said;
	uint32_t type, size;
	const uint8_t *bytes;
	CFPropertyListRef name = NULL, value = NULL;

	if (vtpv_param(m, n, CC(',', 'k', 'e', 'y'), &type, &bytes, &size)) {
		CFDataRef data = CFDataCreateWithBytesNoCopy(NULL, bytes, size, kCFAllocatorNull);
		if (data != NULL) {
			name = CFPropertyListCreateWithData(NULL, data, 0, NULL, NULL);
			CFRelease(data);
		}
	}
	if (vtpv_param(m, n, CC(',', 'v', 'a', 'l'), &type, &bytes, &size)) {
		CFDataRef data = CFDataCreateWithBytesNoCopy(NULL, bytes, size, kCFAllocatorNull);
		if (data != NULL) {
			value = CFPropertyListCreateWithData(NULL, data, 0, NULL, NULL);
			CFRelease(data);
		}
	}
	if (name != NULL && CFGetTypeID(name) == CFStringGetTypeID()) {
		double v = 0;
		bool is_num = value != NULL && CFGetTypeID(value) == CFNumberGetTypeID() &&
		    CFNumberGetValue(value, kCFNumberDoubleType, &v);
		char text[64] = "";

		CFStringGetCString(name, text, sizeof(text), kCFStringEncodingUTF8);
		if (said++ < 24) {
			vtpv_say("paravirtual encoder: set %s%s%.2f", text, is_num ? " = " : " (not a number) ", v);
		}
		if (is_num && v > 0) {
			if (CFEqual(name, CFSTR("AverageBitRate"))) {
				s->want_bitrate = v > 2e9 ? 2000000000 : (int)v;
			} else if (CFEqual(name, CFSTR("ExpectedFrameRate"))) {
				s->want_fps = (float)v;
			} else if (CFEqual(name, CFSTR("MaxKeyFrameInterval"))) {
				s->want_key_interval = v > 1e6 ? 1000000 : (int)v;
			} else if (CFEqual(name, CFSTR("MaxKeyFrameIntervalDuration"))) {
				s->want_key_seconds = (float)v;
			} else {
				goto done;
			}
			if (s->h264 != NULL) {
				s->settings_changed = true;
			}
		}
	}
done:
	if (name != NULL) {
		CFRelease(name);
	}
	if (value != NULL) {
		CFRelease(value);
	}
}

static CFDictionaryRef
encoder_properties(void)
{
	static const struct { CFStringRef name, kind; } list[] = {
		{ CFSTR("AverageBitRate"), CFSTR("Number") },
		{ CFSTR("DataRateLimits"), CFSTR("CFType") },
		{ CFSTR("ExpectedFrameRate"), CFSTR("Number") },
		{ CFSTR("MaxKeyFrameInterval"), CFSTR("Number") },
		{ CFSTR("MaxKeyFrameIntervalDuration"), CFSTR("Number") },
		{ CFSTR("AllowFrameReordering"), CFSTR("Boolean") },
		{ CFSTR("RealTime"), CFSTR("Boolean") },
		{ CFSTR("ProfileLevel"), CFSTR("Enumeration") },
		{ CFSTR("H264EntropyMode"), CFSTR("Enumeration") },
		{ CFSTR("Quality"), CFSTR("Number") },
		{ CFSTR("ExpectedDuration"), CFSTR("Number") },
		{ CFSTR("ColorPrimaries"), CFSTR("Enumeration") },
		{ CFSTR("TransferFunction"), CFSTR("Enumeration") },
		{ CFSTR("YCbCrMatrix"), CFSTR("Enumeration") },
		{ CFSTR("ICCProfile"), CFSTR("CFType") },
		{ CFSTR("PixelAspectRatio"), CFSTR("CFType") },
		{ CFSTR("FieldCount"), CFSTR("Number") },
		{ CFSTR("CleanAperture"), CFSTR("CFType") },
		{ CFSTR("AllowTemporalCompression"), CFSTR("Boolean") },
		{ CFSTR("PrioritizeEncodingSpeedOverQuality"), CFSTR("Boolean") },
	};
	enum { N = sizeof(list) / sizeof(list[0]) };
	const void *keys[N + 1], *values[N + 1];
	const void *tk[] = { CFSTR("PropertyType"), CFSTR("ReadWriteStatus") };
	const void *tv[2];

	for (int i = 0; i < N; i++) {
		tv[0] = list[i].kind;
		tv[1] = CFSTR("ReadWrite");
		keys[i] = list[i].name;
		values[i] = CFDictionaryCreate(NULL, tk, tv, 2, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	}
	tv[0] = CFSTR("Boolean");
	tv[1] = CFSTR("ReadOnly");
	keys[N] = CFSTR("UsingHardwareAcceleratedVideoEncoder");
	values[N] = CFDictionaryCreate(NULL, tk, tv, 2, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	CFDictionaryRef all = CFDictionaryCreate(NULL, keys, values, N + 1, &kCFTypeDictionaryKeyCallBacks,
	    &kCFTypeDictionaryValueCallBacks);
	for (int i = 0; i <= N; i++) {
		CFRelease(values[i]);
	}
	return all;
}

static void
encode_one(struct session *s, struct item *f, bool behind)
{
	if (s->settings_changed) {
		encoder_apply_settings(s);
	}
	if (behind || !picture_in(s, f->surface)) {
		emit_encoded(s, f, NULL, 0, false, 0);
		s->frames_dropped++;
		return;
	}
	SSourcePicture picture;
	SFrameBSInfo info;
	int64_t value = (int64_t)vtpv_be64(f->pts);
	int32_t scale = (int32_t)vtpv_be32(f->pts + 8);
	uint64_t t0 = now_ms() * 1000;
	struct timespec a, b;

	memset(&picture, 0, sizeof(picture));
	memset(&info, 0, sizeof(info));
	picture.iColorFormat = videoFormatI420;
	picture.iPicWidth = s->width;
	picture.iPicHeight = s->height;
	picture.iStride[0] = s->width;
	picture.iStride[1] = picture.iStride[2] = s->width / 2;
	picture.pData[0] = s->yuv;
	picture.pData[1] = s->yuv + (size_t)s->width * s->height;
	picture.pData[2] = picture.pData[1] + (size_t)(s->width / 2) * (s->height / 2);
	picture.uiTimeStamp = scale > 0 ? (long long)(value * 1000 / scale) : (long long)(t0 / 1000);
	clock_gettime(CLOCK_MONOTONIC, &a);
	int r = (*s->h264)->EncodeFrame(s->h264, &picture, &info);
	clock_gettime(CLOCK_MONOTONIC, &b);
	s->encode_us += (uint64_t)((b.tv_sec - a.tv_sec) * 1000000 + (b.tv_nsec - a.tv_nsec) / 1000);
	if (r != cmResultSuccess || info.eFrameType == videoFrameTypeSkip || info.eFrameType == videoFrameTypeInvalid) {
		if (s->frames_dropped < 3) {
			vtpv_say("paravirtual encoder: frame %lld not encoded (%d, type %d)", (long long)f->frame, r, (int)info.eFrameType);
		}
		emit_encoded(s, f, NULL, 0, false, r != cmResultSuccess ? -12911 : 0);
		s->frames_dropped++;
		return;
	}
	hand_over_coded(s, f, &info);
}

static void *
encoder_main(void *argument)
{
	struct session *s = argument;

	pthread_setname_np("vtpv encoder");
	for (;;) {
		pthread_mutex_lock(&s->lock);
		while (s->head == NULL && !s->stopping) {
			pthread_cond_wait(&s->wake, &s->lock);
		}
		if (s->stopping) {
			pthread_mutex_unlock(&s->lock);
			break;
		}
		struct item *it = s->head;
		s->head = it->next;
		if (s->head == NULL) {
			s->tail = NULL;
		}
		int waiting = 0;
		for (struct item *o = s->head; o != NULL; o = o->next) {
			waiting += o->kind == ITEM_ENCODE;
		}
		pthread_mutex_unlock(&s->lock);

		if (it->kind == ITEM_ENCODE) {
			encode_one(s, it, waiting > 3);
		} else {
			struct vtpv_header h = { .type = CC('e', 'c', 'f', 'r'), .request = it->request };

			memcpy(h.uuid, s->uuid, 16);
			reply_status(&h, 0);
		}
		if (it->surface != NULL) {
			CFRelease(it->surface);
		}
		free(it);
	}
	return NULL;
}

static void
encoder_trace(void *context, int level, const char *line)
{
	static int lines;

	(void)context;
	(void)level;
	if (lines++ < 20) {
		vtpv_say("paravirtual encoder: openh264: %s", line);
	}
}

static void
encoder_pixel_buffers(struct session *s)
{
	CFNumberRef f = number(CC('4', '2', '0', 'v'));
	CFArrayRef formats = CFArrayCreate(NULL, (const void **)&f, 1, &kCFTypeArrayCallBacks);
	CFDictionaryRef surface = CFDictionaryCreate(NULL, NULL, NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	CFNumberRef width = number(s->width), height = number(s->height), row = number(64), plane = number(64);
	const void *keys[] = { CFSTR("Width"), CFSTR("Height"), CFSTR("PixelFormatType"), CFSTR("BytesPerRowAlignment"),
	    CFSTR("PlaneAlignment"), CFSTR("IOSurfaceProperties") };
	const void *values[] = { width, height, formats, row, plane, surface };
	CFDictionaryRef attributes = CFDictionaryCreate(NULL, keys, values, 6, &kCFTypeDictionaryKeyCallBacks,
	    &kCFTypeDictionaryValueCallBacks);
	struct vtpv_writer w = { 0 };

	vtpv_w_header(&w, CC('E', 'p', 'b', 'a'), FLAG_HOST_REQUEST, s->uuid, ++s->next_request);
	w_plist(&w, CC(',', 'p', 'b', 'a'), attributes);
	send_to_guest(&w);
	CFRelease(attributes); CFRelease(width); CFRelease(height); CFRelease(row); CFRelease(plane);
	CFRelease(surface); CFRelease(formats); CFRelease(f);
}

static int32_t
start_encoder(struct session *s, const uint8_t *m, uint32_t n)
{
	uint32_t type, size;
	const uint8_t *vdi;

	if (!s->encoder || s->codec != CC('a', 'v', 'c', '1')) {
		return -12906;
	}
	if (!vtpv_param(m, n, CC(',', 'v', 'd', 'i'), &type, &vdi, &size) || size < 8) {
		return -12902;
	}
	uint32_t width = vtpv_be32(vdi), height = vtpv_be32(vdi + 4);
	if (width < 16 || height < 16 || width > 4096 || height > 4096 || (width & 1) || (height & 1)) {
		vtpv_say("paravirtual encoder: size %ux%u not taken", width, height);
		return -12902;
	}
	teardown(s);
	s->width = (int)width;
	s->height = (int)height;
	s->sps_size = s->pps_size = 0;
	s->described = false;
	s->source_format = 0;
	s->yuv = malloc((size_t)width * height * 3 / 2);
	if (s->yuv == NULL || WelsCreateSVCEncoder(&s->h264) != 0 || s->h264 == NULL) {
		teardown(s);
		return -12904;
	}
	SEncParamExt p;
	int threads = 4, bitrate = (int)((uint64_t)width * height * 5 > 20000000 ? 20000000 : (uint64_t)width * height * 5);

	if (s->want_bitrate > 0) {
		bitrate = s->want_bitrate > 20000000 ? 20000000 : s->want_bitrate;
	}
	if (bitrate < 2000000) {
		bitrate = 2000000;
	}
	s->settings_changed = false;
	(*s->h264)->GetDefaultParams(s->h264, &p);
	p.iUsageType = CAMERA_VIDEO_REAL_TIME;
	p.iPicWidth = (int)width;
	p.iPicHeight = (int)height;
	p.iTargetBitrate = bitrate;
	p.iMaxBitrate = UNSPECIFIED_BIT_RATE;
	p.iRCMode = RC_BITRATE_MODE;
	p.fMaxFrameRate = encoder_fps(s);
	p.iSpatialLayerNum = 1;
	p.iTemporalLayerNum = 1;
	p.uiIntraPeriod = (unsigned int)encoder_key_period(s);
	p.eSpsPpsIdStrategy = CONSTANT_ID;
	p.bPrefixNalAddingCtrl = false;
	p.bEnableFrameSkip = false;
	p.bEnableDenoise = false;
	p.bEnableAdaptiveQuant = false;
	p.bEnableLongTermReference = false;
	p.iComplexityMode = LOW_COMPLEXITY;
	p.iEntropyCodingModeFlag = 0;
	p.iNumRefFrame = 1;
	p.iMultipleThreadIdc = (unsigned short)threads;
	p.sSpatialLayers[0].iVideoWidth = (int)width;
	p.sSpatialLayers[0].iVideoHeight = (int)height;
	p.sSpatialLayers[0].fFrameRate = p.fMaxFrameRate;
	p.sSpatialLayers[0].iSpatialBitrate = bitrate;
	p.sSpatialLayers[0].iMaxSpatialBitrate = UNSPECIFIED_BIT_RATE;
	p.sSpatialLayers[0].sSliceArgument.uiSliceMode = SM_FIXEDSLCNUM_SLICE;
	p.sSpatialLayers[0].sSliceArgument.uiSliceNum = (unsigned int)threads;
	int level = WELS_LOG_ERROR;
	WelsTraceCallback trace = encoder_trace;
	(*s->h264)->SetOption(s->h264, ENCODER_OPTION_TRACE_CALLBACK, &trace);
	(*s->h264)->SetOption(s->h264, ENCODER_OPTION_TRACE_LEVEL, &level);
	int r = (*s->h264)->InitializeExt(s->h264, &p);
	if (r != cmResultSuccess) {
		vtpv_say("paravirtual encoder: openh264 would not open %ux%u (%d)", width, height, r);
		teardown(s);
		return -12911;
	}
	int format = videoFormatI420;
	(*s->h264)->SetOption(s->h264, ENCODER_OPTION_DATAFORMAT, &format);
	if (pthread_create(&s->worker, NULL, encoder_main, s) != 0) {
		teardown(s);
		return -12904;
	}
	s->worker_made = true;
	vtpv_say("paravirtual encoder: session H.264 %ux%u, %d kb/s, %d fps, key frame every %d, %d threads", width, height,
	    bitrate / 1000, (int)p.fMaxFrameRate, (int)p.uiIntraPeriod, threads);
	encoder_pixel_buffers(s);
	return 0;
}

static int32_t
queue_encode_frame(struct session *s, const uint8_t *m, uint32_t n, IOSurfaceRef surface)
{
	uint32_t type, size;
	const uint8_t *pts, *duration, *uuid;
	int64_t frame = 0;

	if (!s->worker_made || !s->encoder || surface == NULL || !vtpv_param_s64(m, n, CC(',', 'f', 'r', 'm'), &frame) ||
	    !vtpv_param(m, n, CC(',', 'p', 't', 's'), &type, &pts, &size) || size < 24 ||
	    !vtpv_param(m, n, CC(',', 'u', 'u', 'i'), &type, &uuid, &size) || size < 16) {
		return -12902;
	}
	struct item *it = calloc(1, sizeof(*it));
	if (it == NULL) {
		return -12904;
	}
	it->kind = ITEM_ENCODE;
	it->frame = frame;
	memcpy(it->uuid, uuid, 16);
	memcpy(it->pts, pts, 24);
	if (vtpv_param(m, n, CC(',', 'd', 'u', 'r'), &type, &duration, &size) && size >= 24) {
		memcpy(it->duration, duration, 24);
	}
	it->surface = (IOSurfaceRef)CFRetain(surface);
	s->frames_in++;
	enqueue(s, it);
	return 0;
}
#endif /* HAKIOS_HAVE_OPENH264 */

/* ---- the guest's requests */
static void
decoder_list(const struct vtpv_header *h)
{
	static const char *const codecs[][3] = {
		{ "avc1", "com.ioshyper.videodecoder.ffmpeg.avc", "HakiOS Video Decoder - AVC (FFmpeg)" },
		{ "hvc1", "com.ioshyper.videodecoder.ffmpeg.hevc", "HakiOS Video Decoder - HEVC (FFmpeg)" },
	};
	CFMutableArrayRef list = CFArrayCreateMutable(NULL, 0, &kCFTypeArrayCallBacks);
	int rating = 400;
	CFNumberRef rating_number = CFNumberCreate(NULL, kCFNumberIntType, &rating);

	for (size_t i = 0; i < sizeof(codecs) / sizeof(codecs[0]); i++) {
		CFStringRef type = CFStringCreateWithCString(NULL, codecs[i][0], kCFStringEncodingUTF8);
		CFArrayRef types = CFArrayCreate(NULL, (const void **)&type, 1, &kCFTypeArrayCallBacks);
		CFStringRef id = CFStringCreateWithCString(NULL, codecs[i][1], kCFStringEncodingUTF8);
		CFStringRef name = CFStringCreateWithCString(NULL, codecs[i][2], kCFStringEncodingUTF8);
		const void *keys[] = { CFSTR("VTCodecType"), CFSTR("CMClassImplementationName"), CFSTR("IsPreferredInternalPlugin"),
		    CFSTR("VTRating"), CFSTR("CMClassImplementationID") };
		const void *values[] = { types, name, kCFBooleanFalse, rating_number, id };
		CFDictionaryRef entry = CFDictionaryCreate(NULL, keys, values, 5, &kCFTypeDictionaryKeyCallBacks,
		    &kCFTypeDictionaryValueCallBacks);

		CFArrayAppendValue(list, entry);
		CFRelease(entry); CFRelease(name); CFRelease(id); CFRelease(types); CFRelease(type);
	}
	struct vtpv_writer w = { 0 };

	vtpv_w_header(&w, h->type, FLAG_REPLY, h->uuid, h->request);
	w_plist(&w, CC(',', 'd', 'e', 'c'), list);
	vtpv_w_u32(&w, CC(',', 'v', 'e', 'r'), 6);
	send_to_guest(&w);
	CFRelease(rating_number);
	CFRelease(list);
}

static void
encoder_list(const struct vtpv_header *h)
{
	CFMutableArrayRef list = CFArrayCreateMutable(NULL, 0, &kCFTypeArrayCallBacks);
#ifdef HAKIOS_HAVE_OPENH264
	CFNumberRef type = number(CC('a', 'v', 'c', '1')), rating = number(400);
	const void *keys[] = { CFSTR("VTCodecType"), CFSTR("VTCodecName"), CFSTR("CMClassImplementationName"), CFSTR("VTRating"),
	    CFSTR("CMClassImplementationID") };
	const void *values[] = { type, CFSTR("H.264"), CFSTR("HakiOS Video Encoder - AVC (openh264)"), rating,
	    CFSTR("com.ioshyper.videoencoder.openh264.avc") };
	CFDictionaryRef entry = CFDictionaryCreate(NULL, keys, values, 5, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

	if (access("/private/var/tmp/vtpv-enc-off", F_OK) != 0) {
		CFArrayAppendValue(list, entry);
	}
	CFRelease(entry); CFRelease(rating); CFRelease(type);
#endif
	struct vtpv_writer w = { 0 };

	vtpv_w_header(&w, h->type, FLAG_REPLY, h->uuid, h->request);
	w_plist(&w, CC(',', 'e', 'n', 'c'), list);
	vtpv_w_u32(&w, CC(',', 'v', 'e', 'r'), 6);
	send_to_guest(&w);
	vtpv_say("paravirtual encoders: listed %ld", (long)CFArrayGetCount(list));
	CFRelease(list);
}

static void
create_decoder(const struct vtpv_header *h, const uint8_t *m, uint32_t n)
{
	int32_t codec = 0;
	struct session *s = find_session(h->uuid);

	vtpv_param_s32(m, n, CC(',', 'c', 'o', 'd'), &codec);
	if (s == NULL) {
		s = calloc(1, sizeof(*s));
		if (s == NULL) {
			reply_status(h, -12904);
			return;
		}
		memcpy(s->uuid, h->uuid, 16);
		pthread_mutex_init(&s->lock, NULL);
		pthread_cond_init(&s->wake, NULL);
		pthread_cond_init(&s->replied_cond, NULL);
		s->next = sessions;
		sessions = s;
	}
	s->codec = (uint32_t)codec;
	s->encoder = h->type == CC('+', 'e', 'n', 'c');
	const void *keys[] = { CFSTR("VTHostBuildVersion") };
	const void *values[] = { s->encoder ? CFSTR("hakios openh264") : CFSTR("hakios FFmpeg") };
	CFDictionaryRef info = CFDictionaryCreate(NULL, keys, values, 1, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	struct vtpv_writer w = { 0 };

	vtpv_w_header(&w, h->type, FLAG_REPLY, h->uuid, h->request);
	vtpv_w_s32(&w, CC(',', 'e', 'r', 'r'), 0);
	vtpv_w_u32(&w, CC(',', 'v', 'e', 'r'), 6);
	w_plist(&w, CC(',', 'h', 'i', 'n'), info);
	send_to_guest(&w);
	CFRelease(info);
}

/* Dpba: the pixel buffers the guest should make for the session's pictures */
static void
pixel_buffer_attributes(struct session *s)
{
	int64_t format = s->depth > 8 ? CC('x', '4', '2', '0') : CC('4', '2', '0', 'v');
	CFNumberRef f = number(format);
	CFArrayRef formats = CFArrayCreate(NULL, (const void **)&f, 1, &kCFTypeArrayCallBacks);
	CFDictionaryRef surface = CFDictionaryCreate(NULL, NULL, NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	CFNumberRef width = number(s->width), height = number(s->height), row = number(s->depth > 8 ? 64 : 128), plane = number(256);
	const void *keys[] = { CFSTR("Width"), CFSTR("Height"), CFSTR("PixelFormatType"), CFSTR("BytesPerRowAlignment"),
	    CFSTR("PlaneAlignment"), CFSTR("IOSurfaceProperties") };
	const void *values[] = { width, height, formats, row, plane, surface };
	CFDictionaryRef attributes = CFDictionaryCreate(NULL, keys, values, 6, &kCFTypeDictionaryKeyCallBacks,
	    &kCFTypeDictionaryValueCallBacks);
	struct vtpv_writer w = { 0 };

	vtpv_w_header(&w, CC('D', 'p', 'b', 'a'), 0, s->uuid, 0);
	w_plist(&w, CC(',', 'p', 'b', 'a'), attributes);
	send_to_guest(&w);
	CFRelease(attributes); CFRelease(width); CFRelease(height); CFRelease(row); CFRelease(plane);
	CFRelease(surface); CFRelease(formats); CFRelease(f);
}

/* dsta: the format; FFmpeg opened with the configuration record as its extradata (the samples stay length-prefixed) */
static int32_t
start_session(struct session *s, const uint8_t *m, uint32_t n)
{
	uint32_t type, size;
	const uint8_t *fds;

	if (!vtpv_param(m, n, CC(',', 'f', 'd', 's'), &type, &fds, &size) || size < 86 || vtpv_be32(fds) < 86 || vtpv_be32(fds) > size) {
		return -12902;
	}
	uint32_t codec = vtpv_be32(fds + 4);
	uint32_t width = (uint32_t)fds[32] << 8 | fds[33];
	uint32_t height = (uint32_t)fds[34] << 8 | fds[35];
	if (width == 0 || height == 0 || width > VTPV_MAX_DIM || height > VTPV_MAX_DIM) {
		return -12902;
	}
	const uint8_t *extensions = fds + 86;
	uint32_t extensions_size = vtpv_be32(fds) - 86;
	struct vtpv_atom record;
	int depth = 8;
	enum AVCodecID id;

	if (codec == CC('a', 'v', 'c', '1')) {
		if (!vtpv_find_atom(extensions, extensions_size, CC('a', 'v', 'c', 'C'), &record) || record.size < 4 ||
		    record.size > VTPV_MAX_EXTRADATA_BYTES) {
			return -12910;
		}
		uint8_t profile = record.body[1];
		if (profile != 66 && profile != 77 && profile != 100) {
			return -12910;   /* not 8-bit 4:2:0 (High 10, 4:2:2, 4:4:4): VideoToolbox decodes it another way */
		}
		id = AV_CODEC_ID_H264;
	} else if (codec == CC('h', 'v', 'c', '1') || codec == CC('h', 'e', 'v', '1')) {
		if (!vtpv_find_atom(extensions, extensions_size, CC('h', 'v', 'c', 'C'), &record) || record.size < 23 ||
		    record.size > VTPV_MAX_EXTRADATA_BYTES) {
			return -12910;
		}
		int chroma = record.body[16] & 3, luma_depth = (record.body[17] & 7) + 8, chroma_depth = (record.body[18] & 7) + 8;
		if (chroma != 1 || luma_depth > 10 || chroma_depth > 10) {
			return -12910;
		}
		depth = luma_depth > 8 ? 10 : 8;
		id = AV_CODEC_ID_HEVC;
	} else {
		return -12906;
	}
	teardown(s);
	const AVCodec *decoder = avcodec_find_decoder(id);
	s->ctx = decoder != NULL ? avcodec_alloc_context3(decoder) : NULL;
	s->packet = av_packet_alloc();
	s->picture = av_frame_alloc();
	if (s->ctx == NULL || s->packet == NULL || s->picture == NULL) {
		teardown(s);
		return -12911;
	}
	s->ctx->extradata = av_mallocz((size_t)record.size + AV_INPUT_BUFFER_PADDING_SIZE);
	if (s->ctx->extradata == NULL) {
		teardown(s);
		return -12904;
	}
	memcpy(s->ctx->extradata, record.body, record.size);
	s->ctx->extradata_size = (int)record.size;
	s->ctx->width = (int)width;
	s->ctx->height = (int)height;
	s->ctx->flags |= AV_CODEC_FLAG_COPY_OPAQUE | AV_CODEC_FLAG_LOW_DELAY;   /* (our FFmpeg's decode order: videodec.c) */
	s->ctx->thread_count = 4;
	s->ctx->thread_type = FF_THREAD_SLICE;
	int r = avcodec_open2(s->ctx, decoder, NULL);
	if (r < 0) {
		vtpv_say("paravirtual: %ux%u: FFmpeg would not open (%d)", width, height, r);
		teardown(s);
		return -12911;
	}
	s->width = (int)width;
	s->height = (int)height;
	s->depth = depth;
	s->dbuf_pause_until = 0;
	if (pthread_create(&s->worker, NULL, worker_main, s) != 0) {
		teardown(s);
		return -12904;
	}
	s->worker_made = true;
	vtpv_say("paravirtual: session %s %ux%u, %d bits", id == AV_CODEC_ID_H264 ? "H.264" : "HEVC", width, height, depth);
	pixel_buffer_attributes(s);
	return 0;
}

/* dfrm: the sample (the sdat atom of the sample buffer), for the worker */
static int32_t
queue_frame(struct session *s, const uint8_t *m, uint32_t n, uint64_t request, bool sync)
{
	int64_t frame = 0;
	uint32_t type, size;
	const uint8_t *sbf;
	struct vtpv_atom sbuf, sdat;

	vtpv_param_s64(m, n, CC(',', 'f', 'r', 'm'), &frame);
	if (!s->worker_made || !vtpv_param(m, n, CC(',', 's', 'b', 'f'), &type, &sbf, &size) ||
	    !vtpv_find_atom(sbf, size, CC('s', 'b', 'u', 'f'), &sbuf) ||
	    !vtpv_find_atom(sbuf.body, sbuf.size, CC('s', 'd', 'a', 't'), &sdat) ||
	    sdat.size == 0 || sdat.size > VTPV_MAX_FRAME_BYTES) {
		return -12902;
	}
	struct item *it = calloc(1, sizeof(*it));
	uint8_t *data = malloc((size_t)sdat.size + AV_INPUT_BUFFER_PADDING_SIZE);
	if (it == NULL || data == NULL) {
		free(it);
		free(data);
		return -12904;
	}
	memcpy(data, sdat.body, sdat.size);
	memset(data + sdat.size, 0, AV_INPUT_BUFFER_PADDING_SIZE);
	it->kind = ITEM_FRAME;
	it->frame = frame;
	it->request = request;
	it->sync = sync;
	it->data = data;
	it->size = sdat.size;
	s->frames_in++;
	enqueue(s, it);
	return 0;
}

/* a reply of the guest's to a request of ours */
static void
guest_reply(const struct vtpv_header *h, const uint8_t *m, uint32_t n, IOSurfaceRef surface)
{
	pthread_mutex_lock(&sessions_lock);
	struct session *s = find_session(h->uuid);
	if (s == NULL) {
		pthread_mutex_unlock(&sessions_lock);
		return;
	}
	int32_t error = 0;
	uint32_t type, size;
	const uint8_t *uuid;

	vtpv_param_s32(m, n, CC(',', 'e', 'r', 'r'), &error);
	bool has_uuid = h->type == CC('D', 'b', 'u', 'f') && error == 0 &&
	    vtpv_param(m, n, CC(',', 'u', 'u', 'i'), &type, &uuid, &size) && size >= 16;
	pthread_mutex_lock(&s->lock);
	if (s->awaited == h->request) {
		s->reply_error = error;
		s->reply_has_uuid = has_uuid;
		if (has_uuid) {
			memcpy(s->reply_uuid, uuid, 16);
		}
		if (s->reply_surface != NULL) {
			CFRelease(s->reply_surface);
		}
		s->reply_surface = has_uuid && surface != NULL ? (IOSurfaceRef)CFRetain(surface) : NULL;
		s->replied = true;
		pthread_cond_broadcast(&s->replied_cond);
	}
	pthread_mutex_unlock(&s->lock);
	pthread_mutex_unlock(&sessions_lock);
}

/* one message from the guest, on the guest's thread */
static void
host_message(const uint8_t *m, uint32_t n, IOSurfaceRef surface)
{
	struct vtpv_header h;

	if (!vtpv_read_header(m, n, &h)) {
		return;
	}
	if (h.flags & FLAG_GUEST_REPLY) {
		guest_reply(&h, m, n, surface);
		return;
	}
	pthread_mutex_lock(&sessions_lock);
	struct session *s = find_session(h.uuid);
	switch (h.type) {
	case CC('d', 'e', 'c', 's'):
		decoder_list(&h);
		break;
	case CC('e', 'n', 'c', 's'):
		encoder_list(&h);
		break;
	case CC('+', 'd', 'e', 'c'):
		create_decoder(&h, m, n);
		break;
#ifdef HAKIOS_HAVE_OPENH264
	case CC('+', 'e', 'n', 'c'):
		create_decoder(&h, m, n);
		break;
	case CC('e', 's', 'e', 't'):
		if (s != NULL) {
			encoder_setting(s, m, n);
		}
		reply_status(&h, 0);
		break;
	case CC('e', 'm', 'u', 'l'):
	case CC('e', 'p', 'f', 'r'):
		reply_status(&h, 0);
		break;
	case CC('e', 's', 't', 'a'): {
		int32_t error = s != NULL ? start_encoder(s, m, n) : -12903;
		reply_status(&h, error);
		break;
	}
	case CC('e', 'f', 'r', 'm'): {
		int32_t error = s != NULL ? queue_encode_frame(s, m, n, surface) : -12903;
		struct vtpv_writer w = { 0 };

		vtpv_w_header(&w, h.type, FLAG_REPLY, h.uuid, h.request);
		vtpv_w_s32(&w, CC(',', 'e', 'r', 'r'), error);
		vtpv_w_u32(&w, CC(',', 'i', 'n', 'f'), 1);
		send_to_guest(&w);
		break;
	}
	case CC('e', 'c', 'f', 'r'):
		if (s != NULL && s->worker_made && s->encoder) {
			struct item *it = calloc(1, sizeof(*it));

			if (it != NULL) {
				it->kind = ITEM_ENCODE_FINISH;
				it->request = h.request;
				enqueue(s, it);
				break;
			}
		}
		reply_status(&h, 0);
		break;
	case CC('e', 'i', 'n', 'v'):
		if (s != NULL) {
			teardown(s);
		}
		reply_status(&h, 0);
		break;
#endif /* HAKIOS_HAVE_OPENH264 */
	case CC('d', 's', 'e', 't'):
	case CC('d', 'm', 'u', 'l'):
		reply_status(&h, 0);
		break;
	case CC('d', 's', 't', 'a'): {
		int32_t error = s != NULL ? start_session(s, m, n) : -12903;
		reply_status(&h, error);
		break;
	}
	case CC('d', 's', 'u', 'p'):
#ifdef HAKIOS_HAVE_OPENH264
	case CC('e', 's', 'u', 'p'):
#endif
	{
		const void *tk[] = { CFSTR("PropertyType"), CFSTR("ReadWriteStatus") };
		const void *tv[] = { CFSTR("Boolean"), CFSTR("ReadOnly") };
		CFDictionaryRef kind = CFDictionaryCreate(NULL, tk, tv, 2, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
		const void *nk[] = { CFSTR("UsingHardwareAcceleratedVideoDecoder") };
		const void *nv[] = { kind };
		CFDictionaryRef supported =
#ifdef HAKIOS_HAVE_OPENH264
		    h.type == CC('e', 's', 'u', 'p') ? encoder_properties() :
#endif
		    CFDictionaryCreate(NULL, nk, nv, 1, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
		struct vtpv_writer w = { 0 };

		vtpv_w_header(&w, h.type, FLAG_REPLY, h.uuid, h.request);
		vtpv_w_s32(&w, CC(',', 'e', 'r', 'r'), 0);
		w_plist(&w, CC(',', 's', 'u', 'p'), supported);
		send_to_guest(&w);
		CFRelease(supported);
		CFRelease(kind);
		break;
	}
	case CC('d', 'c', 'o', 'p'):
#ifdef HAKIOS_HAVE_OPENH264
	case CC('e', 'c', 'o', 'p'):
#endif
	{
		uint32_t type, size;
		const uint8_t *key;
		bool known = false;

		if (vtpv_param(m, n, CC(',', 'k', 'e', 'y'), &type, &key, &size)) {
			CFDataRef data = CFDataCreateWithBytesNoCopy(NULL, key, size, kCFAllocatorNull);
			CFPropertyListRef name = data != NULL ? CFPropertyListCreateWithData(NULL, data, 0, NULL, NULL) : NULL;

			known = name != NULL && CFGetTypeID(name) == CFStringGetTypeID() &&
			    CFEqual(name, h.type == CC('d', 'c', 'o', 'p') ? CFSTR("UsingHardwareAcceleratedVideoDecoder") :
			    CFSTR("UsingHardwareAcceleratedVideoEncoder"));
			if (name != NULL) {
				CFRelease(name);
			}
			if (data != NULL) {
				CFRelease(data);
			}
		}
		if (known) {
			struct vtpv_writer w = { 0 };

			vtpv_w_header(&w, h.type, FLAG_REPLY, h.uuid, h.request);
			vtpv_w_s32(&w, CC(',', 'e', 'r', 'r'), 0);
			w_plist(&w, CC(',', 'v', 'a', 'l'), kCFBooleanTrue);
			send_to_guest(&w);
		} else {
			reply_status(&h, -12900);   /* kVTPropertyNotSupportedErr */
		}
		break;
	}
	case CC('d', 'f', 'r', 'm'): {
		int32_t flags = 0;

		vtpv_param_s32(m, n, CC(',', 'd', 'f', 'l'), &flags);
		bool sync = !(flags & 1);   /* kVTDecodeFrame_EnableAsynchronousDecompression */
		int32_t error = s != NULL ? queue_frame(s, m, n, h.request, sync) : -12903;
		if (error != 0 || !sync) {
			/* an asynchronous frame answered at once; a synchronous one after its picture (the worker) */
			struct vtpv_writer w = { 0 };

			vtpv_w_header(&w, h.type, FLAG_REPLY, h.uuid, h.request);
			vtpv_w_s32(&w, CC(',', 'e', 'r', 'r'), error);
			vtpv_w_u32(&w, CC(',', 'i', 'n', 'f'), sync ? 0 : 1);
			send_to_guest(&w);
		}
		break;
	}
	case CC('d', 'f', 'i', 'n'):
		if (s != NULL && s->worker_made) {
			struct item *it = calloc(1, sizeof(*it));

			if (it != NULL) {
				it->kind = ITEM_FINISH;
				it->request = h.request;
				enqueue(s, it);
				break;
			}
		}
		reply_status(&h, 0);
		break;
	case CC('d', 'i', 'n', 'v'):
		if (s != NULL) {
			teardown(s);
		}
		reply_status(&h, 0);
		break;
	case CC('-', 'd', 'e', 'c'):
	case CC('-', 'e', 'n', 'c'):
		if (s != NULL) {
			teardown(s);
			for (struct session **at = &sessions; *at != NULL; at = &(*at)->next) {
				if (*at == s) {
					*at = s->next;
					break;
				}
			}
			pthread_mutex_destroy(&s->lock);
			pthread_cond_destroy(&s->wake);
			pthread_cond_destroy(&s->replied_cond);
			free(s);
		}
		break;
	default:
		if (h.flags & FLAG_REQUEST) {
			reply_status(&h, -12900);
		}
		break;
	}
	pthread_mutex_unlock(&sessions_lock);
}

/* ---- the four functions of VideoToolboxParavirtualizationSupport, taken over */
static bool vtpv_on, vtpv_asked;

static int
my_setup(alloc_block alloc, deliver_block deliver, release_block release)
{
	static dispatch_once_t once;
	static int status = -19090;   /* kVTCouldNotFindVideoDecoderErr-like "no host": VideoToolbox keeps its own */

	dispatch_once(&once, ^{
		/*
		 * (asked here, not from the constructor: VideoToolbox asks this the first time it lists its decoders, which our own
		 * VTRegisterVideoDecoder calls in videodec.c's constructor can be -- menu98 12-18: answered "no host" before
		 * vtpv_start ran, for good)
		 */
		vtpv_on = access("/private/var/tmp/vtpv-off", F_OK) != 0;
		vtpv_asked = true;
		if (!vtpv_on || alloc == NULL || deliver == NULL || release == NULL) {
			vtpv_say("paravirtual decoders: asked, %s", vtpv_on ? "no handlers" : "off (/private/var/tmp/vtpv-off)");
			return;
		}
		guest_alloc = Block_copy(alloc);
		guest_deliver = Block_copy(deliver);
		guest_release = Block_copy(release);
		to_guest_queue = dispatch_queue_create("com.ioshyper.vtpv.host-to-guest", DISPATCH_QUEUE_SERIAL);
		status = 0;
		vtpv_say("paravirtual decoders: the host is here (H.264, HEVC by FFmpeg)");
	});
	return status;
}

static int
my_register(const uint8_t *uuid)
{
	(void)uuid;
	return guest_alloc != NULL ? 0 : -19090;
}

static int
my_deregister(const uint8_t *uuid)
{
	(void)uuid;
	return guest_alloc != NULL ? 0 : -19090;
}

static int
my_send(const struct vtpv_segment *segments, size_t count, IOSurfaceRef *surfaces, size_t surface_count)
{
	if (guest_alloc == NULL) {
		return -19090;
	}
	if (surface_count > 5) {
		return -12902;
	}
	size_t total = 0;
	if (!vtpv_segments_total(segments, count, &total)) {
		return -12902;
	}
	uint8_t stack[4096];
	uint8_t *message = total <= sizeof(stack) ? stack : malloc(total);
	if (message == NULL) {
		return -12904;
	}
	size_t at = 0;
	for (size_t i = 0; i < count; i++) {
		if (segments[i].length > 0) {
			memcpy(message + at, segments[i].bytes, segments[i].length);
			at += segments[i].length;
		}
	}
	host_message(message, (uint32_t)total, surfaces != NULL && surface_count > 0 ? surfaces[0] : NULL);
	if (message != stack) {
		free(message);
	}
	return 0;
}

/*
 * The four functions taken over where they are: each one's first 16 bytes become "ldr x16, 8; br x16; .quad ours".
 * (menu99 12-18: __DATA,__interpose did not reach VideoToolbox's calls, which go from the shared cache to the shared cache:
 * "asked never".) As audio_plugin.c patches CoreAudio. VideoToolbox's call (braa through its GOT) lands at the function's
 * start, the branch keeps its return address: ours returns to VideoToolbox.
 */
static bool
patch_jump(void *target, const void *to)
{
	uintptr_t address = (uintptr_t)target, page = address & ~(uintptr_t)(vm_page_size - 1);
	uint32_t code[4] = { 0x58000050, 0xd61f0200, (uint32_t)(uintptr_t)to, (uint32_t)((uintptr_t)to >> 32) };

	if (((address + sizeof(code) - 1) & ~(uintptr_t)(vm_page_size - 1)) != page) {
		return false;   /* (would cross a page: not here, the four start inside theirs) */
	}

	mach_port_t self_task = mach_task_self();
	thread_act_t self_thread = mach_thread_self();
	thread_act_array_t threads = NULL;
	mach_msg_type_number_t count = 0;
	bool suspended_any = false;

	/*
	 * Suspend peer Mach threads around the 4-word rewrite so no thread can fetch a torn
	 * trampoline. Do NOT log or call malloc/dyld while peers are suspended.
	 */
	if (task_threads(self_task, &threads, &count) == KERN_SUCCESS && threads != NULL && count > 1) {
		for (mach_msg_type_number_t i = 0; i < count; i++) {
			if (threads[i] == self_thread) {
				continue;
			}
			if (thread_suspend(threads[i]) == KERN_SUCCESS) {
				suspended_any = true;
			} else {
				mach_port_deallocate(self_task, threads[i]);
				threads[i] = MACH_PORT_NULL;
			}
		}
	}

	kern_return_t kr = vm_protect(self_task, (vm_address_t)page, vm_page_size, false,
	    VM_PROT_READ | VM_PROT_WRITE | VM_PROT_EXECUTE | VM_PROT_COPY);
	bool both = kr == KERN_SUCCESS;
	if (!both) {
		kr = vm_protect(self_task, (vm_address_t)page, vm_page_size, false,
		    VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY);
	}
	bool ok = false;
	if (kr == KERN_SUCCESS) {
		volatile uint32_t *p = (volatile uint32_t *)address;
		/* the address words first, the branch last */
		p[2] = code[2];
		p[3] = code[3];
		p[1] = code[1];
		p[0] = code[0];
		vm_protect(self_task, (vm_address_t)page, vm_page_size, false, VM_PROT_READ | VM_PROT_EXECUTE);
		sys_icache_invalidate((void *)address, sizeof(code));
		ok = true;
	}

	if (threads != NULL) {
		if (suspended_any) {
			for (mach_msg_type_number_t i = 0; i < count; i++) {
				if (threads[i] != MACH_PORT_NULL && threads[i] != self_thread) {
					(void)thread_resume(threads[i]);
				}
			}
		}
		for (mach_msg_type_number_t i = 0; i < count; i++) {
			if (threads[i] != MACH_PORT_NULL) {
				mach_port_deallocate(self_task, threads[i]);
			}
		}
		vm_deallocate(self_task, (vm_address_t)threads, (vm_size_t)count * sizeof(thread_act_t));
	}
	mach_port_deallocate(self_task, self_thread);
	return ok;
}

static int
take_over(void)
{
	static const char path[] =
	    "/System/Library/PrivateFrameworks/VideoToolboxParavirtualizationSupport.framework/VideoToolboxParavirtualizationSupport";
	static const struct { const char *name; const void *ours; } four[] = {
		{ "VTParavirtualizationGuestSupportSetUpWithHandlers", (const void *)my_setup },
		{ "VTParavirtualizationGuestSupportRegisterGuestUUID", (const void *)my_register },
		{ "VTParavirtualizationGuestSupportDeregisterGuestUUID", (const void *)my_deregister },
		{ "VTParavirtualizationGuestSupportSendRawMessageToHost", (const void *)my_send },
	};
	void *framework = dlopen(path, RTLD_LAZY | RTLD_NOLOAD);
	int done = 0;

	if (framework == NULL) {
		framework = dlopen(path, RTLD_LAZY);
	}
	if (framework == NULL) {
		vtpv_say("paravirtual decoders: no bridge framework");
		return 0;
	}
	for (size_t i = 0; i < 4; i++) {
		void *target = dlsym(framework, four[i].name);
		const void *ours = ptrauth_strip(four[i].ours, ptrauth_key_function_pointer);

		if (target == NULL) {
			vtpv_say("paravirtual decoders: no %s", four[i].name);
			continue;
		}
		target = ptrauth_strip(target, ptrauth_key_function_pointer);
		if (patch_jump(target, ours)) {
			done++;
		} else {
			vtpv_say("paravirtual decoders: %s not patched", four[i].name);
		}
	}
	return done;
}

/*
 * VideoToolbox asks the bridge once per process (VTParavirtualizationIsRunningInGuest: dispatch_once, the answer kept). If
 * it asked before the four were taken over, its "no" stands: then its once-flag is cleared and it asks again -- matching
 * the opcode/register pattern across both 24A437 and 24B119 (adrp/ldr of the flag, cmn #1, b.ne, adrp/ldr of the answer,
 * cmp, cset), with the flag's and answer's addresses decoded directly from those instructions.
 */
static bool
clear_guest_check(const void *function)
{
	const uint32_t *code = function;
	uintptr_t once_addr = 0, answer_addr = 0;

	if (code == NULL || !vtpv_decode_guest_check((uintptr_t)code, code, &once_addr, &answer_addr)) {
		vtpv_say("paravirtual decoders: VideoToolbox's guest check is not the code expected: left alone");
		return false;
	}
	volatile long *once = (volatile long *)once_addr;
	volatile int32_t *answer = (volatile int32_t *)answer_addr;

	if (*once != -1) {
		return false;   /* never asked: nothing to clear */
	}
	vtpv_say("paravirtual decoders: VideoToolbox had asked already (answer %d): asking again", (int)*answer);
	*once = 0;
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	return true;
}

/* called from videodec.c's constructor, before its decoders are registered */
void
vtpv_start(void)
{
	bool asked = vtpv_asked;
	int patched = asked ? 0 : take_over();
	void *check = dlsym(RTLD_DEFAULT, "VTParavirtualizationIsRunningInGuest");
	bool (*in_guest)(void) = (bool (*)(void))check;
	int yes = in_guest != NULL ? in_guest() : -1;
	bool again = false;

	if (check != NULL && yes == 0 && !vtpv_asked && patched == 4 && access("/private/var/tmp/vtpv-off", F_OK) != 0 &&
	    clear_guest_check(ptrauth_strip(check, ptrauth_key_function_pointer))) {
		again = true;
		yes = in_guest();
	}
	vtpv_say("paravirtual decoders: %d of 4 patched; VideoToolbox in guest %d (asked %s%s)", patched, yes,
	    asked ? "before" : vtpv_asked ? "now" : "never", again ? ", second time" : "");
}
