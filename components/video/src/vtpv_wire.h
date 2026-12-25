/*
 * vtpv_wire.h: pure-C wire framing, bounds helpers, and VideoToolbox guest-check matcher for vtparavirt.c / videodec.c.
 *
 * Kept free of Darwin/FFmpeg headers so host tests (workbench/vtparavirt_test.c) compile and fuzz the exact production
 * framing, overflow guards, YUV plane bounds checks, and ARM64 instruction matcher under ASan + UBSan.
 */
#ifndef HAKIOS_VIDEO_VTPV_WIRE_H
#define HAKIOS_VIDEO_VTPV_WIRE_H

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VTPV_CC(a, b, c, d) \
	((uint32_t)(uint8_t)(a) << 24 | (uint32_t)(uint8_t)(b) << 16 | (uint32_t)(uint8_t)(c) << 8 | (uint8_t)(d))

enum {
	VTPV_FLAG_REQUEST      = 1,
	VTPV_FLAG_HOST_REQUEST = 2,
	VTPV_FLAG_REPLY        = 4,
	VTPV_FLAG_GUEST_REPLY  = 8,
};

#define VTPV_HEADER_BYTES        48u
#define VTPV_MAX_MSG_BYTES       (64u << 20)
#define VTPV_MAX_FRAME_BYTES     (64u << 20)
#define VTPV_MAX_EXTRADATA_BYTES (1u << 20)
#define VTPV_MAX_DIM             8192u

static inline uint32_t
vtpv_be32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static inline uint64_t
vtpv_be64(const uint8_t *p)
{
	return (uint64_t)vtpv_be32(p) << 32 | vtpv_be32(p + 4);
}

static inline void
vtpv_put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 24);
	p[1] = (uint8_t)(v >> 16);
	p[2] = (uint8_t)(v >> 8);
	p[3] = (uint8_t)v;
}

static inline void
vtpv_put64(uint8_t *p, uint64_t v)
{
	vtpv_put32(p, (uint32_t)(v >> 32));
	vtpv_put32(p + 4, (uint32_t)v);
}

struct vtpv_atom {
	uint32_t type;
	const uint8_t *body;
	uint32_t size;
};

static inline bool
vtpv_next_atom(const uint8_t **at, const uint8_t *end, struct vtpv_atom *a)
{
	if (*at == NULL || end == NULL || *at > end || (size_t)(end - *at) < 8u) {
		return false;
	}
	uint32_t size = vtpv_be32(*at);
	if (size < 8u || (size_t)size > (size_t)(end - *at)) {
		return false;
	}
	a->type = vtpv_be32(*at + 4);
	a->body = *at + 8;
	a->size = size - 8u;
	*at += size;
	return true;
}

static inline bool
vtpv_find_atom(const uint8_t *body, uint32_t size, uint32_t type, struct vtpv_atom *out)
{
	if (body == NULL && size != 0) {
		return false;
	}
	const uint8_t *at = body, *end = body + size;
	struct vtpv_atom a;

	while (vtpv_next_atom(&at, end, &a)) {
		if (a.type == type) {
			*out = a;
			return true;
		}
	}
	return false;
}

struct vtpv_header {
	uint32_t type;
	uint32_t flags;
	uint8_t uuid[16];
	uint64_t request;
};

static inline bool
vtpv_read_header(const uint8_t *m, uint32_t n, struct vtpv_header *h)
{
	if (m == NULL || n < VTPV_HEADER_BYTES || vtpv_be32(m) != VTPV_HEADER_BYTES ||
	    vtpv_be32(m + 4) != VTPV_CC('v', 't', 'p', 'v')) {
		return false;
	}
	h->type = vtpv_be32(m + 8);
	h->flags = vtpv_be32(m + 12);
	memcpy(h->uuid, m + 16, 16);
	h->request = vtpv_be64(m + 32);
	return true;
}

static inline bool
vtpv_param(const uint8_t *m, uint32_t n, uint32_t key, uint32_t *type, const uint8_t **value, uint32_t *size)
{
	if (m == NULL && n != 0) {
		return false;
	}
	const uint8_t *at = m, *end = m + n;
	struct vtpv_atom a;

	while (vtpv_next_atom(&at, end, &a)) {
		if (a.type != VTPV_CC('p', 'a', 'r', 'a') || a.size < 8u || vtpv_be32(a.body) != key) {
			continue;
		}
		*type = vtpv_be32(a.body + 4);
		*value = a.body + 8;
		*size = a.size - 8u;
		return true;
	}
	return false;
}

static inline bool
vtpv_param_s64(const uint8_t *m, uint32_t n, uint32_t key, int64_t *v)
{
	uint32_t type, size;
	const uint8_t *value;

	if (!vtpv_param(m, n, key, &type, &value, &size) || type != VTPV_CC('=', 's', '6', '4') || size < 8u) {
		return false;
	}
	*v = (int64_t)vtpv_be64(value);
	return true;
}

static inline bool
vtpv_param_s32(const uint8_t *m, uint32_t n, uint32_t key, int32_t *v)
{
	uint32_t type, size;
	const uint8_t *value;

	if (!vtpv_param(m, n, key, &type, &value, &size) ||
	    (type != VTPV_CC('=', 's', '3', '2') && type != VTPV_CC('=', 'u', '3', '2')) || size < 4u) {
		return false;
	}
	*v = (int32_t)vtpv_be32(value);
	return true;
}

struct vtpv_writer {
	uint8_t *bytes;
	uint32_t length;
	uint32_t capacity;
	bool failed;
};

static inline void
vtpv_w_bytes(struct vtpv_writer *w, const void *src, uint32_t n)
{
	if (w->failed || n == 0) {
		return;
	}
	if (src == NULL || n > VTPV_MAX_MSG_BYTES || w->length > VTPV_MAX_MSG_BYTES - n) {
		w->failed = true;
		return;
	}
	uint32_t need = w->length + n;
	if (need > w->capacity) {
		uint64_t cap64 = (uint64_t)need * 2u + 256u;
		if (cap64 > VTPV_MAX_MSG_BYTES) {
			cap64 = VTPV_MAX_MSG_BYTES;
		}
		uint8_t *grown = (uint8_t *)realloc(w->bytes, (size_t)cap64);
		if (grown == NULL) {
			w->failed = true;
			return;
		}
		w->bytes = grown;
		w->capacity = (uint32_t)cap64;
	}
	memcpy(w->bytes + w->length, src, n);
	w->length += n;
}

static inline void
vtpv_w_header(struct vtpv_writer *w, uint32_t type, uint32_t flags, const uint8_t uuid[16], uint64_t request)
{
	uint8_t h[VTPV_HEADER_BYTES] = { 0 };

	vtpv_put32(h, VTPV_HEADER_BYTES);
	vtpv_put32(h + 4, VTPV_CC('v', 't', 'p', 'v'));
	vtpv_put32(h + 8, type);
	vtpv_put32(h + 12, flags);
	memcpy(h + 16, uuid, 16);
	vtpv_put64(h + 32, request);
	vtpv_w_bytes(w, h, VTPV_HEADER_BYTES);
}

static inline void
vtpv_w_para(struct vtpv_writer *w, uint32_t key, uint32_t type, const void *value, uint32_t n)
{
	uint8_t prefix[16];

	if (n > VTPV_MAX_MSG_BYTES - 16u) {
		w->failed = true;
		return;
	}
	vtpv_put32(prefix, 16u + n);
	vtpv_put32(prefix + 4, VTPV_CC('p', 'a', 'r', 'a'));
	vtpv_put32(prefix + 8, key);
	vtpv_put32(prefix + 12, type);
	vtpv_w_bytes(w, prefix, 16u);
	vtpv_w_bytes(w, value, n);
}

static inline void
vtpv_w_s32(struct vtpv_writer *w, uint32_t key, int32_t v)
{
	uint8_t b[4];
	vtpv_put32(b, (uint32_t)v);
	vtpv_w_para(w, key, VTPV_CC('=', 's', '3', '2'), b, 4u);
}

static inline void
vtpv_w_u32(struct vtpv_writer *w, uint32_t key, uint32_t v)
{
	uint8_t b[4];
	vtpv_put32(b, v);
	vtpv_w_para(w, key, VTPV_CC('=', 'u', '3', '2'), b, 4u);
}

static inline void
vtpv_w_s64(struct vtpv_writer *w, uint32_t key, int64_t v)
{
	uint8_t b[8];
	vtpv_put64(b, (uint64_t)v);
	vtpv_w_para(w, key, VTPV_CC('=', 's', '6', '4'), b, 8u);
}

static inline void
vtpv_w_uuid(struct vtpv_writer *w, uint32_t key, const uint8_t u[16])
{
	vtpv_w_para(w, key, VTPV_CC('=', 'u', 'u', 'i'), u, 16u);
}

struct vtpv_segment {
	const void *bytes;
	size_t length;
};

/* Overflow-safe sum of scatter-gather wire message segments. */
static inline bool
vtpv_segments_total(const struct vtpv_segment *segments, size_t count, size_t *out_total)
{
	if (segments == NULL || count == 0 || out_total == NULL) {
		return false;
	}
	size_t total = 0;
	for (size_t i = 0; i < count; i++) {
		if (segments[i].bytes == NULL || segments[i].length > (size_t)VTPV_MAX_MSG_BYTES - total) {
			return false;
		}
		total += segments[i].length;
	}
	if (total < VTPV_HEADER_BYTES) {
		return false;
	}
	*out_total = total;
	return true;
}

/*
 * Validate dimensions, plane extents, and row strides before copying a planar 4:2:0 AVFrame into a bi-planar
 * NV12 (8-bit) or P010 (10-bit) destination surface. Outputs clamped (w, h, cw, ch) safe for all plane accesses.
 */
static inline bool
vtpv_check_yuv_plane_bounds(int src_w, int src_h, int depth,
    int src_ls0, int src_ls1, int src_ls2,
    size_t dst_y_w, size_t dst_y_h, size_t dst_y_stride,
    size_t dst_uv_w, size_t dst_uv_h, size_t dst_uv_stride,
    int *out_w, int *out_h, int *out_cw, int *out_ch)
{
	if (src_w <= 0 || src_h <= 0 || (uint32_t)src_w > VTPV_MAX_DIM || (uint32_t)src_h > VTPV_MAX_DIM) {
		return false;
	}
	if (depth != 8 && depth != 10) {
		return false;
	}
	if (dst_y_w == 0 || dst_y_h == 0 || dst_uv_w == 0 || dst_uv_h == 0) {
		return false;
	}
	if (dst_y_w > VTPV_MAX_DIM || dst_y_h > VTPV_MAX_DIM || dst_uv_w > VTPV_MAX_DIM || dst_uv_h > VTPV_MAX_DIM) {
		return false;
	}
	int w = src_w < (int)dst_y_w ? src_w : (int)dst_y_w;
	int h = src_h < (int)dst_y_h ? src_h : (int)dst_y_h;
	int cw = (w + 1) / 2;
	int ch = (h + 1) / 2;
	if (cw <= 0 || ch <= 0 || (size_t)cw > dst_uv_w || (size_t)ch > dst_uv_h) {
		return false;
	}
	size_t bps = depth == 8 ? 1u : 2u;
	size_t y_row_bytes = (size_t)w * bps;
	size_t uv_src_bytes = (size_t)cw * bps;
	size_t uv_dst_bytes = (size_t)cw * 2u * bps;

	if (dst_y_stride < y_row_bytes || dst_uv_stride < uv_dst_bytes) {
		return false;
	}
	/* Reject insufficient source linesizes (handle negative linesizes safely via int64_t magnitude). */
	int64_t ls0_abs = src_ls0 < 0 ? -(int64_t)src_ls0 : (int64_t)src_ls0;
	int64_t ls1_abs = src_ls1 < 0 ? -(int64_t)src_ls1 : (int64_t)src_ls1;
	int64_t ls2_abs = src_ls2 < 0 ? -(int64_t)src_ls2 : (int64_t)src_ls2;
	if ((uint64_t)ls0_abs < y_row_bytes || (uint64_t)ls1_abs < uv_src_bytes || (uint64_t)ls2_abs < uv_src_bytes) {
		return false;
	}
	*out_w = w;
	*out_h = h;
	*out_cw = cw;
	*out_ch = ch;
	return true;
}

/*
 * Masked ARM64 instruction matcher for VideoToolbox's VTParavirtualizationIsRunningInGuest:
 *   [0] adrp x8, #page          (opcode+Rd masked: works across 24A437, 24B119, and future dyld cache slides)
 *   [1] ldr  x8, [x8, #imm8*8]  (dispatch_once predicate)
 *   [2] cmn  x8, #1
 *   [3] b.ne #24
 *   [4] adrp x8, #page
 *   [5] ldr  w8, [x8, #imm8*4]  (cached answer)
 *   [6] cmp  w8, #0
 *   [7] cset w0, eq
 */
static inline bool
vtpv_match_guest_check(const uint32_t code[8])
{
	if (code == NULL) {
		return false;
	}
	return (code[0] & 0x9f00001fu) == 0x90000008u &&
	       (code[1] & 0xffc003ffu) == 0xf9400108u &&
	       code[2] == 0xb100051fu &&
	       code[3] == 0x540000c1u &&
	       (code[4] & 0x9f00001fu) == 0x90000008u &&
	       (code[5] & 0xffc003ffu) == 0xb9400108u &&
	       code[6] == 0x7100011fu &&
	       code[7] == 0x1a9f17e0u;
}

static inline uintptr_t
vtpv_adrp_page(uintptr_t pc, uint32_t w)
{
	int64_t imm = (int64_t)((((w >> 5) & 0x7ffffu) << 2) | ((w >> 29) & 3u));

	if (imm & (1 << 20)) {
		imm -= 1 << 21;
	}
	return (pc & ~(uintptr_t)0xfffu) + (uintptr_t)((uint64_t)imm << 12);
}

static inline bool
vtpv_decode_guest_check(uintptr_t pc, const uint32_t code[8], uintptr_t *once_addr, uintptr_t *answer_addr)
{
	if (!vtpv_match_guest_check(code)) {
		return false;
	}
	if (once_addr != NULL) {
		*once_addr = vtpv_adrp_page(pc, code[0]) + (uintptr_t)(((code[1] >> 10) & 0xfffu) * 8u);
	}
	if (answer_addr != NULL) {
		*answer_addr = vtpv_adrp_page(pc + 16u, code[4]) + (uintptr_t)(((code[5] >> 10) & 0xfffu) * 4u);
	}
	return true;
}

/*
 * Encode a single-object binary plist (bool 'b', ASCII string 's', or raw data 'd') into out[0..capacity).
 * Enforces strict bounds checks BEFORE every header/payload/offset-table/trailer write so capacity - at
 * can never underflow and no write can overrun out. Returns exact written byte length, or 0 on overflow/error.
 */
#define VTPV_TINY_PLIST_BUF_SIZE 2048u

static inline uint32_t
vtpv_tiny_plist(uint8_t *out, uint32_t capacity, char kind, const void *data, uint32_t n)
{
	uint32_t at = 0;
	uint8_t head[4];
	uint32_t head_n = 0;

	if (out == NULL) {
		return 0u;
	}
	if (kind != 'b' && kind != 's' && kind != 'd') {
		return 0u;
	}
	if (kind != 'b' && ((n != 0u && data == NULL) || n > 0xffffu)) {
		return 0u;
	}

#define VTPV_TP_PUT(src, count) do { \
	uint32_t _cnt = (uint32_t)(count); \
	if (_cnt > capacity - at) { \
		return 0u; \
	} \
	if (_cnt > 0u) { \
		memcpy(out + at, (src), _cnt); \
		at += _cnt; \
	} \
} while (0)

	VTPV_TP_PUT("bplist00", 8u);
	if (kind == 'b') {
		head[head_n++] = n ? 0x09u : 0x08u;
		VTPV_TP_PUT(head, head_n);
	} else {
		uint8_t high = kind == 's' ? 0x50u : 0x40u;

		if (n < 15u) {
			head[head_n++] = (uint8_t)(high | n);
		} else if (n < 256u) {
			head[head_n++] = (uint8_t)(high | 0x0fu);
			head[head_n++] = 0x10u;
			head[head_n++] = (uint8_t)n;
		} else {
			head[head_n++] = (uint8_t)(high | 0x0fu);
			head[head_n++] = 0x11u;
			head[head_n++] = (uint8_t)(n >> 8);
			head[head_n++] = (uint8_t)n;
		}
		VTPV_TP_PUT(head, head_n);
		if (n > 0u) {
			VTPV_TP_PUT(data, n);
		}
	}
	uint32_t table = at;
	uint8_t eight = 8u;
	uint8_t trailer[32] = { 0 };

	VTPV_TP_PUT(&eight, 1u);
	trailer[6] = 1u;
	trailer[7] = 1u;
	vtpv_put64(trailer + 8, 1u);
	vtpv_put64(trailer + 24, table);
	VTPV_TP_PUT(trailer, 32u);
#undef VTPV_TP_PUT
	return at;
}

/*
 * Build an AVCDecoderConfigurationRecord (avcC) from single SPS + PPS parameter sets.
 * Worst-case output for 256-byte SPS + 256-byte PPS is 11 + 256 + 256 = 523 bytes.
 */
static inline uint32_t
vtpv_avc_record(const uint8_t *sps, uint32_t sps_size, const uint8_t *pps, uint32_t pps_size,
    uint8_t *out, uint32_t capacity)
{
	uint32_t at = 0;

	if (sps == NULL || pps == NULL || out == NULL || sps_size < 4u || sps_size > 256u ||
	    pps_size == 0u || pps_size > 256u || 11u + sps_size + pps_size > capacity) {
		return 0u;
	}
	out[at++] = 1u;
	out[at++] = sps[1];
	out[at++] = sps[2];
	out[at++] = sps[3];
	out[at++] = 0xffu;
	out[at++] = 0xe1u;
	out[at++] = (uint8_t)(sps_size >> 8);
	out[at++] = (uint8_t)sps_size;
	memcpy(out + at, sps, sps_size);
	at += sps_size;
	out[at++] = 1u;
	out[at++] = (uint8_t)(pps_size >> 8);
	out[at++] = (uint8_t)pps_size;
	memcpy(out + at, pps, pps_size);
	at += pps_size;
	return at;
}

/*
 * Annex-B layer span -> length-prefixed AVCC conversion helpers (exact-size measurement + bounds-checked pack).
 */
struct vtpv_annexb_layer {
	const uint8_t *buf;
	const int *nal_lengths;
	int nal_count;
};

static inline bool
vtpv_strip_annexb_nal(const uint8_t *p, uint32_t len, const uint8_t **nal_out, uint32_t *size_out)
{
	const uint8_t *nal = p, *end = p + len;

	while (nal + 3 <= end && !(nal[0] == 0u && nal[1] == 0u && nal[2] == 1u)) {
		nal++;
	}
	if (nal + 3 > end) {
		return false;
	}
	nal += 3;
	uint32_t n = (uint32_t)(end - nal);
	if (n == 0u) {
		return false;
	}
	*nal_out = nal;
	*size_out = n;
	return true;
}

static inline bool
vtpv_avcc_measure_layers(const struct vtpv_annexb_layer *layers, int layer_count,
    uint32_t max_bytes, uint32_t *out_bytes)
{
	uint32_t total = 0u;

	if (out_bytes == NULL || layer_count < 0 || (layer_count > 0 && layers == NULL)) {
		return false;
	}
	for (int l = 0; l < layer_count; l++) {
		const struct vtpv_annexb_layer *layer = &layers[l];
		if (layer->nal_count < 0) {
			return false;
		}
		if (layer->nal_count == 0) {
			continue;
		}
		if (layer->buf == NULL || layer->nal_lengths == NULL) {
			return false;
		}
		const uint8_t *p = layer->buf;
		for (int i = 0; i < layer->nal_count; i++) {
			int len = layer->nal_lengths[i];
			if (len <= 0) {
				if (len < 0) {
					return false;
				}
				continue;
			}
			const uint8_t *nal = NULL;
			uint32_t n = 0u;
			if (vtpv_strip_annexb_nal(p, (uint32_t)len, &nal, &n)) {
				unsigned type = nal[0] & 0x1fu;
				if (type != 7u && type != 8u && type != 9u && type != 6u && type != 14u) {
					if (n > max_bytes || 4u > max_bytes - n || total > max_bytes - (4u + n)) {
						return false;
					}
					total += 4u + n;
				}
			}
			p += (size_t)len;
		}
	}
	*out_bytes = total;
	return true;
}

static inline bool
vtpv_avcc_pack_layers(const struct vtpv_annexb_layer *layers, int layer_count,
    uint8_t *avcc, uint32_t avcc_cap, uint32_t *out_size, bool *out_picture, bool *out_key,
    uint8_t sps_out[256], uint32_t *sps_size, uint8_t pps_out[256], uint32_t *pps_size, bool *ps_changed)
{
	uint32_t avcc_size = 0u;
	bool picture = false, key = false;

	if (out_size == NULL || out_picture == NULL || out_key == NULL || layer_count < 0 ||
	    (layer_count > 0 && layers == NULL) || (avcc_cap > 0u && avcc == NULL)) {
		return false;
	}
	for (int l = 0; l < layer_count; l++) {
		const struct vtpv_annexb_layer *layer = &layers[l];
		if (layer->nal_count < 0) {
			return false;
		}
		if (layer->nal_count == 0) {
			continue;
		}
		if (layer->buf == NULL || layer->nal_lengths == NULL) {
			return false;
		}
		const uint8_t *p = layer->buf;
		for (int i = 0; i < layer->nal_count; i++) {
			int len = layer->nal_lengths[i];
			if (len <= 0) {
				if (len < 0) {
					return false;
				}
				continue;
			}
			const uint8_t *nal = NULL;
			uint32_t n = 0u;
			if (vtpv_strip_annexb_nal(p, (uint32_t)len, &nal, &n)) {
				unsigned type = nal[0] & 0x1fu;
				if (type == 7u || type == 8u) {
					uint8_t *set = type == 7u ? sps_out : pps_out;
					uint32_t *set_size = type == 7u ? sps_size : pps_size;
					if (set != NULL && set_size != NULL && n <= 256u &&
					    (n != *set_size || memcmp(set, nal, n) != 0)) {
						memcpy(set, nal, n);
						*set_size = n;
						if (ps_changed != NULL) {
							*ps_changed = true;
						}
					}
				} else if (type != 9u && type != 6u && type != 14u) {
					if (type >= 1u && type <= 5u) {
						picture = true;
						key |= (type == 5u);
					}
					if (n > avcc_cap || 4u > avcc_cap - n || avcc_size > avcc_cap - (4u + n)) {
						return false;
					}
					vtpv_put32(avcc + avcc_size, n);
					memcpy(avcc + avcc_size + 4u, nal, n);
					avcc_size += 4u + n;
				}
			}
			p += (size_t)len;
		}
	}
	*out_size = avcc_size;
	*out_picture = picture;
	*out_key = key;
	return true;
}

#endif /* HAKIOS_VIDEO_VTPV_WIRE_H */
