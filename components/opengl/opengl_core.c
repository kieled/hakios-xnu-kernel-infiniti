/*
 * Enable OpenGL (com.ioshyper.opengl, 2026-11-13): OpenGL ES for applications -- games -- on a phone whose iOS has no
 * OpenGL ES driver. Applications get no GPU here (the Adreno draws only for the window server, through Metal), so an
 * app that makes an EAGLContext crashed (Geometry Dash: SIGSEGV 1.4 s after launch, 11-11).
 *
 * The same idea as upstream's userland/src/eagl.c, which does it for CoreAnimation in the window server: iOS's
 * OpenGLES.framework hands every gl* call of the current context to a table of functions it gets from
 * -[EAGLContext getMacroContextPrivate] (entry(table[0], arguments...) at iOS's own offsets, src/eagl_slots.txt). Ours
 * comes from userland/mkeagl.py and passes every entry on, untouched, to Mesa (tools/mk-mesa.sh, the software driver
 * softpipe, in the system image as /redwood/lib/libOSMesa.8.dylib) through src/gl_osmesa.c's off-screen contexts.
 * None of eagl.c's hand-written entries are here: they bend OpenGL ES to CoreAnimation's habits, not a game's.
 *
 * What an application asks of EAGLContext besides the table, done here:
 *   -initWithAPI: (and the sharegroup / properties forms)   a Mesa OpenGL ES 2 or 3 context
 *   -API, -getMacroContextPrivate, -setParameter:to:, -sharegroup, -dealloc
 *   -renderbufferStorage:fromDrawable:   the renderbuffer bound gets storage the size of the CAEAGLLayer (times its
 *                                        contentsScale, times boot-arg gl_scale=N tenths: default 10 = the layer's
 *                                        points x 1 -- softpipe draws every pixel with the processor)
 *   -presentRenderbuffer:                its pixels read back (glReadPixels), turned right way up, and given to the
 *                                        layer as its contents (a CGImage; CoreAnimation scales it to the layer)
 * Every gl* call is passed on with the context made the calling thread's first (EAGL_ENTER), so a game that draws on
 * a thread of its own works as on the main one.
 * Logging: lines "EnableOpenGL[program pid]: ..." to the console (an application's stderr is /dev/null).
 */
#include <arm_neon.h>
#include <CoreFoundation/CoreFoundation.h>
#include <CoreGraphics/CoreGraphics.h>
#include <IOSurface/IOSurfaceRef.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <mach/mach_time.h>
#include <notify.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <unistd.h>

#include "hakios.gl.h"

/* ---- OpenGL ES types, as eagl.c has them, for the generated declarations ---------------------------------------- */
typedef unsigned int GLenum, GLbitfield, GLuint;
typedef int GLint, GLsizei, GLfixed, GLclampx;
typedef unsigned char GLboolean, GLubyte;
typedef signed char GLbyte;
typedef short GLshort;
typedef unsigned short GLushort, GLhalf;
typedef float GLfloat, GLclampf;
typedef double GLdouble, GLclampd;
typedef char GLchar;
typedef void GLvoid;
typedef long GLintptr, GLsizeiptr;
typedef int64_t GLint64;
typedef uint64_t GLuint64;
typedef struct __GLsync *GLsync;
typedef void *GLeglImageOES;
typedef void (*GLDEBUGPROC)(GLenum, GLenum, GLuint, GLenum, GLsizei, const GLchar *, const void *);
typedef GLDEBUGPROC GLDEBUGPROCKHR;

#define GL_UNSIGNED_BYTE                0x1401
#define GL_RGBA                         0x1908
#define GL_VERSION                      0x1f02
#define GL_RENDERER                     0x1f01
#define GL_PACK_ALIGNMENT               0x0d05
#define GL_PACK_ROW_LENGTH              0x0d02
#define GL_RGBA8                        0x8058
#define GL_FRAMEBUFFER_BINDING          0x8ca6
#define GL_RENDERBUFFER_BINDING         0x8ca7
#define GL_COLOR_ATTACHMENT0            0x8ce0
#define GL_FRAMEBUFFER                  0x8d40
#define GL_RENDERBUFFER                 0x8d41
#define GL_PIXEL_PACK_BUFFER_BINDING    0x88ed
#define GL_PIXEL_PACK_BUFFER            0x88eb
#define GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE   0x8cd0
#define GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME   0x8cd1
#define GL_RENDERBUFFER_WIDTH           0x8d42
#define GL_RENDERBUFFER_HEIGHT          0x8d43
#define GL_RENDERBUFFER_INTERNAL_FORMAT 0x8d44
#define GL_RENDERBUFFER_SAMPLES         0x8cab
#define GL_READ_FRAMEBUFFER             0x8ca8
#define GL_DRAW_FRAMEBUFFER             0x8ca9
#define GL_READ_FRAMEBUFFER_BINDING     0x8caa
#define GL_DRAW_FRAMEBUFFER_BINDING     0x8ca6
#define GL_COLOR_BUFFER_BIT             0x4000
#define GL_NEAREST                      0x2600
#define GL_LINEAR                       0x2601

#define SLOTS           0x440           /* entries of the table (eagl.c's size: more than iOS's) */

static void say(const char *format, ...) __attribute__((format(printf, 1, 2)));

/*
 * Run 5 (gl_dump=1, 15:05; work/tweaks-src/EnableOpenGL/dis.py): iOS 16.5's OpenGLES keeps the current context in the
 * thread's TSD slot 30 (TPIDRRO_EL0 + 240) as a pointer to the EAGLContext's _private struct
 * {id object, id, u64, u32 flags, then the macro context: rctx and the dispatch table}; glGetString is
 * `p = tsd[30]; if (!p) return 0; return p[976](p[32], name)` (976 - 32 = table offset 0x3b0), +currentContext returns
 * p[0], -getMacroContextPrivate returns p + 32, and +setCurrentContext: stores the new context's _private in slot 30 --
 * calling two more functions unless bit 0 of byte 24 is set. So each of our contexts gets a stand-in _private: `head`
 * (object, 0, 0, flags 1) right before its table, and Apple's own +setCurrentContext: and gl* functions work unchanged.
 */
struct eagl {
	void *head[4];                  /* the stand-in _private: [0] the EAGLContext, byte 24 = 1; the table follows at +32 */
	void *table[SLOTS];             /* [0] is the context itself: every entry's first argument */
	id object;                      /* the EAGLContext */
	struct hakios_gl *gl;
	id group;                       /* (12-08) its EAGLSharegroup: -sharegroup, and what -initWithAPI:sharegroup: names */
	unsigned long api;
	uint64_t frames;
	GLint viewport[4], scissor[4];  /* as the application last set them (its full-size numbers) */
	bool have_viewport, have_scissor;
	GLuint freed_fb[32];            /* (1.24) framebuffer names the application deleted, kept (emptied) to be given again */
	int freed_count;
	GLuint resolve_fbo, resolve_rb; /* (1.16) a multisampled image resolved here before a scaled blit into a drawable */
	GLsizei resolve_w, resolve_h;
	GLint resolve_format;
	GLuint surface_fbo;             /* (12-09) ours: an IOSurface texture's drawing read back into its surface */
};

static __thread struct eagl *thread_current;    /* the context Mesa has as this thread's */

static void
enter(struct eagl *e)
{
	if (e != NULL && thread_current != e) {
		hakios_gl_make_current(e->gl);
		thread_current = e;
	}
}

/*
 * The generated entries write every call down while eagl_tracing is set: boot-arg gl_trace=N = the first N calls of the
 * program (run 3, 14:44: Geometry Dash died in strlen(NULL) right after its context was made -- which call gave it NULL?)
 */
static int eagl_tracing;
static unsigned trace_left;
static void eagl_trace(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void eagl_trace_floats(const float *values, int count) { (void)values; (void)count; }
static long eagl_missing(void *context, unsigned offset);
#define EAGL_ENTER(context, offset)     do { enter((struct eagl *)(context)); \
	eagl_tracing = trace_left > 0 ? (trace_left--, 1) : 0; } while (0)
/*
 * (3.5, 2026-12-07, Jetpack: black background, sprites as rectangles thrown all over the screen) after every passed-on call,
 * Mesa's error flag: the first 60 errors are said with the table offset of the call that raised them (eagl_slots.txt names
 * it), and the first 6 turn the trace on for the next 40 calls, with their arguments.
 * (12-09) That check had stayed ON in every build: each passed-on call ended in a glGetError, so every error the application
 * raised was taken before it could ask (System Check tex.max_size: "16385 x 4 gave no error"), and every call cost a second
 * call into Mesa. Now only with boot-arg gl_check=1, and what it -- or our own calls -- take out of Mesa is kept in
 * pending_error for the application's next glGetError (my_glGetError).
 */
static int gl_check;
static __thread GLenum pending_error;
static void eagl_check(unsigned offset);
#define EAGL_LEAVE(context, offset)     do { if (gl_check) eagl_check(offset); } while (0)

#define EAGL_GEN_DECLARATIONS
#include "eagl_gen.h"
#undef EAGL_GEN_DECLARATIONS

/* Mesa's error flag taken by us: kept for the application (the first one, as GL keeps it) */
static GLenum
keep_error(void)
{
	GLenum error = glGetError();

	if (error != 0 && pending_error == 0) {
		pending_error = error;
	}
	return error;
}

/* before calls of our own whose errors we look at: what the application has pending stays its */
static void
keep_errors(void)
{
	for (int i = 0; i < 8 && keep_error() != 0; i++) {
	}
}

static void
eagl_check(unsigned offset)
{
	static _Atomic unsigned said;
	GLenum error = keep_error();

	if (error != 0) {
		unsigned n = atomic_fetch_add(&said, 1);

		if (n < 60) {
			say("GL error %#x after table entry %#x\n", error, offset);
		}
		if (n < 6) {
			trace_left += 40;
		}
	}
}
/* (12-09) the application's glGetError: an error we took out of Mesa first (see keep_error), then Mesa's own */
static GLenum
my_glGetError(void *context)
{
	GLenum error;

	enter(context);
	if ((error = pending_error) != 0) {
		pending_error = 0;
		return error;
	}
	return glGetError();
}

/*
 * (12-09, System Check es2/es3.occlusion: "48 for the visible triangle, want 1") GL_ANY_SAMPLES_PASSED(_CONSERVATIVE) is a
 * yes/no query; through zink its result came back as the number of samples that passed. Each query's target is noted at
 * glBeginQuery (one entry, glBeginQueryEXT too) and such a result answered GL_TRUE / GL_FALSE.
 */
#define QUERY_TARGETS   256
static struct { void *e; GLuint id; GLenum target; } query_targets[QUERY_TARGETS];

static void
my_glBeginQuery(void *context, GLenum target, GLuint id)
{
	enter(context);
	query_targets[id % QUERY_TARGETS].e = context;
	query_targets[id % QUERY_TARGETS].id = id;
	query_targets[id % QUERY_TARGETS].target = target;
	glBeginQuery(target, id);
}

static void
my_glGetQueryObjectuiv(void *context, GLuint id, GLenum pname, GLuint *params)
{
	enter(context);
	glGetQueryObjectuiv(id, pname, params);
	if (pname == 0x8866 /* GL_QUERY_RESULT */ && params != NULL && query_targets[id % QUERY_TARGETS].e == context &&
	    query_targets[id % QUERY_TARGETS].id == id) {
		GLenum target = query_targets[id % QUERY_TARGETS].target;

		if (target == 0x8c2f /* GL_ANY_SAMPLES_PASSED */ || target == 0x8d6a /* ..._CONSERVATIVE */) {
			*params = *params != 0;
		}
	}
}

extern void glReadPixels(GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, void *);

/*
 * glGetString, said every time with its answer, and never NULL: Mesa answers NULL for a name it does not know, and a game
 * that measures the answer (strlen) dies of it.
 */
static const GLubyte *
my_glGetString(void *context, GLenum name)
{
	const GLubyte *answer;

	enter(context);
	answer = glGetString(name);
	say("glGetString(%#x): %.200s\n", name, answer != NULL ? (const char *)answer : "NULL -> \"\"");
	/*
	 * (2026-12-07, Jetpack Joyride) every iPhone GPU reads PVRTC and iOS games count on it; Mesa has none. The textures
	 * are decoded here (my_glCompressedTexImage2D), so the extension is named like on an iPhone.
	 */
	if (name == 0x1f03 /* GL_EXTENSIONS */ && answer != NULL && strstr((const char *)answer, "GL_IMG_texture_compression_pvrtc") == NULL) {
		static char *with_pvrtc;
		static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

		pthread_mutex_lock(&lock);
		if (with_pvrtc == NULL) {
			size_t n = strlen((const char *)answer);

			with_pvrtc = malloc(n + 40);
			if (with_pvrtc != NULL) {
				memcpy(with_pvrtc, answer, n);
				strcpy(with_pvrtc + n, n > 0 && answer[n - 1] != ' ' ? " GL_IMG_texture_compression_pvrtc" :
				    "GL_IMG_texture_compression_pvrtc");
			}
		}
		pthread_mutex_unlock(&lock);
		if (with_pvrtc != NULL) {
			return (const GLubyte *)with_pvrtc;
		}
	}
	return answer != NULL ? answer : (const GLubyte *)"";
}

/*
 * ---- PVRTC1 (2026-12-07, Jetpack Joyride: past its loading screen, "everything looks messed up") ----------------------
 * GL_IMG_texture_compression_pvrtc is on every iPhone, and Mesa (zink on Turnip) has no PVRTC at all: the upload fails and
 * the texture stays undefined. PVRTC1 4 and 2 bits a pixel are decoded here into RGBA8 and given to glTexImage2D. The
 * decoder follows the format as Imagination's PVRTDecompress describes it, per pixel: colours A and B bilinearly
 * interpolated between the four nearest blocks' centres (wrapping), the modulation of the pixel's own block (2 bpp: the
 * interpolated modes average their stored neighbours), punch-through alpha for 4 bpp mode 1.
 */
struct pvrtc {
	const uint32_t *words;  /* per block: [0] modulation, [1] colour */
	int bw, bh;             /* block size: 4 x 4 (4 bpp) or 8 x 4 (2 bpp) */
	int nx, ny;             /* blocks across, down */
};

static uint32_t
pvrtc_twiddle(uint32_t xsize, uint32_t ysize, uint32_t xpos, uint32_t ypos)
{
	uint32_t min_dim = xsize, max_value = ypos, twiddled = 0, src = 1, dst = 1;
	int shift = 0;

	if (ysize < xsize) {
		min_dim = ysize;
		max_value = xpos;
	}
	while (src < min_dim) {
		if (ypos & src) {
			twiddled |= dst;
		}
		if (xpos & src) {
			twiddled |= dst << 1;
		}
		src <<= 1;
		dst <<= 2;
		shift++;
	}
	max_value >>= shift;
	return twiddled | (max_value << (2 * shift));
}

static const uint32_t *
pvrtc_block(const struct pvrtc *t, int bx, int by)
{
	bx = ((bx % t->nx) + t->nx) % t->nx;
	by = ((by % t->ny) + t->ny) % t->ny;
	return t->words + 2 * pvrtc_twiddle((uint32_t)t->ny, (uint32_t)t->nx, (uint32_t)by, (uint32_t)bx);
}

/* colours A (low half of the colour word) and B (high half), as 5-bit r g b and 4-bit a */
static void
pvrtc_color_a(uint32_t c, int out[4])
{
	if (c & 0x8000) {
		out[0] = (c & 0x7c00) >> 10;
		out[1] = (c & 0x3e0) >> 5;
		out[2] = (c & 0x1e) | ((c & 0x1e) >> 4);
		out[3] = 0xf;
	} else {
		out[0] = ((c & 0xf00) >> 7) | ((c & 0xf00) >> 11);
		out[1] = ((c & 0xf0) >> 3) | ((c & 0xf0) >> 7);
		out[2] = ((c & 0xe) << 1) | ((c & 0xe) >> 2);
		out[3] = (c & 0x7000) >> 11;
	}
}

static void
pvrtc_color_b(uint32_t c, int out[4])
{
	if (c & 0x80000000u) {
		out[0] = (c & 0x7c000000) >> 26;
		out[1] = (c & 0x3e00000) >> 21;
		out[2] = (c & 0x1f0000) >> 16;
		out[3] = 0xf;
	} else {
		out[0] = ((c & 0xf000000) >> 23) | ((c & 0xf000000) >> 27);
		out[1] = ((c & 0xf00000) >> 19) | ((c & 0xf00000) >> 23);
		out[2] = ((c & 0xf0000) >> 15) | ((c & 0xf0000) >> 19);
		out[3] = (c & 0x70000000) >> 27;
	}
}

/*
 * 2 bpp: the stored modulation sample at (x, y) of the texture, as 0..3 (RepVals0 index), and the block's mode
 * (0 = 1 bit a pixel; 1 = average of 4; 2 = horizontal; 3 = vertical). In modes 1-3 only the (x ^ y) even pixels hold one.
 */
static int
pvrtc2_sample(const struct pvrtc *t, int x, int y, int *mode)
{
	int bx = x >= 0 ? x / 8 : -((7 - x) / 8), by = y >= 0 ? y / 4 : -((3 - y) / 4);
	const uint32_t *w = pvrtc_block(t, bx, by);
	uint32_t bits = w[0];
	int m = (int)(w[1] & 1), lx = x - bx * 8, ly = y - by * 4;

	if (m == 0) {
		*mode = 0;
		return ((bits >> (ly * 8 + lx)) & 1) ? 3 : 0;
	}
	if (bits & 1) {
		m = (bits & (1u << 20)) ? 3 : 2;
		bits = (bits & (1u << 21)) ? (bits | (1u << 20)) : (bits & ~(1u << 20));
	}
	bits = (bits & 2) ? (bits | 1) : (bits & ~1u);
	*mode = m;
	/* samples in order y, then x, only on (x ^ y) even pixels: 4 per row */
	return (int)((bits >> (2 * (ly * 4 + lx / 2))) & 3);
}

static void
pvrtc_decode(const void *data, int width, int height, int two_bpp, uint8_t *rgba)
{
	struct pvrtc t;
	int pw = two_bpp ? (width < 16 ? 16 : width) : (width < 8 ? 8 : width), ph = height < 8 ? 8 : height;
	static const int rep0[4] = { 0, 3, 5, 8 };

	t.words = data;
	t.bw = two_bpp ? 8 : 4;
	t.bh = 4;
	t.nx = pw / t.bw;
	t.ny = ph / t.bh;
	for (int y = 0; y < height; y++) {
		for (int x = 0; x < width; x++) {
			/* the four blocks whose centres surround the pixel, and its place between them */
			int gx = x - t.bw / 2, gy = y - t.bh / 2;
			int bx0 = gx >= 0 ? gx / t.bw : -((t.bw - 1 - gx) / t.bw), by0 = gy >= 0 ? gy / t.bh : -((t.bh - 1 - gy) / t.bh);
			int fx = gx - bx0 * t.bw, fy = gy - by0 * t.bh;
			const uint32_t *p = pvrtc_block(&t, bx0, by0), *q = pvrtc_block(&t, bx0 + 1, by0);
			const uint32_t *r = pvrtc_block(&t, bx0, by0 + 1), *s = pvrtc_block(&t, bx0 + 1, by0 + 1);
			int pa[4], qa[4], ra[4], sa[4], pb[4], qb[4], rb[4], sb[4], a[4], b[4];

			pvrtc_color_a(p[1], pa); pvrtc_color_a(q[1], qa); pvrtc_color_a(r[1], ra); pvrtc_color_a(s[1], sa);
			pvrtc_color_b(p[1], pb); pvrtc_color_b(q[1], qb); pvrtc_color_b(r[1], rb); pvrtc_color_b(s[1], sb);
			for (int k = 0; k < 4; k++) {
				int ta = (pa[k] * (t.bw - fx) + qa[k] * fx) * (4 - fy) + (ra[k] * (t.bw - fx) + sa[k] * fx) * fy;
				int tb = (pb[k] * (t.bw - fx) + qb[k] * fx) * (4 - fy) + (rb[k] * (t.bw - fx) + sb[k] * fx) * fy;

				if (!two_bpp) {         /* weights add up to 16 */
					a[k] = k < 3 ? (ta >> 6) + (ta >> 1) : (ta >> 4) + ta;
					b[k] = k < 3 ? (tb >> 6) + (tb >> 1) : (tb >> 4) + tb;
				} else {                /* 32 */
					a[k] = k < 3 ? (ta >> 7) + (ta >> 2) : (ta >> 5) + (ta >> 1);
					b[k] = k < 3 ? (tb >> 7) + (tb >> 2) : (tb >> 5) + (tb >> 1);
				}
			}
			/* the modulation, from the pixel's own block */
			int mod, punch = 0;

			if (!two_bpp) {
				const uint32_t *w = pvrtc_block(&t, x / 4, y / 4);
				int v = (int)((w[0] >> (2 * ((y & 3) * 4 + (x & 3)))) & 3);

				if (w[1] & 1) {
					static const int m1[4] = { 0, 4, 4, 8 };

					punch = v == 2;
					mod = m1[v];
				} else {
					static const int m0[4] = { 0, 3, 5, 8 };

					mod = m0[v];
				}
			} else {
				int mode, v = pvrtc2_sample(&t, x, y, &mode), m2;

				if (mode == 0 || ((x ^ y) & 1) == 0) {
					mod = rep0[v];
				} else if (mode == 1) {
					mod = (rep0[pvrtc2_sample(&t, x, y - 1, &m2)] + rep0[pvrtc2_sample(&t, x, y + 1, &m2)] +
					    rep0[pvrtc2_sample(&t, x - 1, y, &m2)] + rep0[pvrtc2_sample(&t, x + 1, y, &m2)] + 2) / 4;
				} else if (mode == 2) {
					mod = (rep0[pvrtc2_sample(&t, x - 1, y, &m2)] + rep0[pvrtc2_sample(&t, x + 1, y, &m2)] + 1) / 2;
				} else {
					mod = (rep0[pvrtc2_sample(&t, x, y - 1, &m2)] + rep0[pvrtc2_sample(&t, x, y + 1, &m2)] + 1) / 2;
				}
			}
			uint8_t *o = rgba + 4 * ((size_t)y * (size_t)width + (size_t)x);

			for (int k = 0; k < 4; k++) {
				int v = (a[k] * (8 - mod) + b[k] * mod) / 8;

				o[k] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
			}
			if (punch) {
				o[3] = 0;
			}
		}
	}
}

static void
my_glCompressedTexImage2D(void *context, GLenum target, GLint level, GLenum format, GLsizei width, GLsizei height, GLint border,
    GLsizei size, const void *data)
{
	static _Atomic unsigned said;
	int pvrtc = format >= 0x8c00 && format <= 0x8c03;
	int two_bpp = format == 0x8c01 || format == 0x8c03;

	enter(context);
	if (atomic_fetch_add(&said, 1) < 40) {
		say("compressed texture: format %#x, level %d, %d x %d, %d bytes%s\n", format, level, width, height, size,
		    pvrtc ? " (PVRTC: decoded here)" : "");
	}
	if (pvrtc && data != NULL && width > 0 && height > 0) {
		int pw = two_bpp ? (width < 16 ? 16 : width) : (width < 8 ? 8 : width), ph = height < 8 ? 8 : height;
		size_t need = (size_t)pw * (size_t)ph * (two_bpp ? 2 : 4) / 8;
		uint8_t *rgba;

		if ((size_t)size >= need && (pw & (pw - 1)) == 0 && (ph & (ph - 1)) == 0 &&
		    (rgba = malloc((size_t)width * (size_t)height * 4)) != NULL) {
			GLint unpack = 4;

			pvrtc_decode(data, width, height, two_bpp, rgba);
			glGetIntegerv(0x0cf5 /* GL_UNPACK_ALIGNMENT */, &unpack);
			glPixelStorei(0x0cf5, 1);
			glTexImage2D(target, level, (GLint)GL_RGBA, width, height, border, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
			glPixelStorei(0x0cf5, unpack);
			free(rgba);
			return;
		}
		say("compressed texture: PVRTC %d x %d with %d bytes (need %zu) not decoded\n", width, height, size, need);
	}
	glCompressedTexImage2D(target, level, format, width, height, border, size, data);
}

static void
my_glCompressedTexSubImage2D(void *context, GLenum target, GLint level, GLint x, GLint y, GLsizei width, GLsizei height,
    GLenum format, GLsizei size, const void *data)
{
	static _Atomic unsigned said;

	enter(context);
	if (atomic_fetch_add(&said, 1) < 20) {
		say("compressed texture part: format %#x, level %d, at %d,%d %d x %d, %d bytes%s\n", format, level, x, y, width,
		    height, size, format >= 0x8c00 && format <= 0x8c03 ? " (PVRTC: NOT handled)" : "");
	}
	glCompressedTexSubImage2D(target, level, x, y, width, height, format, size, data);
}

/*
 * Run 8 (15:42): Geometry Dash RUNS (music plays) but drew nothing recognisable: it set glViewport(0, 0, 2436, 1125) --
 * its layer's pixels (812 x 375 points x 3) -- on a renderbuffer of 812 x 375 (gl_scale 10: softpipe draws every pixel
 * with the processor). So the drawable stays small and the application is shown the full size: its renderbuffer's
 * width / height read as the full ones, and while the bound framebuffer draws into a drawable, its viewport and scissor
 * are scaled down to the storage. Render targets of its own (textures) are left as they are.
 */
static bool drawable_scale(struct eagl *e, GLuint renderbuffer, double *sx, double *sy, GLint *full_w, GLint *full_h);
/* (1.17) defined beside the drawables, entries of the table: see companion_size() */
static void my_glRenderbufferStorage(void *context, GLenum target, GLenum format, GLsizei width, GLsizei height);
static void my_glRenderbufferStorageMultisample(void *context, GLenum target, GLsizei samples, GLenum format, GLsizei width,
    GLsizei height);
static GLenum my_glCheckFramebufferStatus(void *context, GLenum target);
static void my_glInvalidateFramebuffer(void *context, GLenum target, GLsizei count, const GLenum *attachments);
static bool texture_scale(struct eagl *e, GLuint texture, double *sx, double *sy);    /* (3.5) see companion textures */
static void my_glTexImage2D(void *context, GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height,
    GLint border, GLenum format, GLenum type, const void *data);
static void my_glDeleteTextures(void *context, GLsizei n, const GLuint *textures);
static void my_glBindAttribLocation(void *context, GLuint program, GLuint index, const GLchar *name);
static void my_glLinkProgram(void *context, GLuint program);
static void my_glTexSubImage2D(void *context, GLenum target, GLint level, GLint x, GLint y, GLsizei width, GLsizei height,
    GLenum format, GLenum type, const void *data);
static void my_glFramebufferTexture2D(void *context, GLenum target, GLenum attachment, GLenum textarget, GLuint texture,
    GLint level);

/* the scale for the framebuffer bound now: <1 when it draws into a (smaller) drawable, else 1 */
static void
bound_scale(struct eagl *e, double *sx, double *sy)
{
	GLint framebuffer = 0, type = 0, name = 0;

	*sx = *sy = 1;
	glGetIntegerv(GL_FRAMEBUFFER_BINDING, &framebuffer);
	if (framebuffer == 0) {
		return;
	}
	glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE, &type);
	if (type != GL_RENDERBUFFER && type != 0x1702 /* GL_TEXTURE */) {
		return;
	}
	glGetFramebufferAttachmentParameteriv(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME, &name);
	if (type == 0x1702) {
		(void)texture_scale(e, (GLuint)name, sx, sy);
		return;
	}
	(void)drawable_scale(e, (GLuint)name, sx, sy, NULL, NULL);
}

static void
apply_view(struct eagl *e)
{
	static _Atomic unsigned said;
	double sx, sy;

	bound_scale(e, &sx, &sy);
	if (e->have_viewport && atomic_fetch_add(&said, 1) < 8) {
		say("viewport %d %d %d x %d at scale %.3f x %.3f\n", e->viewport[0], e->viewport[1], e->viewport[2], e->viewport[3],
		    sx, sy);
	}
	if (e->have_viewport) {
		glViewport((GLint)(e->viewport[0] * sx), (GLint)(e->viewport[1] * sy), (GLsizei)(e->viewport[2] * sx + 0.5),
		    (GLsizei)(e->viewport[3] * sy + 0.5));
	}
	if (e->have_scissor) {
		glScissor((GLint)(e->scissor[0] * sx), (GLint)(e->scissor[1] * sy), (GLsizei)(e->scissor[2] * sx + 0.5),
		    (GLsizei)(e->scissor[3] * sy + 0.5));
	}
}

static void
my_glViewport(void *context, GLint x, GLint y, GLsizei width, GLsizei height)
{
	struct eagl *e = context;

	enter(e);
	e->viewport[0] = x, e->viewport[1] = y, e->viewport[2] = width, e->viewport[3] = height;
	e->have_viewport = true;
	apply_view(e);
}

static void
my_glScissor(void *context, GLint x, GLint y, GLsizei width, GLsizei height)
{
	struct eagl *e = context;

	enter(e);
	e->scissor[0] = x, e->scissor[1] = y, e->scissor[2] = width, e->scissor[3] = height;
	e->have_scissor = true;
	apply_view(e);
}

/*
 * (12-08) glReadPixels in the size the application is shown, as the viewport and scissor above: from a (smaller) drawable,
 * the rectangle is read at the storage's scale and each asked pixel takes its nearest. Before, a read at the shown size
 * fell outside the storage: GLKView's frame and snapshot, System Check's screen tests (centre read at (430, 932) of a
 * 430 x 932 drawable) all read (0,0,0,0). RGBA/BGRA bytes are expanded; any other format only has its origin scaled.
 */
static void
my_glReadPixels(void *context, GLint x, GLint y, GLsizei width, GLsizei height, GLenum format, GLenum type, void *data)
{
	struct eagl *e = context;
	double sx, sy;

	enter(e);
	bound_scale(e, &sx, &sy);
	if ((sx == 1 && sy == 1) || width <= 0 || height <= 0 || data == NULL) {
		glReadPixels(x, y, width, height, format, type, data);
		return;
	}
	if (type == GL_UNSIGNED_BYTE && (format == GL_RGBA || format == 0x80E1 /* GL_BGRA_EXT */)) {
		GLint x0 = (GLint)(x * sx), y0 = (GLint)(y * sy);
		GLint x1 = (GLint)((x + width) * sx + 0.999), y1 = (GLint)((y + height) * sy + 0.999);
		GLsizei sw = x1 - x0 > 0 ? x1 - x0 : 1, sh = y1 - y0 > 0 ? y1 - y0 : 1;
		uint32_t *small = malloc((size_t)sw * (size_t)sh * 4), *out = data;

		if (small == NULL) {
			return;
		}
		glReadPixels(x0, y0, sw, sh, format, type, small);
		for (GLsizei j = 0; j < height; j++) {
			GLint sj = (GLint)((y + j) * sy) - y0;

			sj = sj < 0 ? 0 : sj >= sh ? sh - 1 : sj;
			for (GLsizei i = 0; i < width; i++) {
				GLint si = (GLint)((x + i) * sx) - x0;

				si = si < 0 ? 0 : si >= sw ? sw - 1 : si;
				out[(size_t)j * (size_t)width + (size_t)i] = small[(size_t)sj * (size_t)sw + (size_t)si];
			}
		}
		free(small);
		return;
	}
	glReadPixels((GLint)(x * sx), (GLint)(y * sy), width, height, format, type, data);
}

static void
my_glBindFramebuffer(void *context, GLenum target, GLuint framebuffer)
{
	struct eagl *e = context;

	enter(e);
	/* (1.21, run t5: Minecraft's drawable never written, middle pixel 00000000) which framebuffers it binds */
	glBindFramebuffer(target, framebuffer);
	{
		/* (1.22, run t6: it binds 2 and 4 in turn, never 0) what each one has as its colour */
		static _Atomic unsigned said;
		static GLuint last = 0xffffffff;

		if (framebuffer != last && framebuffer != 0 && atomic_fetch_add(&said, 1) < 12) {
			GLint type = 0, name = 0;
			double sx = 1, sy = 1;

			glGetFramebufferAttachmentParameteriv(target, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE, &type);
			glGetFramebufferAttachmentParameteriv(target, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME, &name);
			say("bind framebuffer %#x -> %u: colour %s %d%s, complete %#x\n", target, framebuffer,
			    type == GL_RENDERBUFFER ? "renderbuffer" : type == 0x1702 ? "texture" : type == 0 ? "none" : "other", name,
			    type == GL_RENDERBUFFER && drawable_scale(e, (GLuint)name, &sx, &sy, NULL, NULL) ? " (a DRAWABLE)" : "",
			    glCheckFramebufferStatus(target));
		}
		last = framebuffer;
	}
	if (e->have_viewport || e->have_scissor) {
		apply_view(e);          /* (into or out of a drawable: the same numbers, scaled or not) */
	}
}

/*
 * (1.16, 2026-11-13) Minecraft 1.16 ran at 60 fps on the GPU with every frame the same (black): it draws into a
 * MULTISAMPLED renderbuffer of the full size it is shown (2436 x 1125) and blits it into the drawable, which is in truth a
 * third of that. OpenGL ES refuses a blit out of a multisampled image into a rectangle of another size, so nothing arrived.
 * Into a smaller drawable, the blit's destination is scaled like the viewport; a multisampled source is first resolved
 * at its own size into a renderbuffer of ours (same format), and that is blitted scaled, filtered. Depth and stencil are
 * not blitted into a drawable when scaled (a drawable shows colour only).
 */
static void
my_glBlitFramebuffer(void *context, GLint sx0, GLint sy0, GLint sx1, GLint sy1, GLint dx0, GLint dy0, GLint dx1, GLint dy1,
    GLbitfield mask, GLenum filter)
{
	static _Atomic unsigned said;
	struct eagl *e = context;
	GLint draw = 0, read = 0, type = 0, name = 0, samples = 0, format = 0, bound_rb = 0, error;
	double sx = 1, sy = 1;

	double rx = 1, ry = 1;          /* (12-09) the SOURCE's own scale: a companion renderbuffer is stored smaller too */
	GLint source = 0, read_type = 0;

	enter(e);
	glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &draw);
	if (draw != 0) {
		glGetFramebufferAttachmentParameteriv(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE, &type);
		if (type == GL_RENDERBUFFER) {
			glGetFramebufferAttachmentParameteriv(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME,
			    &name);
			(void)drawable_scale(e, (GLuint)name, &sx, &sy, NULL, NULL);
		}
	}
	glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &read);
	if (read != 0) {
		glGetFramebufferAttachmentParameteriv(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE,
		    &read_type);
		if (read_type == GL_RENDERBUFFER) {
			glGetFramebufferAttachmentParameteriv(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME,
			    &source);
			(void)drawable_scale(e, (GLuint)source, &rx, &ry, NULL, NULL);
		}
	}
	if ((sx == 1 && sy == 1 && rx == 1 && ry == 1) || !(mask & GL_COLOR_BUFFER_BIT)) {
		glBlitFramebuffer(sx0, sy0, sx1, sy1, dx0, dy0, dx1, dy1, mask, filter);
		return;
	}
	/*
	 * (12-09, System Check es3.screen.msaa "resolved: centre (0,0,0,0)", corner right) The source rectangle is the
	 * application's, at the size it is shown; a 4x multisampled renderbuffer of that size is a companion stored at the
	 * drawable's real size, so it was resolved over a rectangle twice its size (the rest zeros) and the scene came out in
	 * one quarter. Both rectangles are now scaled, each by its own attachment's scale.
	 */
	sx0 = (GLint)(sx0 * rx), sy0 = (GLint)(sy0 * ry), sx1 = (GLint)(sx1 * rx + 0.5), sy1 = (GLint)(sy1 * ry + 0.5);
	if (read_type == GL_RENDERBUFFER) {
		glGetIntegerv(GL_RENDERBUFFER_BINDING, &bound_rb);
		glBindRenderbuffer(GL_RENDERBUFFER, (GLuint)source);
		glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_SAMPLES, &samples);
		glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_INTERNAL_FORMAT, &format);
		glBindRenderbuffer(GL_RENDERBUFFER, (GLuint)bound_rb);
	}
	keep_errors();
	if (samples > 0) {
		GLsizei w = sx1 > sx0 ? sx1 : sx0, h = sy1 > sy0 ? sy1 : sy0;

		if (e->resolve_fbo == 0) {
			glGenFramebuffers(1, &e->resolve_fbo);
			glGenRenderbuffers(1, &e->resolve_rb);
		}
		if (e->resolve_w != w || e->resolve_h != h || e->resolve_format != format) {
			glGetIntegerv(GL_RENDERBUFFER_BINDING, &bound_rb);
			glBindRenderbuffer(GL_RENDERBUFFER, e->resolve_rb);
			glRenderbufferStorage(GL_RENDERBUFFER, (GLenum)format, w, h);
			glBindRenderbuffer(GL_RENDERBUFFER, (GLuint)bound_rb);
			glBindFramebuffer(GL_DRAW_FRAMEBUFFER, e->resolve_fbo);
			glFramebufferRenderbuffer(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, e->resolve_rb);
			e->resolve_w = w, e->resolve_h = h, e->resolve_format = format;
		}
		glBindFramebuffer(GL_DRAW_FRAMEBUFFER, e->resolve_fbo);
		glBlitFramebuffer(sx0, sy0, sx1, sy1, sx0, sy0, sx1, sy1, GL_COLOR_BUFFER_BIT, GL_NEAREST);
		glBindFramebuffer(GL_READ_FRAMEBUFFER, e->resolve_fbo);
		glBindFramebuffer(GL_DRAW_FRAMEBUFFER, (GLuint)draw);
	}
	glBlitFramebuffer(sx0, sy0, sx1, sy1, (GLint)(dx0 * sx), (GLint)(dy0 * sy), (GLint)(dx1 * sx + 0.5), (GLint)(dy1 * sy + 0.5),
	    GL_COLOR_BUFFER_BIT, GL_LINEAR);
	error = (GLint)keep_error();    /* (the application's blit: its error is the application's) */
	if (samples > 0) {
		glBindFramebuffer(GL_READ_FRAMEBUFFER, (GLuint)read);
	}
	if (atomic_fetch_add(&said, 1) < 4 || error != 0) {
		static _Atomic unsigned errors;

		if (error == 0 || atomic_fetch_add(&errors, 1) < 8) {
			say("blit into drawable %d: %d,%d-%d,%d -> scale %.3f x %.3f, source %d samples format %#x%s; error %#x\n", name,
			    sx0, sy0, sx1, sy1, sx, sy, samples, format, samples > 0 ? " (resolved first)" : "", error);
		}
	}
}

/*
 * (12-09, System Check es2.screen.msaa: stale colours) GL_APPLE_framebuffer_multisample's resolve -- how ES2 games on an
 * iPhone antialias -- had no function behind it (Mesa has no APPLE resolve): nothing was resolved. It is the whole read
 * framebuffer blitted into the draw framebuffer, so it goes through my_glBlitFramebuffer at the size the application
 * knows (a companion's full size), which resolves and scales as for ES3.
 */
static void
my_glResolveMultisampleFramebufferAPPLE(void *context)
{
	static _Atomic unsigned said;
	struct eagl *e = context;
	GLint type = 0, source = 0, bound = 0, w = 0, h = 0, full_w = 0, full_h = 0;
	double rx = 1, ry = 1;

	enter(e);
	glGetFramebufferAttachmentParameteriv(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE, &type);
	if (type != GL_RENDERBUFFER) {
		return;
	}
	glGetFramebufferAttachmentParameteriv(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME, &source);
	if (drawable_scale(e, (GLuint)source, &rx, &ry, &full_w, &full_h)) {
		w = full_w, h = full_h;
	} else {
		glGetIntegerv(GL_RENDERBUFFER_BINDING, &bound);
		glBindRenderbuffer(GL_RENDERBUFFER, (GLuint)source);
		glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_WIDTH, &w);
		glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_HEIGHT, &h);
		glBindRenderbuffer(GL_RENDERBUFFER, (GLuint)bound);
	}
	if (atomic_fetch_add(&said, 1) < 4) {
		say("glResolveMultisampleFramebufferAPPLE: renderbuffer %d, %d x %d, as a blit\n", source, w, h);
	}
	if (w > 0 && h > 0) {
		my_glBlitFramebuffer(context, 0, 0, w, h, 0, 0, w, h, GL_COLOR_BUFFER_BIT, GL_NEAREST);
	}
}

/* (1.23, run t7: Minecraft binds framebuffers 2 and 4 in turn, 2 with no colour) which names it is given and gives back, and
 * which framebuffer is bound when it clears */
static _Atomic unsigned names_said;

/*
 * (1.24, run t8: THE MINECRAFT BLACK SCREEN) Minecraft made framebuffer 2, deleted it, was given 4 for the next -- Mesa never
 * gives a deleted name again (and our read-back framebuffer had taken 3) -- and went on binding the 2 it had kept, now an
 * empty framebuffer: every clear and draw of the game went there (logs/t8.log). Apple's OpenGL ES gives the lowest free
 * name again, so on an iPhone the kept name IS the new framebuffer. Here too: a framebuffer the application deletes is
 * emptied (its attachments taken off) and kept, and the next ones it asks for are those names again, lowest first.
 */
static void
my_glGenFramebuffers(void *context, GLsizei n, GLuint *names)
{
	struct eagl *e = context;

	enter(e);
	for (GLsizei i = 0; i < n; i++) {
		int lowest = -1;

		for (int k = 0; k < e->freed_count; k++) {
			if (lowest < 0 || e->freed_fb[k] < e->freed_fb[lowest]) {
				lowest = k;
			}
		}
		if (lowest >= 0) {
			names[i] = e->freed_fb[lowest];
			e->freed_fb[lowest] = e->freed_fb[--e->freed_count];
		} else {
			glGenFramebuffers(1, &names[i]);
		}
	}
	if (n > 0 && atomic_fetch_add(&names_said, 1) < 30) {
		say("gen framebuffer(s): %u%s\n", names[0], n > 1 ? " ..." : "");
	}
}

static void
my_glDeleteFramebuffers(void *context, GLsizei n, const GLuint *names)
{
	struct eagl *e = context;
	GLint bound = 0;

	enter(e);
	if (n > 0 && atomic_fetch_add(&names_said, 1) < 30) {
		say("delete framebuffer(s): %u%s (kept, to be given again)\n", names[0], n > 1 ? " ..." : "");
	}
	glGetIntegerv(GL_FRAMEBUFFER_BINDING, &bound);
	for (GLsizei i = 0; i < n; i++) {
		GLuint name = names[i];

		if (name == 0 || !glIsFramebuffer(name) || e->freed_count >= 32) {
			glDeleteFramebuffers(1, &name);
			continue;
		}
		glBindFramebuffer(GL_FRAMEBUFFER, name);
		glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, 0);
		glFramebufferRenderbuffer(GL_FRAMEBUFFER, 0x8d00 /* DEPTH */, GL_RENDERBUFFER, 0);
		glFramebufferRenderbuffer(GL_FRAMEBUFFER, 0x8d20 /* STENCIL */, GL_RENDERBUFFER, 0);
		e->freed_fb[e->freed_count++] = name;
		if ((GLuint)bound == name) {
			bound = 0;              /* deleting the bound framebuffer binds 0, as GL does */
		}
	}
	glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)bound);
}

static void
my_glClear(void *context, GLbitfield mask)
{
	static _Atomic unsigned said;
	GLint bound = 0;

	enter(context);
	if (atomic_fetch_add(&said, 1) < 24) {
		glGetIntegerv(GL_FRAMEBUFFER_BINDING, &bound);
		say("clear %#x with framebuffer %d bound (complete %#x)\n", mask, bound, glCheckFramebufferStatus(GL_FRAMEBUFFER));
	}
	glClear(mask);
}

static void
my_glGetRenderbufferParameteriv(void *context, GLenum target, GLenum name, GLint *value)
{
	struct eagl *e = context;
	GLint renderbuffer = 0, full_w, full_h;
	double sx, sy;

	enter(e);
	glGetRenderbufferParameteriv(target, name, value);
	if (name == GL_RENDERBUFFER_WIDTH || name == GL_RENDERBUFFER_HEIGHT) {
		glGetIntegerv(GL_RENDERBUFFER_BINDING, &renderbuffer);
		if (drawable_scale(e, (GLuint)renderbuffer, &sx, &sy, &full_w, &full_h)) {
			*value = name == GL_RENDERBUFFER_WIDTH ? full_w : full_h;
		}
	}
}

/*
 * (12-08) iOS's library has ONE entry (0x1280) for deleting a program and deleting a shader; mkeagl.py names it
 * glDeleteProgram, so without this a glDeleteShader went to Mesa's glDeleteProgram -> GL_INVALID_OPERATION ("the name is a
 * shader") left pending for the application's next glGetError: System Check's 54-57 GL failures. 16.5's eagl.c had this.
 */
extern GLboolean glIsProgram(GLuint);
extern void glDeleteProgram(GLuint);
extern void glDeleteShader(GLuint);

static void
my_glDeleteProgram(void *context, GLuint name)
{
	enter(context);
	if (glIsProgram(name)) {
		glDeleteProgram(name);
	} else {
		glDeleteShader(name);
	}
}

static void my_glFlush(void *context);          /* (12-09: below, with the IOSurface textures) */
static void my_glFinish(void *context);

#define EAGL_GEN_TABLE
#include "eagl_gen.h"
#undef EAGL_GEN_TABLE

_Static_assert(EAGL_TABLE_SIZE <= SLOTS * 8, "the table has grown");

/* ---- the log ---------------------------------------------------------------------------------------------------- */

static void
say(const char *format, ...)
{
	static int fd = -1;
	char line[1024];
	va_list ap;
	int n = snprintf(line, sizeof(line), "EnableOpenGL[%s %d]: ", getprogname(), getpid());

	va_start(ap, format);
	if (vsnprintf(line + n, sizeof(line) - (size_t)n, format, ap) >= (int)(sizeof(line) - (size_t)n)) {
		line[sizeof(line) - 2] = '\n';
	}
	va_end(ap);
	if (fd < 0) {
		struct stat err, null;

		fd = 2;
		if (fstat(2, &err) == 0 && stat("/dev/null", &null) == 0 && S_ISCHR(err.st_mode) && err.st_rdev == null.st_rdev) {
			int console = open("/dev/console", O_WRONLY | O_NOCTTY);

			if (console >= 0) {
				fd = console;
			}
		}
	}
	(void)!write(fd, line, strlen(line));
}

static void
eagl_trace(const char *format, ...)
{
	char line[512];
	va_list ap;

	va_start(ap, format);
	vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	say("gl: %s", line);
}

static long
eagl_missing(void *context, unsigned offset)
{
	static uint8_t said[SLOTS];

	enter(context);
	if (offset / 8 < SLOTS && !said[offset / 8]) {
		said[offset / 8] = 1;
		say("called, not in the library: entry %#x, %s\n", offset, eagl_slot_name(offset));
	}
	return 0;
}

/* ---- contexts --------------------------------------------------------------------------------------------------- */

#define CONTEXTS        16
static struct eagl *contexts[CONTEXTS];
static pthread_mutex_t contexts_lock = PTHREAD_MUTEX_INITIALIZER;

static struct eagl *
context_of(id object)
{
	struct eagl *e = NULL;

	pthread_mutex_lock(&contexts_lock);
	for (unsigned i = 0; i < CONTEXTS; i++) {
		if (contexts[i] != NULL && contexts[i]->object == object) {
			e = contexts[i];
		}
	}
	pthread_mutex_unlock(&contexts_lock);
	return e;
}

static id
make_context(id self, unsigned long api, id sharegroup)
{
	struct eagl *e;
	unsigned place;

	if (api < 2 || api > 3) {
		say("an OpenGL ES %lu context asked for: only 2 and 3 are here\n", api);
		return nil;
	}
	if ((e = calloc(1, sizeof(*e))) == NULL) {
		return nil;
	}
	/*
	 * (12-08) a sharegroup: Mesa's context made with a live one of the group as OSMesa's `share` (its textures, buffers,
	 * shaders and programs are this one's too). Before, each context was on its own and a program made in one was a
	 * shader's name (or nothing) in the other: System Check's "GL_INVALID_OPERATION in glDeleteProgram". The lock is held
	 * while Mesa makes it, so the group's context cannot go meanwhile (-dealloc takes it too).
	 */
	{
		struct hakios_gl *share = NULL;

		pthread_mutex_lock(&contexts_lock);
		for (unsigned i = 0; sharegroup != nil && share == NULL && i < CONTEXTS; i++) {
			if (contexts[i] != NULL && contexts[i]->group == sharegroup) {
				share = contexts[i]->gl;
			}
		}
		e->gl = hakios_gl_create_shared((int)api, share);
		pthread_mutex_unlock(&contexts_lock);
		if (sharegroup != nil) {
			say("a context of a sharegroup: %s\n", share != NULL ? "shares its objects" : "none of the group is left: made on its own");
		}
	}
	if (e->gl == NULL) {
		say("%s gives no OpenGL ES %lu context\n", hakios_gl_library(), api);
		free(e);
		return nil;
	}
	if (sharegroup != nil) {
		e->group = sharegroup;
	} else {
		/* a group of its own: an EAGLSharegroup as the application expects one, not inited (Apple's -init would set up
		 * its own GL objects), and kept for the run (its -dealloc would let go of what it never had) */
		Class class = objc_getClass("EAGLSharegroup");

		e->group = class != NULL ? class_createInstance(class, 0) : nil;
		/*
		 * (12-08) with a private block of its own: -[EAGLSharegroup APIs] is "ldr x8, [self, #8]; ldr x0, [x8]" (the API the
		 * group was made for) and -getGLIShared reads [x8, #24]. Left nil, GLKTextureLoader's asynchronous loader -- which
		 * makes its own context with initWithAPI:[group APIs] sharegroup:group -- died at OpenGLES+0x1704 (System Check
		 * glkit.texture_loader.async). The block is zeroed but for the API, and kept for the run like the group.
		 */
		if (e->group != nil) {
			unsigned count = 0;
			Ivar *ivars = class_copyIvarList(class, &count);

			for (unsigned i = 0; i < count; i++) {
				if (ivar_getOffset(ivars[i]) == 8) {
					uint64_t *block = calloc(8, sizeof(uint64_t));

					if (block != NULL) {
						block[0] = (uint64_t)api;
						/* (written as memory: object_setIvar would retain it, were the ivar a strong one) */
						*(uint64_t **)(void *)((char *)(void *)e->group + 8) = block;
					}
					break;
				}
			}
			free(ivars);
		}
	}
	if (e->group != nil) {
		CFRetain((CFTypeRef)e->group);
	}
	pthread_mutex_lock(&contexts_lock);
	for (place = 0; place < CONTEXTS && contexts[place] != NULL; place++) {
	}
	if (place < CONTEXTS) {
		contexts[place] = e;
	}
	pthread_mutex_unlock(&contexts_lock);
	if (place == CONTEXTS) {
		say("more than %d contexts: refused\n", CONTEXTS);
		hakios_gl_destroy(e->gl);
		free(e);
		return nil;
	}
	e->object = self;
	e->api = api;
	e->table[0] = e;
	eagl_fill_table(e->table);
	/* the object's _private -> our head, so that iOS's OpenGLES finds this table (see struct eagl) */
	e->head[0] = self;
	e->head[3] = (void *)(uintptr_t)1;
	{
		Ivar private = class_getInstanceVariable(objc_getClass("EAGLContext"), "_private");

		_Static_assert(offsetof(struct eagl, table) == offsetof(struct eagl, head) + 32, "the table must follow the head");
		if (private == NULL) {
			say("EAGLContext has no _private: OpenGLES will not find this context\n");
		} else {
			*(void **)((uint8_t *)self + ivar_getOffset(private)) = e->head;
		}
	}
	thread_current = NULL;
	enter(e);
	say("an OpenGL ES %lu context: %s; %s\n", api, (const char *)glGetString(GL_VERSION), (const char *)glGetString(GL_RENDERER));
	return self;
}

static id
my_initWithAPI(id self, SEL selector, unsigned long api)
{
	(void)selector;
	return make_context(self, api, nil);
}

static id
my_initWithAPI_sharegroup(id self, SEL selector, unsigned long api, id sharegroup)
{
	(void)selector;
	return make_context(self, api, sharegroup);
}

static id
my_initWithAPI_properties(id self, SEL selector, unsigned long api, id properties)
{
	(void)selector;
	(void)properties;
	return make_context(self, api, nil);
}

static unsigned long
my_API(id self, SEL selector)
{
	struct eagl *e = context_of(self);

	(void)selector;
	return e ? e->api : 0;
}

static id
my_sharegroup(id self, SEL selector)
{
	struct eagl *e = context_of(self);

	(void)selector;
	return e != NULL ? e->group : nil;
}

static unsigned long
my_setParameter(id self, SEL selector, unsigned parameter, const int32_t *values)
{
	(void)self;
	(void)selector;
	(void)parameter;
	(void)values;
	return 0;
}

static void *
my_getMacroContextPrivate(id self, SEL selector)
{
	struct eagl *e = context_of(self);

	(void)selector;
	return e ? e->table : NULL;
}

/* ---- the drawable: a CAEAGLLayer's renderbuffer ---------------------------------------------------------------- */

struct drawable {
	struct eagl *e;
	GLuint renderbuffer;
	id layer;                       /* (retained) */
	GLsizei width, height;          /* its storage */
	GLsizei full_width, full_height;        /* the layer's pixels: what the application is shown */
	bool opaque;
	GLuint read_framebuffer;        /* ours: the renderbuffer attached, to read it back */
	IOSurfaceRef surfaces[3];       /* (gl_surface, default) the frames handed to CoreAnimation, in turn */
	unsigned next_surface;
	_Atomic int pending;            /* a picture handed to the main thread and not yet shown there */
	uint8_t *readback;              /* (12-09) the frame read back, kept (was a new zero-filled CFData every frame) */
	size_t readback_size;
};

#define DRAWABLES       16
static struct drawable drawables[DRAWABLES];

/* (12-09) textures made of IOSurfaces (-texImageIOSurface:..., see my_texImageIOSurface_invert) */
#define SURFACE_TEXTURES 32
static struct surface_texture {
	struct eagl *e;
	GLuint texture;
	IOSurfaceRef surface;           /* (retained) */
	GLenum format, type;            /* as the application gave them */
	GLsizei width, height;
	uint32_t plane;
	bool invert, drawn_into;
} surface_textures[SURFACE_TEXTURES];
static pthread_mutex_t surface_lock = PTHREAD_MUTEX_INITIALIZER;
static _Atomic unsigned surface_textures_made;  /* any at all: the texture hooks look only then */
static _Atomic unsigned surface_targets;        /* how many are colour attachments: glFlush looks only when there are */
static struct surface_texture *surface_texture_of(struct eagl *e, GLuint texture);
static void surface_forget(struct surface_texture *t);
static int gl_scale = 10;               /* boot-arg gl_scale: tenths of the layer's own points (10 = 1x) */

static struct drawable *
drawable_of(struct eagl *e, GLuint renderbuffer, bool make)
{
	struct drawable *free_one = NULL;

	for (unsigned i = 0; i < DRAWABLES; i++) {
		if (drawables[i].e == e && drawables[i].renderbuffer == renderbuffer) {
			return &drawables[i];
		}
		if (free_one == NULL && drawables[i].e == NULL) {
			free_one = &drawables[i];
		}
	}
	if (make && free_one != NULL) {
		memset(free_one, 0, sizeof(*free_one));
		free_one->e = e;
		free_one->renderbuffer = renderbuffer;
	}
	return make ? free_one : NULL;
}

/* a drawable's storage against the size the application is shown; false: not a drawable of this context */
static bool
drawable_scale(struct eagl *e, GLuint renderbuffer, double *sx, double *sy, GLint *full_w, GLint *full_h)
{
	struct drawable *d = renderbuffer != 0 ? drawable_of(e, renderbuffer, false) : NULL;

	if (d == NULL || d->full_width <= 0 || d->full_height <= 0) {
		return false;
	}
	*sx = (double)d->width / d->full_width;
	*sy = (double)d->height / d->full_height;
	if (full_w != NULL) {
		*full_w = d->full_width;
	}
	if (full_h != NULL) {
		*full_h = d->full_height;
	}
	return true;
}

/*
 * (1.17, 2026-11-13, run mc2: Minecraft 1.16 still black, gl_trace) Minecraft gives its DEPTH-STENCIL renderbuffer the size it
 * is shown (2436 x 1125) beside our drawable of 812 x 375, checks the framebuffer, deletes it and makes it again: attachments
 * of different sizes -- the framebuffer refused, every draw into it dropped. A renderbuffer the application asks for at a
 * drawable's full size is made at the drawable's real size instead and remembered beside it (an entry with no layer): it
 * reads back as the full size, and drawing into it is scaled like drawing into the drawable.
 */
static bool
companion_size(struct eagl *e, GLsizei *width, GLsizei *height)
{
	GLint bound = 0;
	struct drawable *c;

	for (unsigned i = 0; i < DRAWABLES; i++) {
		struct drawable *d = &drawables[i];

		if (d->e == e && d->layer != nil && d->full_width == *width && d->full_height == *height &&
		    (d->width != *width || d->height != *height)) {
			glGetIntegerv(GL_RENDERBUFFER_BINDING, &bound);
			if (bound == 0 || (GLuint)bound == d->renderbuffer || (c = drawable_of(e, (GLuint)bound, true)) == NULL) {
				return false;
			}
			if (c->layer == nil) {
				c->full_width = *width, c->full_height = *height;
				c->width = d->width, c->height = d->height;
			}
			*width = d->width, *height = d->height;
			return true;
		}
	}
	return false;
}

static void
my_glRenderbufferStorage(void *context, GLenum target, GLenum format, GLsizei width, GLsizei height)
{
	static _Atomic unsigned said;
	struct eagl *e = context;
	GLsizei w = width, h = height;

	enter(e);
	if (companion_size(e, &w, &h) && atomic_fetch_add(&said, 1) < 6) {
		say("renderbuffer storage %#x %d x %d made %d x %d (beside the drawable)\n", format, width, height, w, h);
	}
	glRenderbufferStorage(target, format, w, h);
}

static void
my_glRenderbufferStorageMultisample(void *context, GLenum target, GLsizei samples, GLenum format, GLsizei width,
    GLsizei height)
{
	static _Atomic unsigned said;
	struct eagl *e = context;
	GLsizei w = width, h = height;

	enter(e);
	if (companion_size(e, &w, &h) && atomic_fetch_add(&said, 1) < 6) {
		say("multisampled renderbuffer storage %#x x%d %d x %d made %d x %d (beside the drawable)\n", format, samples, width,
		    height, w, h);
	}
	glRenderbufferStorageMultisample(target, samples, format, w, h);
}

/*
 * (3.5, 2026-12-07, Jetpack Joyride: past loading, "everything looks messed up") Jetpack draws its scene into a TEXTURE of the
 * size it is shown (1912 x 880) with a depth renderbuffer of that size -- which companion_size() makes at the drawable's real
 * size (956 x 440): attachments of two sizes, every draw clipped to the small one's corner of the texture. Companion textures:
 * an empty texture (no data: a render target) asked for at a drawable's full size is made at its real size, like the
 * renderbuffers beside it, and drawing into it is scaled like drawing into the drawable (bound_scale). Sampling it is
 * unaffected (coordinates are 0..1).
 */
#define COMPANION_TEXTURES 32
static struct companion_texture {
	struct eagl *e;
	GLuint texture;
	GLsizei width, height, full_width, full_height;
} companion_textures[COMPANION_TEXTURES];
static pthread_mutex_t companion_lock = PTHREAD_MUTEX_INITIALIZER;

static struct companion_texture *
companion_texture_of(struct eagl *e, GLuint texture)
{
	for (unsigned i = 0; i < COMPANION_TEXTURES; i++) {
		if (companion_textures[i].e == e && companion_textures[i].texture == texture && texture != 0) {
			return &companion_textures[i];
		}
	}
	return NULL;
}

static bool
texture_scale(struct eagl *e, GLuint texture, double *sx, double *sy)
{
	bool found = false;

	pthread_mutex_lock(&companion_lock);
	struct companion_texture *c = companion_texture_of(e, texture);

	if (c != NULL) {
		*sx = (double)c->width / c->full_width;
		*sy = (double)c->height / c->full_height;
		found = true;
	}
	pthread_mutex_unlock(&companion_lock);
	return found;
}

static void
my_glTexImage2D(void *context, GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLint border,
    GLenum format, GLenum type, const void *data)
{
	static _Atomic unsigned said;
	struct eagl *e = context;
	GLint bound = 0;
	GLsizei w = width, h = height;
	bool made_small = false;

	enter(e);
	glGetIntegerv(0x8069 /* GL_TEXTURE_BINDING_2D */, &bound);
	pthread_mutex_lock(&companion_lock);
	struct companion_texture *c = companion_texture_of(e, (GLuint)bound);

	if (c != NULL && level == 0) {
		c->e = NULL;            /* given new storage: forget it, and look again below */
		c = NULL;
	}
	if (target == 0x0de1 /* GL_TEXTURE_2D */ && level == 0 && data == NULL && bound != 0) {
		for (unsigned i = 0; i < DRAWABLES; i++) {
			struct drawable *d = &drawables[i];

			if (d->e == e && d->layer != nil && d->full_width == width && d->full_height == height &&
			    (d->width != width || d->height != height)) {
				for (unsigned k = 0; k < COMPANION_TEXTURES; k++) {
					if (companion_textures[k].e == NULL) {
						companion_textures[k] = (struct companion_texture){ e, (GLuint)bound, d->width, d->height, width,
							height };
						w = d->width, h = d->height;
						made_small = true;
						break;
					}
				}
				break;
			}
		}
	}
	pthread_mutex_unlock(&companion_lock);
	/*
	 * (3.5) Apple's OpenGL ES takes BGRA pixels into an RGBA texture (APPLE_texture_format_BGRA8888: internal format GL_RGBA,
	 * format GL_BGRA_EXT); Mesa's EXT_texture_format_BGRA8888 wants GL_BGRA_EXT as the internal format too and refuses the
	 * pair (GL_INVALID_OPERATION): the texture stays undefined. Such a texture is made as BGRA (same pixels, same sampling).
	 */
	GLint asked = internalformat;

	if (format == 0x80e1 /* GL_BGRA_EXT */ && (internalformat == (GLint)GL_RGBA || internalformat == GL_RGBA8)) {
		internalformat = 0x80e1;
	}
	if ((made_small || (data == NULL && width >= 128) || data != NULL) && atomic_fetch_add(&said, 1) < 40) {
		say("texture %d: %#x level %d, %d x %d%s, format %#x%s/%#x/%#x, %s\n", bound, target, level, width, height,
		    made_small ? " -> made at the drawable's real size" : "", asked, asked != internalformat ? " (made BGRA)" : "",
		    format, type, data ? "with data" : "empty");
	}
	glTexImage2D(target, level, internalformat, w, h, border, format, type, data);
	{
		static _Atomic unsigned errors_said;
		GLenum error = keep_error();    /* (12-09: kept for the application -- tex.max_size wants its GL_INVALID_VALUE) */

		if (error != 0 && atomic_fetch_add(&errors_said, 1) < 20) {
			say("texture %d: glTexImage2D %d x %d format %#x/%#x/%#x -> error %#x\n", bound, w, h, internalformat, format, type,
			    error);
		}
	}
	if (made_small && (e->have_viewport || e->have_scissor)) {
		apply_view(e);
	}
}

/*
 * (3.5) the same pair in an update: BGRA pixels into a texture Mesa holds as RGBA (made before, or by glTexStorage) are refused.
 * Turned into RGBA here first (tightly packed rows, the unpack row length honoured).
 */
static void
my_glTexSubImage2D(void *context, GLenum target, GLint level, GLint x, GLint y, GLsizei width, GLsizei height, GLenum format,
    GLenum type, const void *data)
{
	static _Atomic unsigned said, errors_said;
	GLenum error;

	enter(context);
	if (atomic_fetch_add(&said, 1) < 20) {
		say("texture update: level %d at %d,%d %d x %d, format %#x/%#x\n", level, x, y, width, height, format, type);
	}
	keep_errors();
	glTexSubImage2D(target, level, x, y, width, height, format, type, data);
	error = glGetError();           /* (the BGRA refusal below is ours to mend; any other error is kept for the app) */
	if (error == 0x0502 /* GL_INVALID_OPERATION */ && format == 0x80e1 && type == GL_UNSIGNED_BYTE && data != NULL &&
	    width > 0 && height > 0) {
		GLint row_length = 0, align = 4;
		uint8_t *rgba;

		glGetIntegerv(0x0cf2 /* GL_UNPACK_ROW_LENGTH */, &row_length);
		glGetIntegerv(0x0cf5 /* GL_UNPACK_ALIGNMENT */, &align);
		size_t stride = (size_t)(row_length > 0 ? row_length : width) * 4;

		if ((rgba = malloc((size_t)width * (size_t)height * 4)) != NULL) {
			const uint8_t *src = data;

			for (GLsizei r = 0; r < height; r++) {
				const uint8_t *s = src + (size_t)r * stride;
				uint8_t *d = rgba + (size_t)r * (size_t)width * 4;

				for (GLsizei c = 0; c < width; c++) {
					d[4 * c] = s[4 * c + 2], d[4 * c + 1] = s[4 * c + 1], d[4 * c + 2] = s[4 * c], d[4 * c + 3] = s[4 * c + 3];
				}
			}
			glPixelStorei(0x0cf2, 0);
			glPixelStorei(0x0cf5, 1);
			glTexSubImage2D(target, level, x, y, width, height, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
			error = keep_error();
			glPixelStorei(0x0cf2, row_length);
			glPixelStorei(0x0cf5, align);
			free(rgba);
			if (atomic_fetch_add(&errors_said, 1) < 20) {
				say("texture update %d x %d: BGRA into RGBA turned into RGBA -> %s\n", width, height,
				    error == 0 ? "taken" : "still refused");
			}
			return;
		}
	}
	if (error != 0 && pending_error == 0) {
		pending_error = error;
	}
	if (error != 0 && atomic_fetch_add(&errors_said, 1) < 20) {
		say("texture update %d x %d format %#x/%#x -> error %#x\n", width, height, format, type, error);
	}
}

/*
 * (3.5, 2026-12-07, Jetpack Joyride: whole sprite sheets and giant letters on screen, rectangles thrown about, no background;
 * no GL error at all; its vertices are plain floats fed as attributes 0, 1, 2) Attribute numbers. A program linked without
 * glBindAttribLocation gets its attributes numbered by the driver: Apple's numbers them in the order the vertex shader
 * declares them, and games count on it; Mesa numbers them its own way, so position, texture coordinate and colour change
 * places. For such a program the vertex shader's attributes are bound here in declaration order before the link.
 */
#define BOUND_PROGRAMS 256
static GLuint bound_programs[BOUND_PROGRAMS];   /* programs the application bound attribute numbers for itself */
static unsigned bound_count;
static pthread_mutex_t attrib_lock = PTHREAD_MUTEX_INITIALIZER;

static void
my_glBindAttribLocation(void *context, GLuint program, GLuint index, const GLchar *name)
{
	static _Atomic unsigned said;

	enter(context);
	pthread_mutex_lock(&attrib_lock);
	bool known = false;

	for (unsigned i = 0; i < bound_count; i++) {
		known |= bound_programs[i] == program;
	}
	if (!known) {
		bound_programs[bound_count % BOUND_PROGRAMS] = program;
		bound_count++;
	}
	pthread_mutex_unlock(&attrib_lock);
	if (atomic_fetch_add(&said, 1) < 12) {
		say("program %u: the application binds attribute %u = %s\n", program, index, name ? name : "(null)");
	}
	glBindAttribLocation(program, index, name);
}

/* the names a vertex shader declares as attributes (ES 2 "attribute", ES 3 global "in"), in order; 0: none or explicit layout */
static int
declared_attributes(const char *src, char names[][64], int max)
{
	int n = 0, depth = 0, parens = 0, es3 = strstr(src, "#version 300") != NULL || strstr(src, "#version 310") != NULL;
	const char *p = src;

	while (*p != '\0' && n < max) {
		if (p[0] == '/' && p[1] == '/') {
			while (*p != '\0' && *p != '\n') p++;
			continue;
		}
		if (p[0] == '/' && p[1] == '*') {
			p += 2;
			while (*p != '\0' && !(p[0] == '*' && p[1] == '/')) p++;
			if (*p != '\0') p += 2;
			continue;
		}
		if (*p == '#') {
			while (*p != '\0' && *p != '\n') p++;
			continue;
		}
		if (*p == '{') depth++;
		if (*p == '}') depth--;
		if (*p == '(') parens++;
		if (*p == ')') parens--;
		if (depth == 0 && parens == 0 && (p == src || !(p[-1] == '_' || (p[-1] >= 'a' && p[-1] <= 'z') || (p[-1] >= 'A' && p[-1] <= 'Z') ||
		    (p[-1] >= '0' && p[-1] <= '9')))) {
			size_t kw = strncmp(p, "attribute", 9) == 0 ? 9 : (es3 && strncmp(p, "in", 2) == 0) ? 2 : 0;

			if (kw != 0 && (p[kw] == ' ' || p[kw] == '\t' || p[kw] == '\n' || p[kw] == '\r')) {
				/* the declaration up to ';': the names are the identifiers just before ',', ';' or '[' */
				const char *end = strchr(p, ';');

				if (end == NULL) break;
				const char *q = p + kw;
				char last[64] = "";

				while (q <= end) {
					if (*q == '_' || (*q >= 'a' && *q <= 'z') || (*q >= 'A' && *q <= 'Z') || (*q >= '0' && *q <= '9')) {
						size_t k = 0;

						while (q < end && (*q == '_' || (*q >= 'a' && *q <= 'z') || (*q >= 'A' && *q <= 'Z') ||
						    (*q >= '0' && *q <= '9'))) {
							if (k < sizeof(last) - 1) last[k++] = *q;
							q++;
						}
						last[k] = '\0';
						continue;
					}
					if ((*q == ',' || *q == ';' || *q == '[') && last[0] != '\0' && n < max) {
						strcpy(names[n++], last);
						last[0] = '\0';
					}
					if (*q == '[') {        /* an array size is not a name */
						while (q < end && *q != ']') q++;
						last[0] = '\0';
					}
					q++;
				}
				p = end + 1;
				continue;
			}
			if (strncmp(p, "layout", 6) == 0 && strstr(p, "location") != NULL) {
				return 0;       /* explicit numbers: nothing to do */
			}
		}
		p++;
	}
	return n;
}

static void
my_glLinkProgram(void *context, GLuint program)
{
	static _Atomic unsigned said;
	bool app_bound = false;

	enter(context);
	pthread_mutex_lock(&attrib_lock);
	for (unsigned i = 0; i < bound_count && i < BOUND_PROGRAMS; i++) {
		app_bound |= bound_programs[i] == program;
	}
	pthread_mutex_unlock(&attrib_lock);
	if (!app_bound && getenv("HAKIOS_GL_MESA_ATTRIBS") == NULL) {
		GLuint shaders[8];
		GLsizei count = 0;

		glGetAttachedShaders(program, 8, &count, shaders);
		for (GLsizei s = 0; s < count; s++) {
			GLint type = 0, length = 0;

			glGetShaderiv(shaders[s], 0x8b4f /* GL_SHADER_TYPE */, &type);
			if (type != 0x8b31 /* GL_VERTEX_SHADER */) continue;
			glGetShaderiv(shaders[s], 0x8b88 /* GL_SHADER_SOURCE_LENGTH */, &length);
			if (length <= 0) continue;
			char *src = malloc((size_t)length + 1);
			char names[16][64];
			int n;

			if (src == NULL) continue;
			glGetShaderSource(shaders[s], length, NULL, src);
			src[length] = '\0';
			n = declared_attributes(src, names, 16);
			for (int k = 0; k < n; k++) {
				glBindAttribLocation(program, (GLuint)k, names[k]);
			}
			if (n > 0 && atomic_fetch_add(&said, 1) < 30) {
				char list[400] = "";

				for (int k = 0; k < n; k++) {
					size_t used = strlen(list);

					snprintf(list + used, sizeof(list) - used, "%s%d=%s", k ? " " : "", k, names[k]);
				}
				say("program %u: attributes numbered as declared (as Apple's driver does): %s\n", program, list);
			}
			free(src);
		}
	}
	glLinkProgram(program);
}

static void
my_glDeleteTextures(void *context, GLsizei n, const GLuint *textures)
{
	struct eagl *e = context;

	enter(e);
	pthread_mutex_lock(&companion_lock);
	for (GLsizei i = 0; i < n; i++) {
		struct companion_texture *c = companion_texture_of(e, textures[i]);

		if (c != NULL) {
			c->e = NULL;
		}
	}
	pthread_mutex_unlock(&companion_lock);
	if (atomic_load(&surface_textures_made)) {
		pthread_mutex_lock(&surface_lock);
		for (GLsizei i = 0; i < n; i++) {
			struct surface_texture *t = surface_texture_of(e, textures[i]);

			if (t != NULL) {
				surface_forget(t);
			}
		}
		pthread_mutex_unlock(&surface_lock);
	}
	glDeleteTextures(n, textures);
}

static void
my_glFramebufferTexture2D(void *context, GLenum target, GLenum attachment, GLenum textarget, GLuint texture, GLint level)
{
	static _Atomic unsigned said;
	struct eagl *e = context;
	double sx = 1, sy = 1;

	enter(e);
	glFramebufferTexture2D(target, attachment, textarget, texture, level);
	if (texture != 0 && attachment == GL_COLOR_ATTACHMENT0 && atomic_load(&surface_textures_made)) {
		pthread_mutex_lock(&surface_lock);
		struct surface_texture *t = surface_texture_of(e, texture);

		if (t != NULL && !t->drawn_into) {      /* (12-09) drawn into: read back into its IOSurface at glFlush/glFinish */
			t->drawn_into = true;
			atomic_fetch_add(&surface_targets, 1);
		}
		pthread_mutex_unlock(&surface_lock);
	}
	if (atomic_fetch_add(&said, 1) < 24) {
		GLint fb = 0;

		glGetIntegerv(GL_FRAMEBUFFER_BINDING, &fb);
		say("framebuffer %d: attachment %#x = texture %u level %d%s, complete %#x\n", fb, attachment, texture, level,
		    texture_scale(e, texture, &sx, &sy) ? " (a companion texture)" : "", glCheckFramebufferStatus(target));
	}
	if (e->have_viewport || e->have_scissor) {
		apply_view(e);
	}
}

/*
 * (1.19, 2026-11-14, run mc3: Minecraft's framebuffer complete, frames still all the same) glDiscardFramebufferEXT /
 * glInvalidateFramebuffer (one entry, 0x2000): on Apple's GPUs a discarded colour attachment of the drawable is harmless (the
 * tile memory is written out by then), through Mesa and zink it is really gone before -presentRenderbuffer: reads it back.
 * The drawable's colour attachment is kept out of the list; depth and stencil are discarded as asked.
 */
static void
my_glInvalidateFramebuffer(void *context, GLenum target, GLsizei count, const GLenum *attachments)
{
	static _Atomic unsigned said;
	struct eagl *e = context;
	GLint type = 0, name = 0;
	GLenum kept[16];
	GLsizei n = 0;
	double sx, sy;
	bool drawable = false;

	enter(e);
	glGetFramebufferAttachmentParameteriv(target, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE, &type);
	if (type == GL_RENDERBUFFER) {
		glGetFramebufferAttachmentParameteriv(target, GL_COLOR_ATTACHMENT0, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME, &name);
		drawable = drawable_scale(e, (GLuint)name, &sx, &sy, NULL, NULL);
	}
	for (GLsizei i = 0; i < count && n < 16; i++) {
		if (drawable && (attachments[i] == GL_COLOR_ATTACHMENT0 || attachments[i] == 0x1800 /* GL_COLOR */)) {
			continue;
		}
		kept[n++] = attachments[i];
	}
	if (atomic_fetch_add(&said, 1) < 6) {
		say("discard on framebuffer %#x: %d attachment(s) asked (first %#x), %d done%s\n", target, count,
		    count > 0 ? attachments[0] : 0, n, n < count ? " (the drawable's colour kept)" : "");
	}
	if (n > 0) {
		glInvalidateFramebuffer(target, n, kept);
	}
}

static GLenum
my_glCheckFramebufferStatus(void *context, GLenum target)
{
	static _Atomic unsigned said;
	GLenum status;

	enter(context);
	status = glCheckFramebufferStatus(target);
	if (status != 0x8cd5 /* GL_FRAMEBUFFER_COMPLETE */ && atomic_fetch_add(&said, 1) < 8) {
		say("framebuffer %#x is NOT complete: %#x\n", target, status);
	}
	return status;
}

typedef struct { double x, y, width, height; } rect;

static BOOL
my_renderbufferStorage(id self, SEL selector, unsigned long target, id layer)
{
	struct eagl *e = context_of(self);
	struct drawable *d;
	GLint renderbuffer = 0;
	rect bounds;
	double scale;
	GLsizei width, height;

	(void)selector;
	if (e == NULL || layer == nil || target != GL_RENDERBUFFER) {
		return NO;
	}
	enter(e);
	glGetIntegerv(GL_RENDERBUFFER_BINDING, &renderbuffer);
	if (renderbuffer == 0 || (d = drawable_of(e, (GLuint)renderbuffer, true)) == NULL) {
		say("-renderbufferStorage:fromDrawable: renderbuffer %d: not done\n", renderbuffer);
		return NO;
	}
	bounds = ((rect (*)(id, SEL))objc_msgSend)(layer, sel_registerName("bounds"));
	scale = ((double (*)(id, SEL))objc_msgSend)(layer, sel_registerName("contentsScale"));
	if (scale <= 0) {
		scale = 1;
	}
	/* (softpipe: every pixel by the processor -- by default the layer's points, not its pixels; gl_scale=30 = 3x) */
	width = (GLsizei)(bounds.width * gl_scale / 10.0 + 0.5);
	height = (GLsizei)(bounds.height * gl_scale / 10.0 + 0.5);
	if (gl_scale / 10.0 > scale) {
		width = (GLsizei)(bounds.width * scale + 0.5);
		height = (GLsizei)(bounds.height * scale + 0.5);
	}
	width = width < 1 ? 1 : width;
	height = height < 1 ? 1 : height;
	keep_errors();
	glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, width, height);
	if (glGetError() != 0) {
		say("-renderbufferStorage:fromDrawable: %d x %d refused by the library\n", width, height);
		return NO;
	}
	if (d->layer != layer) {
		if (d->layer != nil) {
			CFRelease((CFTypeRef)d->layer);
		}
		d->layer = (id)CFRetain((CFTypeRef)layer);
	}
	d->width = width;
	d->height = height;
	d->full_width = (GLsizei)(bounds.width * scale + 0.5);
	d->full_height = (GLsizei)(bounds.height * scale + 0.5);
	d->opaque = ((BOOL (*)(id, SEL))objc_msgSend)(layer, sel_registerName("isOpaque"));
	/* run 9 (15:58): the game set its viewport before the storage existed and never again -- applied anew here */
	if (e->have_viewport || e->have_scissor) {
		apply_view(e);
	}
	say("-renderbufferStorage:fromDrawable: renderbuffer %d is %d x %d (layer %.0f x %.0f points, scale %.1f, %s)\n",
	    renderbuffer, width, height, bounds.width, bounds.height, scale, d->opaque ? "opaque" : "not opaque");
	return YES;
}

/*
 * Run 11 (16:30): frames made at ~4 a second, yet the screen kept the first: the CAEAGLLayer's own contents are not
 * taken again (it is a layer whose contents CoreAnimation expects from its image queue). The pictures go into a plain
 * CALayer of ours inside it, the size of its bounds (boot-arg gl_sublayer=0: into the CAEAGLLayer as before).
 */
/*
 * Run rot4 (18:00): THE FREEZE. The window server's Metal-on-Vulkan logged, every frame, "texture over buffer refused
 * ... new_texture_with_iosurface_plane / the driver refused an import: ERROR_INVALID_EXTERNAL_HANDLE" and sent the
 * display no frame at all: a CGImage given as contents reaches it as plain memory, which needs a host-memory import that
 * this Turnip has off -- in landscape (the rotated path) every frame failed. So the frames go as IOSurfaces (what a real
 * CAEAGLLayer gives), which it imports as surfaces: three in turn, BGRA. Boot-arg gl_surface=0: CGImages as before.
 */
static int use_surface = 1;
static uint32_t last_centre;            /* (1.20) the last frame's middle pixel, for the 2 s line */
static GLuint last_presented;

static IOSurfaceRef
make_surface(GLsizei width, GLsizei height)
{
	int w = width, h = height, bpe = 4, row = ((width * 4) + 63) & ~63;
	unsigned format = 'BGRA';
	const void *keys[] = { kIOSurfaceWidth, kIOSurfaceHeight, kIOSurfaceBytesPerElement, kIOSurfaceBytesPerRow,
		kIOSurfacePixelFormat };
	const void *values[] = { CFNumberCreate(NULL, kCFNumberIntType, &w), CFNumberCreate(NULL, kCFNumberIntType, &h),
		CFNumberCreate(NULL, kCFNumberIntType, &bpe), CFNumberCreate(NULL, kCFNumberIntType, &row),
		CFNumberCreate(NULL, kCFNumberIntType, &format) };
	CFDictionaryRef properties = CFDictionaryCreate(NULL, keys, values, 5, &kCFTypeDictionaryKeyCallBacks,
	    &kCFTypeDictionaryValueCallBacks);
	IOSurfaceRef surface = IOSurfaceCreate(properties);

	CFRelease(properties);
	for (int i = 0; i < 5; i++) {
		CFRelease(values[i]);
	}
	return surface;
}

/* RGBA rows from OpenGL (bottom first) -> the surface's BGRA rows (top first) */
static void
fill_surface(IOSurfaceRef surface, const uint8_t *pixels, GLsizei width, GLsizei height, bool opaque)
{
	uint8_t *base;
	size_t row;

	IOSurfaceLock(surface, 0, NULL);
	base = IOSurfaceGetBaseAddress(surface);
	row = IOSurfaceGetBytesPerRow(surface);
	for (GLsizei y = 0; y < height; y++) {
		const uint8_t *from = pixels + (size_t)(height - 1 - y) * (size_t)width * 4;
		uint8_t *to = base + (size_t)y * row;
		GLsizei x = 0;

		/* (12-09) 16 pixels at a time: R and B swapped by NEON's de-interleaving load / interleaving store */
		for (; x + 16 <= width; x += 16, from += 64, to += 64) {
			uint8x16x4_t p = vld4q_u8(from), q;

			q.val[0] = p.val[2];
			q.val[1] = p.val[1];
			q.val[2] = p.val[0];
			q.val[3] = opaque ? vdupq_n_u8(255) : p.val[3];
			vst4q_u8(to, q);
		}
		for (; x < width; x++, from += 4, to += 4) {
			to[0] = from[2];
			to[1] = from[1];
			to[2] = from[0];
			to[3] = opaque ? 255 : from[3];
		}
	}
	IOSurfaceUnlock(surface, 0, NULL);
}

/*
 * (12-09, System Check coreimage.eagl: SIGSEGV pc 0, lr OpenGLES+0x6b24) -[EAGLContext texImageIOSurface:target:internalFormat:
 * width:height:format:type:plane:invert:] -- how Core Image's CIContext contextWithEAGLContext: makes textures of IOSurfaces --
 * walks the macro context in _private, which is our head: a call through NULL. Done here instead (no zero-copy): the surface's
 * pixels go into the bound texture; a texture that is then a framebuffer's colour attachment has its drawing read back into
 * the surface at glFlush / glFinish (Core Image reads the surface after those). 8-bit BGRA/RGBA and half-float RGBA; other
 * kinds answer NO. Stack layout of the call (24A437's short form): type 8 bytes, plane 4, invert 1. (Table: near struct drawable.)
 */
static uint16_t
float_to_half(float f)
{
	union { float f; uint32_t u; } v = { f };
	uint32_t sign = (v.u >> 16) & 0x8000, exp = (v.u >> 23) & 0xff, man = v.u & 0x7fffff;

	if (exp == 0xff) {
		return (uint16_t)(sign | 0x7c00 | (man ? 0x200 : 0));
	}
	int e = (int)exp - 127 + 15;
	if (e >= 31) {
		return (uint16_t)(sign | 0x7c00);
	}
	if (e <= 0) {
		if (e < -10) {
			return (uint16_t)sign;
		}
		man |= 0x800000;
		return (uint16_t)(sign | (man >> (14 - e)));
	}
	return (uint16_t)(sign | ((uint32_t)e << 10) | (man >> 13));
}

static bool
surface_kind(GLenum format, GLenum type, size_t *bytes)
{
	if ((format == 0x80e1 /* BGRA_EXT */ || format == GL_RGBA) &&
	    (type == GL_UNSIGNED_BYTE || type == 0x8367 /* UNSIGNED_INT_8_8_8_8_REV */)) {
		*bytes = 4;
		return true;
	}
	if (format == GL_RGBA && (type == 0x8d61 /* HALF_FLOAT_OES */ || type == 0x140b /* HALF_FLOAT */)) {
		*bytes = 8;
		return true;
	}
	return false;
}

static void *
surface_plane(IOSurfaceRef s, uint32_t plane, size_t *row)
{
	if (IOSurfaceGetPlaneCount(s) > 0) {
		*row = IOSurfaceGetBytesPerRowOfPlane(s, plane);
		return IOSurfaceGetBaseAddressOfPlane(s, plane);
	}
	*row = IOSurfaceGetBytesPerRow(s);
	return IOSurfaceGetBaseAddress(s);
}

static void
surface_forget(struct surface_texture *t)
{
	if (t->drawn_into) {
		atomic_fetch_sub(&surface_targets, 1);
	}
	if (t->surface != NULL) {
		CFRelease(t->surface);
	}
	memset(t, 0, sizeof(*t));
}

static struct surface_texture *
surface_texture_of(struct eagl *e, GLuint texture)
{
	for (unsigned i = 0; i < SURFACE_TEXTURES; i++) {
		if (surface_textures[i].e == e && surface_textures[i].texture == texture && texture != 0) {
			return &surface_textures[i];
		}
	}
	return NULL;
}

static BOOL
my_texImageIOSurface_invert(id self, SEL selector, IOSurfaceRef surface, unsigned long target, unsigned long internal_format,
    uint32_t width, uint32_t height, unsigned long format, unsigned long type, uint32_t plane, BOOL invert)
{
	static _Atomic unsigned said;
	struct eagl *e = context_of(self);
	GLint bound = 0, align = 4, row_length = 0, skip_rows = 0, skip_pixels = 0, unpack_buffer = 0;
	size_t bytes, row, tight;
	uint8_t *base, *pixels;
	GLenum error;

	(void)selector;
	(void)internal_format;
	if (e == NULL || surface == NULL || width == 0 || height == 0 || !surface_kind((GLenum)format, (GLenum)type, &bytes)) {
		if (atomic_fetch_add(&said, 1) < 12) {
			say("texImageIOSurface: %ux%u format %#lx type %#lx: not done (kind not handled)\n", width, height, format, type);
		}
		return NO;
	}
	enter(e);
	tight = (size_t)width * bytes;
	if ((pixels = malloc(tight * height)) == NULL) {
		return NO;
	}
	IOSurfaceLock(surface, 1 /* kIOSurfaceLockReadOnly */, NULL);
	base = surface_plane(surface, plane, &row);
	for (uint32_t y = 0; y < height; y++) {
		const uint8_t *from = base + (size_t)(invert ? height - 1 - y : y) * row;
		uint8_t *to = pixels + (size_t)y * tight;

		if (bytes == 4 && format == 0x80e1) {   /* BGRA -> RGBA: the texture is made RGBA (Mesa refuses BGRA into RGBA) */
			for (uint32_t x = 0; x < width; x++) {
				to[4 * x] = from[4 * x + 2], to[4 * x + 1] = from[4 * x + 1], to[4 * x + 2] = from[4 * x];
				to[4 * x + 3] = from[4 * x + 3];
			}
		} else {
			memcpy(to, from, tight);
		}
	}
	IOSurfaceUnlock(surface, 1, NULL);
	keep_errors();
	glGetIntegerv(0x8069 /* GL_TEXTURE_BINDING_2D */, &bound);
	glGetIntegerv(0x0cf5 /* GL_UNPACK_ALIGNMENT */, &align);
	glPixelStorei(0x0cf5, 1);
	if (e->api >= 3) {
		glGetIntegerv(0x0cf2, &row_length);
		glGetIntegerv(0x0cf3, &skip_rows);
		glGetIntegerv(0x0cf4, &skip_pixels);
		glGetIntegerv(0x88ef /* GL_PIXEL_UNPACK_BUFFER_BINDING */, &unpack_buffer);
		glPixelStorei(0x0cf2, 0), glPixelStorei(0x0cf3, 0), glPixelStorei(0x0cf4, 0);
		glBindBuffer(0x88ec /* GL_PIXEL_UNPACK_BUFFER */, 0);
	}
	if (bytes == 4) {
		glTexImage2D((GLenum)target, 0, GL_RGBA, (GLsizei)width, (GLsizei)height, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels);
	} else {
		glTexImage2D((GLenum)target, 0, e->api >= 3 ? 0x881a /* GL_RGBA16F */ : GL_RGBA, (GLsizei)width, (GLsizei)height, 0,
		    GL_RGBA, e->api >= 3 ? 0x140b : 0x8d61, pixels);
	}
	error = glGetError();
	glPixelStorei(0x0cf5, align);
	if (e->api >= 3) {
		glPixelStorei(0x0cf2, row_length), glPixelStorei(0x0cf3, skip_rows), glPixelStorei(0x0cf4, skip_pixels);
		glBindBuffer(0x88ec, (GLuint)unpack_buffer);
	}
	free(pixels);
	if (error == 0 && bound != 0) {
		pthread_mutex_lock(&surface_lock);
		struct surface_texture *t = surface_texture_of(e, (GLuint)bound);

		for (unsigned i = 0; t == NULL && i < SURFACE_TEXTURES; i++) {
			if (surface_textures[i].e == NULL) {
				t = &surface_textures[i];
			}
		}
		if (t == NULL) {                        /* all in use: the first one goes */
			t = &surface_textures[0];
		}
		surface_forget(t);
		*t = (struct surface_texture){ e, (GLuint)bound, (IOSurfaceRef)CFRetain(surface), (GLenum)format, (GLenum)type,
			(GLsizei)width, (GLsizei)height, plane, invert, false };
		atomic_store(&surface_textures_made, 1);
		pthread_mutex_unlock(&surface_lock);
	}
	if (atomic_fetch_add(&said, 1) < 12) {
		say("texImageIOSurface: surface %u %ux%u plane %u format %#lx type %#lx%s -> texture %d, error %#x\n",
		    IOSurfaceGetID(surface), width, height, plane, format, type, invert ? " inverted" : "", bound, error);
	}
	return error == 0;
}

static BOOL
my_texImageIOSurface(id self, SEL selector, IOSurfaceRef surface, unsigned long target, unsigned long internal_format,
    uint32_t width, uint32_t height, unsigned long format, unsigned long type, uint32_t plane)
{
	return my_texImageIOSurface_invert(self, selector, surface, target, internal_format, width, height, format, type, plane, NO);
}

/* the drawing of every IOSurface texture of this context that is a colour attachment, back into its surface */
static void
surfaces_back(struct eagl *e)
{
	GLint draw = 0, read = 0, pack = 4, pack_row = 0, pack_buffer = 0;
	bool bound_ours = false;

	if (atomic_load(&surface_targets) == 0) {
		return;
	}
	pthread_mutex_lock(&surface_lock);
	for (unsigned i = 0; i < SURFACE_TEXTURES; i++) {
		struct surface_texture *t = &surface_textures[i];
		size_t bytes, row, tight;
		uint8_t *pixels, *base;

		if (t->e != e || !t->drawn_into || !surface_kind(t->format, t->type, &bytes)) {
			continue;
		}
		tight = (size_t)t->width * 4 * (bytes == 8 ? 4 : 1);  /* half floats are read as floats */
		if ((pixels = malloc(tight * (size_t)t->height)) == NULL) {
			continue;
		}
		if (!bound_ours) {
			keep_errors();
			glGetIntegerv(GL_FRAMEBUFFER_BINDING, &draw);
			glGetIntegerv(GL_PACK_ALIGNMENT, &pack);
			if (e->api >= 3) {
				glGetIntegerv(0x8caa /* GL_READ_FRAMEBUFFER_BINDING */, &read);
				glGetIntegerv(GL_PACK_ROW_LENGTH, &pack_row);
				glGetIntegerv(GL_PIXEL_PACK_BUFFER_BINDING, &pack_buffer);
				glPixelStorei(GL_PACK_ROW_LENGTH, 0);
				glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
			}
			if (e->surface_fbo == 0) {
				glGenFramebuffers(1, &e->surface_fbo);
			}
			glBindFramebuffer(GL_FRAMEBUFFER, e->surface_fbo);
			glPixelStorei(GL_PACK_ALIGNMENT, 1);
			bound_ours = true;
		}
		glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, 0x0de1, t->texture, 0);
		glReadPixels(0, 0, t->width, t->height, GL_RGBA, bytes == 8 ? 0x1406 /* GL_FLOAT */ : GL_UNSIGNED_BYTE, pixels);
		if (glGetError() == 0) {
			IOSurfaceLock(t->surface, 0, NULL);
			base = surface_plane(t->surface, t->plane, &row);
			for (GLsizei y = 0; y < t->height; y++) {
				const uint8_t *from = pixels + (size_t)y * tight;
				uint8_t *to = base + (size_t)(t->invert ? t->height - 1 - y : y) * row;

				if (bytes == 8) {
					const float *f = (const float *)from;
					uint16_t *h = (uint16_t *)to;

					for (GLsizei x = 0; x < t->width * 4; x++) {
						h[x] = float_to_half(f[x]);
					}
				} else if (t->format == 0x80e1) {
					for (GLsizei x = 0; x < t->width; x++) {
						to[4 * x] = from[4 * x + 2], to[4 * x + 1] = from[4 * x + 1], to[4 * x + 2] = from[4 * x];
						to[4 * x + 3] = from[4 * x + 3];
					}
				} else {
					memcpy(to, from, (size_t)t->width * 4);
				}
			}
			IOSurfaceUnlock(t->surface, 0, NULL);
		}
		free(pixels);
	}
	if (bound_ours) {
		glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, 0x0de1, 0, 0);
		glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)draw);
		glPixelStorei(GL_PACK_ALIGNMENT, pack);
		if (e->api >= 3) {
			glBindFramebuffer(0x8ca8 /* GL_READ_FRAMEBUFFER */, (GLuint)read);
			glPixelStorei(GL_PACK_ROW_LENGTH, pack_row);
			glBindBuffer(GL_PIXEL_PACK_BUFFER, (GLuint)pack_buffer);
		}
	}
	pthread_mutex_unlock(&surface_lock);
}

static void
my_glFlush(void *context)
{
	enter(context);
	surfaces_back(context);
	glFlush();
}

static void
my_glFinish(void *context)
{
	enter(context);
	surfaces_back(context);
	glFinish();
}

static int use_sublayer = 1;
static int layers_after;                /* boot-arg gl_layers=SECONDS (see -presentRenderbuffer:) */

static void
show(id layer, CFTypeRef image)
{
	Class transaction = objc_getClass("CATransaction");
	static const char key = 0;
	id target = layer;

	((void (*)(id, SEL))objc_msgSend)((id)transaction, sel_registerName("begin"));
	((void (*)(id, SEL, BOOL))objc_msgSend)((id)transaction, sel_registerName("setDisableActions:"), YES);
	if (use_sublayer) {
		typedef struct { double x, y, w, h; } box;
		id sub = objc_getAssociatedObject(layer, &key);
		box bounds = ((box (*)(id, SEL))objc_msgSend)(layer, sel_registerName("bounds"));

		if (sub == nil) {
			sub = ((id (*)(id, SEL))objc_msgSend)((id)objc_getClass("CALayer"), sel_registerName("layer"));
			objc_setAssociatedObject(layer, &key, sub, OBJC_ASSOCIATION_RETAIN);
			((void (*)(id, SEL, id))objc_msgSend)(layer, sel_registerName("addSublayer:"), sub);
			say("pictures go into a CALayer of ours inside the CAEAGLLayer (%.0f x %.0f)\n", bounds.w, bounds.h);
		}
		((void (*)(id, SEL, box))objc_msgSend)(sub, sel_registerName("setFrame:"), bounds);
		target = sub;
	}
	((void (*)(id, SEL, id))objc_msgSend)(target, sel_registerName("setContents:"), (id)image);
	((void (*)(id, SEL))objc_msgSend)((id)transaction, sel_registerName("commit"));
}

static BOOL
my_presentRenderbuffer(id self, SEL selector, unsigned long target)
{
	struct eagl *e = context_of(self);
	struct drawable *d;
	GLint renderbuffer = 0, framebuffer = 0, pack = 4, row = 0, pack_buffer = 0;
	CFMutableDataRef data;
	uint8_t *pixels;
	size_t stride;
	CGDataProviderRef provider;
	CGColorSpaceRef space;
	CGImageRef image;
	CFTypeRef picture;                      /* what the layer is given: an IOSurface (gl_surface) or a CGImage */

	uint64_t present_began = mach_absolute_time();
	uint32_t frame_sum = 0;

	(void)selector;
	if (e == NULL || target != GL_RENDERBUFFER) {
		return NO;
	}
	enter(e);
	glGetIntegerv(GL_RENDERBUFFER_BINDING, &renderbuffer);
	if ((d = drawable_of(e, (GLuint)renderbuffer, false)) == NULL || d->layer == nil) {
		if (e->frames++ < 3) {
			say("-presentRenderbuffer: renderbuffer %d has no drawable\n", renderbuffer);
		}
		return NO;
	}
	stride = (size_t)d->width * 4;
	if (use_surface) {
		size_t need = stride * (size_t)d->height;

		if (d->readback_size < need) {
			free(d->readback);
			d->readback = malloc(need);
			d->readback_size = d->readback != NULL ? need : 0;
		}
		if (d->readback == NULL) {
			return NO;
		}
		data = NULL;
		pixels = d->readback;
	} else {
		if ((data = CFDataCreateMutable(kCFAllocatorDefault, (CFIndex)(stride * (size_t)d->height))) == NULL) {
			return NO;
		}
		CFDataSetLength(data, (CFIndex)(stride * (size_t)d->height));
		pixels = CFDataGetMutableBytePtr(data);
	}

	/* read it back through a framebuffer of ours; the application's bindings and pack state as they were */
	glGetIntegerv(GL_FRAMEBUFFER_BINDING, &framebuffer);
	glGetIntegerv(GL_PACK_ALIGNMENT, &pack);
	if (d->read_framebuffer == 0) {
		glGenFramebuffers(1, &d->read_framebuffer);
		say("our read-back framebuffer for renderbuffer %d is %u (in the application's names)\n", renderbuffer,
		    d->read_framebuffer);
	}
	glBindFramebuffer(GL_FRAMEBUFFER, d->read_framebuffer);
	glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, (GLuint)renderbuffer);
	glPixelStorei(GL_PACK_ALIGNMENT, 4);
	if (e->api >= 3) {
		glGetIntegerv(GL_PACK_ROW_LENGTH, &row);
		glGetIntegerv(GL_PIXEL_PACK_BUFFER_BINDING, &pack_buffer);
		glPixelStorei(GL_PACK_ROW_LENGTH, 0);
		glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
	}
	glReadPixels(0, 0, d->width, d->height, GL_RGBA, GL_UNSIGNED_BYTE, pixels);
	glPixelStorei(GL_PACK_ALIGNMENT, pack);
	if (e->api >= 3) {
		glPixelStorei(GL_PACK_ROW_LENGTH, row);
		glBindBuffer(GL_PIXEL_PACK_BUFFER, (GLuint)pack_buffer);
	}
	glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)framebuffer);

	/* a checksum of the middle row: do the frames differ? (counted in the 2 s line below) */
	{
		const uint32_t *row = (const uint32_t *)(pixels + (size_t)(d->height / 2) * stride);
		uint32_t sum = 2166136261u;

		for (GLsizei x = 0; x < d->width; x += 3) {
			sum = (sum ^ row[x]) * 16777619u;
		}
		frame_sum = sum;
		last_centre = row[d->width / 2];        /* (1.20) said in the 2 s line: RGBA of the middle pixel */
		last_presented = (GLuint)renderbuffer;
	}
	if (use_surface) {
		IOSurfaceRef surface;
		unsigned k = d->next_surface++ % 3;

		if (d->surfaces[k] == NULL || (GLsizei)IOSurfaceGetWidth(d->surfaces[k]) != d->width ||
		    (GLsizei)IOSurfaceGetHeight(d->surfaces[k]) != d->height) {
			if (d->surfaces[k] != NULL) {
				CFRelease(d->surfaces[k]);
			}
			d->surfaces[k] = make_surface(d->width, d->height);
			if (e->frames < 3) {
				say("frames go as IOSurface %u (%d x %d BGRA)\n", d->surfaces[k] ? IOSurfaceGetID(d->surfaces[k]) : 0, d->width,
				    d->height);
			}
		}
		if ((surface = d->surfaces[k]) == NULL) {
			return NO;
		}
		fill_surface(surface, pixels, d->width, d->height, d->opaque);
		picture = CFRetain(surface);
		goto made;
	}
	/* OpenGL's first row is the bottom one */
	{
		uint8_t *row_buffer = malloc(stride);

		if (row_buffer != NULL) {
			for (GLsizei y = 0; y < d->height / 2; y++) {
				uint8_t *top = pixels + (size_t)y * stride, *bottom = pixels + (size_t)(d->height - 1 - y) * stride;

				memcpy(row_buffer, top, stride);
				memcpy(top, bottom, stride);
				memcpy(bottom, row_buffer, stride);
			}
			free(row_buffer);
		}
	}
	provider = CGDataProviderCreateWithCFData(data);
	CFRelease(data);
	space = CGColorSpaceCreateDeviceRGB();
	image = CGImageCreate((size_t)d->width, (size_t)d->height, 8, 32, stride, space,
	    kCGBitmapByteOrderDefault | (d->opaque ? kCGImageAlphaNoneSkipLast : kCGImageAlphaPremultipliedLast), provider, NULL,
	    false, kCGRenderingIntentDefault);
	CGColorSpaceRelease(space);
	CGDataProviderRelease(provider);
	if (image == NULL) {
		return NO;
	}
	picture = image;
made:
	/* (3.5, Jetpack's thrown rectangles) one frame's calls, with their arguments, ~45 s into play (900 frames at ~20 a second) */
	if (e->frames == 900 && getenv("HAKIOS_GL_NO_FRAME_TRACE") == NULL) {
		say("-presentRenderbuffer: frame 900: the next 400 calls are traced\n");
		trace_left = 400;
	}
	if (e->frames++ == 0) {
		say("-presentRenderbuffer: first frame, %d x %d, to the layer\n", d->width, d->height);
		/*
		 * Boot-arg gl_layers=SECONDS (rotation work, 17:15): that long after the first frame, SpringBoard is asked to write
		 * down its windows and layers (inject_sb.c layers(), Darwin notification com.hakios.layers) -- what covers the
		 * game when its landscape screen freezes.
		 */
		if (layers_after > 0) {
			dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)layers_after * NSEC_PER_SEC), dispatch_get_main_queue(), ^{
				say("asking SpringBoard for its layers (com.hakios.layers)\n");
				notify_post("com.hakios.layers");
			});
		}
	}
	/*
	 * Run 10 (16:20): the menu showed, then "froze" (touches dead, music on): how fast are frames made? Every 2 s: frames,
	 * frames a second, and our own share of a frame (read back + picture) -- the rest is the game and Mesa drawing.
	 */
	{
		static uint64_t window_start, ours_ticks;
		static unsigned window_frames;
		static mach_timebase_info_data_t tb;
		uint64_t now = mach_absolute_time();

		if (tb.denom == 0) {
			mach_timebase_info(&tb);
			window_start = now;
		}
		static uint32_t last_sum;
		static unsigned changed;

		window_frames++;
		changed += frame_sum != last_sum;
		last_sum = frame_sum;
		ours_ticks += now - present_began;
		if ((now - window_start) * tb.numer / tb.denom >= 2000000000ULL) {
			double seconds = (double)(now - window_start) * tb.numer / tb.denom / 1e9;

			say("frames: %u in %.1f s = %.1f a second, %u of them different; read back + picture %.1f ms a frame (%d x %d); "
			    "renderbuffer %u (%s), middle pixel %08x (RGBA, little end first)\n",
			    window_frames, seconds, window_frames / seconds, changed,
			    (double)ours_ticks * tb.numer / tb.denom / 1e6 / window_frames, d->width, d->height, last_presented,
			    glIsRenderbuffer(last_presented) ? "a renderbuffer" : "NOT a renderbuffer now", last_centre);
			window_start = now;
			window_frames = 0;
			changed = 0;
			ours_ticks = 0;
		}
	}
	if (pthread_main_np()) {
		show(d->layer, picture);
		CFRelease(picture);
	} else if (atomic_exchange(&d->pending, 1) == 0) {
		/* (a thread of the game's own: the picture goes to the main thread; one at a time, the rest are dropped) */
		id layer = (id)CFRetain((CFTypeRef)d->layer);

		dispatch_async(dispatch_get_main_queue(), ^{
			show(layer, picture);
			CFRelease(picture);
			CFRelease((CFTypeRef)layer);
			atomic_store(&d->pending, 0);
		});
	} else {
		CFRelease(picture);
	}
	return YES;
}

/*
 * (12-08) -presentRenderbuffer:atTime: and -presentRenderbuffer:afterMinimumDuration: (CFTimeInterval): Apple's walk the
 * context's _private as theirs, and it is our head -> SIGSEGV in OpenGLES+0x6750 (System Check's es2.screen/es3.screen).
 * Presented at once, as -presentRenderbuffer: does (the time is a wish; a frame now is what the app sees on a slow port).
 */
static BOOL
my_presentRenderbuffer_atTime(id self, SEL selector, unsigned long target, double when)
{
	(void)when;
	return my_presentRenderbuffer(self, selector, target);
}

static void
my_dealloc(id self, SEL selector)
{
	struct objc_super super = { self, class_getSuperclass(objc_getClass("EAGLContext")) };
	struct eagl *e = context_of(self);

	if (e != NULL) {
		Class class = objc_getClass("EAGLContext");

		/* not left as OpenGLES's current context of this thread (its slot would point into freed memory) */
		if (((id (*)(id, SEL))objc_msgSend)((id)class, sel_registerName("currentContext")) == self) {
			((BOOL (*)(id, SEL, id))objc_msgSend)((id)class, sel_registerName("setCurrentContext:"), nil);
		}
		pthread_mutex_lock(&contexts_lock);
		for (unsigned i = 0; i < CONTEXTS; i++) {
			if (contexts[i] == e) {
				contexts[i] = NULL;
			}
		}
		pthread_mutex_unlock(&contexts_lock);
		for (unsigned i = 0; i < DRAWABLES; i++) {
			if (drawables[i].e == e) {
				if (drawables[i].layer != nil) {
					CFRelease((CFTypeRef)drawables[i].layer);
				}
				for (unsigned k = 0; k < 3; k++) {
					if (drawables[i].surfaces[k] != NULL) {
						CFRelease(drawables[i].surfaces[k]);
					}
				}
				free(drawables[i].readback);
				memset(&drawables[i], 0, sizeof(drawables[i]));
			}
		}
		pthread_mutex_lock(&surface_lock);
		for (unsigned i = 0; i < SURFACE_TEXTURES; i++) {
			if (surface_textures[i].e == e) {
				surface_forget(&surface_textures[i]);
			}
		}
		pthread_mutex_unlock(&surface_lock);
		if (thread_current == e) {
			hakios_gl_make_current(NULL);
			thread_current = NULL;
		}
		hakios_gl_destroy(e->gl);
		free(e);
	}
	((void (*)(struct objc_super *, SEL))objc_msgSendSuper)(&super, selector);
}

/*
 * Boot-arg gl_dump=1 (run 4, 14:55): an application's gl* calls are iOS's OpenGLES functions, which find the current
 * context on their own (CoreAnimation calls the table directly, an application does not); with our EAGLContext they found
 * none -- glGetString answered NULL, no call reached the table. What they read, and what +setCurrentContext: writes, is
 * dumped here as instruction words (disassembled on the PC: llvm-mc --disassemble -triple=arm64), with the targets of
 * the first direct calls, and EAGLContext's instance variables.
 */
static void
dump_words(const char *what, const void *at, unsigned count)
{
	const uint32_t *w = at;

	if (at == NULL) {
		say("dump %s: not found\n", what);
		return;
	}
	say("dump %s at %p:\n", what, at);
	for (unsigned i = 0; i < count; i += 8) {
		say("dump %s +%03x: %08x %08x %08x %08x %08x %08x %08x %08x\n", what, i * 4, w[i], w[i + 1], w[i + 2], w[i + 3],
		    w[i + 4], w[i + 5], w[i + 6], w[i + 7]);
	}
}

static void
dump_with_calls(const char *what, const void *at, unsigned count, unsigned follow)
{
	const uint32_t *w = at;
	unsigned followed = 0;

	dump_words(what, at, count);
	for (unsigned i = 0; at != NULL && i < count && followed < follow; i++) {
		if ((w[i] & 0xfc000000u) == 0x94000000u || (w[i] & 0xfc000000u) == 0x14000000u) {     /* bl / b imm26 */
			int64_t imm = (int64_t)((w[i] & 0x03ffffffu) << 6) >> 4;
			const void *target = (const uint8_t *)&w[i] + imm;
			char name[96];

			snprintf(name, sizeof(name), "%s.call%u(+%03x)", what, followed, i * 4);
			dump_words(name, target, 32);
			followed++;
		}
	}
}

static void
dump_opengles(Class class)
{
	void *gles = dlopen("/System/Library/Frameworks/OpenGLES.framework/OpenGLES", RTLD_NOLOAD | RTLD_LAZY);
	Class meta = object_getClass((id)class);
	unsigned count = 0;
	Ivar *ivars;

	dump_with_calls("glGetString", gles ? dlsym(gles, "glGetString") : NULL, 24, 3);
	dump_with_calls("glClear", gles ? dlsym(gles, "glClear") : NULL, 16, 2);
	dump_with_calls("+setCurrentContext:", (const void *)method_getImplementation(class_getInstanceMethod(meta,
	    sel_registerName("setCurrentContext:"))), 64, 6);
	dump_with_calls("+currentContext", (const void *)method_getImplementation(class_getInstanceMethod(meta,
	    sel_registerName("currentContext"))), 24, 2);
	dump_words("-getMacroContextPrivate", (const void *)method_getImplementation(class_getInstanceMethod(class,
	    sel_registerName("getMacroContextPrivate"))), 16);
	ivars = class_copyIvarList(class, &count);
	for (unsigned i = 0; i < count; i++) {
		say("ivar %s %s at %td\n", ivar_getName(ivars[i]), ivar_getTypeEncoding(ivars[i]) ?: "?", ivar_getOffset(ivars[i]));
	}
	free(ivars);
	say("dump: TPIDRRO_EL0 / pthread_self %p, instance size %zu\n", (void *)pthread_self(), class_getInstanceSize(class));
}

/*
 * Run 6 (15:20): the game's glGetString(GL_VENDOR) (GeometryJump +0x324a10) still answered NULL = OpenGLES's slot 30
 * empty, though the context was ours and _private set. +setCurrentContext: wrapped: what it was given, what it answered,
 * and the slot afterwards, read from the thread's register as OpenGLES reads it.
 */
static BOOL (*apple_setCurrentContext)(id, SEL, id);

static void *
gl_slot(void)
{
	void **tsd;

	__asm__ volatile("mrs %0, TPIDRRO_EL0" : "=r"(tsd));
	tsd = (void **)((uintptr_t)tsd & ~(uintptr_t)7);
	return tsd[30];
}

static BOOL
my_setCurrentContext(id self, SEL selector, id context)
{
	static _Atomic unsigned said;
	struct eagl *e = context != nil ? context_of(context) : NULL;
	BOOL answer = apple_setCurrentContext(self, selector, context);

	/*
	 * Run 7 (15:31): slot 30 WAS set to our head, but the answer was NO -- its helper also stores into a second, dynamic
	 * TSD key that Apple's own -initWithAPI: creates (ours does not), and that store fails. The game (cocos2d) took NO for
	 * failure and cleared the context again. Slot 30 is all OpenGLES's gl* read: as asked for there = YES.
	 */
	if (!answer && (e != NULL || context == nil) && gl_slot() == (e != NULL ? (void *)e->head : NULL)) {
		answer = YES;
	}
	if (atomic_fetch_add(&said, 1) < 24) {
		say("+setCurrentContext:%p (%s) -> %s; slot 30 now %p (ours %p), thread %p%s\n", (void *)context,
		    context == nil ? "nil" : e != NULL ? "ours" : "NOT OURS", answer ? "YES" : "NO", gl_slot(), e ? (void *)e->head : NULL,
		    (void *)pthread_self(), pthread_main_np() ? " (main)" : "");
	}
	return answer;
}

/*
 * Boot-arg gl_portrait=1 (run 12, 16:50 -- rotation test): every orientation allowed, so that nothing has to rotate on a
 * phone whose SpringBoard stays portrait. UIKit takes what the application, its Info.plist (add-filza-persist.sh
 * GD_PORTRAIT) and its view controllers allow together: every view controller class that answers for itself, and
 * UIApplication's per-window answer, say "all" (UIInterfaceOrientationMaskAll = 30).
 */
static unsigned long all_orientations(id self, SEL selector) { (void)self; (void)selector; return 30; }
static unsigned long all_orientations_window(id self, SEL selector, id window)
{
	(void)self;
	(void)selector;
	(void)window;
	return 30;
}
static BOOL yes_rotate(id self, SEL selector) { (void)self; (void)selector; return YES; }

static void
allow_portrait(void)
{
	Class base = objc_getClass("UIViewController"), app = objc_getClass("UIApplication");
	SEL supported = sel_registerName("supportedInterfaceOrientations"), autorotate = sel_registerName("shouldAutorotate");
	unsigned count = 0, changed = 0;
	Class *classes;

	if (base == Nil) {
		return;
	}
	classes = objc_copyClassList(&count);
	for (unsigned i = 0; i < count; i++) {
		Class c = classes[i], s;

		for (s = class_getSuperclass(c); s != Nil && s != base; s = class_getSuperclass(s)) {
		}
		if (s != base && c != base) {
			continue;
		}
		Method m = class_getInstanceMethod(c, supported), up = class_getInstanceMethod(class_getSuperclass(c), supported);

		if (m != NULL && m != up && (c == base || method_getImplementation(m) != method_getImplementation(up))) {
			method_setImplementation(m, (IMP)all_orientations);
			changed++;
		}
		m = class_getInstanceMethod(c, autorotate);
		up = class_getInstanceMethod(class_getSuperclass(c), autorotate);
		if (m != NULL && m != up) {
			method_setImplementation(m, (IMP)yes_rotate);
		}
	}
	free(classes);
	if (app != Nil) {
		Method m = class_getInstanceMethod(app, sel_registerName("supportedInterfaceOrientationsForWindow:"));

		if (m != NULL) {
			method_setImplementation(m, (IMP)all_orientations_window);
		}
	}
	say("gl_portrait=1: every orientation allowed (%u view controller classes answered for)\n", changed);
}

__attribute__((constructor)) static void
install(void)
{
	static const struct {
		const char *name;
		IMP ours;
	} methods[] = {
		{ "initWithAPI:", (IMP)my_initWithAPI },
		{ "initWithAPI:sharegroup:", (IMP)my_initWithAPI_sharegroup },
		{ "initWithAPI:properties:", (IMP)my_initWithAPI_properties },
		{ "API", (IMP)my_API },
		{ "sharegroup", (IMP)my_sharegroup },
		{ "setParameter:to:", (IMP)my_setParameter },
		{ "getMacroContextPrivate", (IMP)my_getMacroContextPrivate },
		{ "renderbufferStorage:fromDrawable:", (IMP)my_renderbufferStorage },
		{ "presentRenderbuffer:", (IMP)my_presentRenderbuffer },
		{ "presentRenderbuffer:atTime:", (IMP)my_presentRenderbuffer_atTime },
		{ "presentRenderbuffer:afterMinimumDuration:", (IMP)my_presentRenderbuffer_atTime },
		{ "texImageIOSurface:target:internalFormat:width:height:format:type:plane:", (IMP)my_texImageIOSurface },
		{ "texImageIOSurface:target:internalFormat:width:height:format:type:plane:invert:", (IMP)my_texImageIOSurface_invert },
		{ "dealloc", (IMP)my_dealloc },
	};
	Class class = objc_getClass("EAGLContext");
	char arguments[1024] = "";
	size_t size = sizeof(arguments) - 1;
	const char *at;
	unsigned replaced = 0;

	if (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) == 0 && (at = strstr(arguments, "gl_scale=")) != NULL &&
	    (at == arguments || at[-1] == ' ')) {
		gl_scale = atoi(at + 9);
		gl_scale = gl_scale < 1 ? 1 : gl_scale > 30 ? 30 : gl_scale;
	}
	use_sublayer = strstr(arguments, "gl_sublayer=0") == NULL;
	use_surface = strstr(arguments, "gl_surface=0") == NULL;
	if ((at = strstr(arguments, "gl_layers=")) != NULL && (at == arguments || at[-1] == ' ')) {
		layers_after = atoi(at + 10);
	}
	if (strstr(arguments, "gl_portrait=1") != NULL) {
		allow_portrait();
	}
	gl_check = strstr(arguments, "gl_check=1") != NULL;     /* (12-09) the per-call error check: diagnostics only */
	if ((at = strstr(arguments, "gl_trace=")) != NULL && (at == arguments || at[-1] == ' ')) {
		trace_left = (unsigned)strtoul(at + 9, NULL, 10);
	}
	/*
	 * (iOS 27, 2026-12-07) Mesa names every GL error it raises ("Mesa: User error: GL_INVALID_OPERATION in glTexImage2D(...)")
	 * on stderr, which the owner's apps have in the loader's log: System Check's GPU tab had nearly every test fail with a
	 * GL_INVALID_OPERATION raised before the call it checked (tex.rgba8: RGBA/UNSIGNED_BYTE refused, BGRA fine), and Jetpack
	 * Joyride stops at 40% of its loading screen. Not for good: a game raising an error a frame fills the log (gl_quiet=1: off).
	 */
	if (strstr(arguments, "gl_quiet=1") == NULL) {
		setenv("MESA_DEBUG", "1", 0);
	}
	/* the GPU (1.14): libOSMesa's zink, OpenGL on Vulkan on Turnip, picked by the environment before the first context
	 * makes OSMesa's one screen; zink that does not come up falls back to softpipe in libOSMesa. gl_gpu=0: softpipe. */
	if (strstr(arguments, "gl_gpu=0") == NULL) {
		int console = open("/dev/console", O_WRONLY | O_NOCTTY);

		setenv("GALLIUM_DRIVER", "zink", 0);
		/* (12-09) zink's read-back staging memory (HOST_CACHED) mapped cached by Turnip, not write-combined: each frame's
		 * glReadPixels copy out of it no longer reads uncached memory (work/gpu-1208/patch_tu_cached.py). gl_cached=0: not */
		if (strstr(arguments, "gl_cached=0") == NULL) {
			setenv("TU_CACHED_MAP", "1", 0);
		}
		/* Turnip's flags as the window server has them (HakiosMetalCA.m: boot-arg tu_debug=sysmem,nocb) */
		if ((at = strstr(arguments, "tu_debug=")) != NULL && (at == arguments || at[-1] == ' ')) {
			char flags[64];
			size_t n = strcspn(at + 9, " ");

			snprintf(flags, sizeof(flags), "%.*s", (int)(n < sizeof(flags) ? n : sizeof(flags) - 1), at + 9);
			setenv("TU_DEBUG", flags, 0);
		}
		if (console >= 0) {             /* Mesa says why zink failed on stderr, which in an app goes nowhere */
			dup2(console, 2);
			close(console);
		}
	}
	if (class == Nil) {
		say("this program has no EAGLContext (OpenGLES.framework not loaded): nothing done\n");
		return;
	}
	if (strstr(arguments, "gl_dump=1") != NULL) {
		dump_opengles(class);           /* (before anything is replaced: Apple's own implementations) */
	}
	{
		Method set = class_getClassMethod(class, sel_registerName("setCurrentContext:"));

		if (set != NULL) {
			apple_setCurrentContext = (BOOL (*)(id, SEL, id))method_setImplementation(set, (IMP)my_setCurrentContext);
		}
	}
	for (unsigned i = 0; i < sizeof(methods) / sizeof(methods[0]); i++) {
		SEL selector = sel_registerName(methods[i].name);
		Method method = class_getInstanceMethod(class, selector);

		if (method == NULL) {
			say("EAGLContext has no -%s\n", methods[i].name);
			continue;
		}
		if (method == class_getInstanceMethod(class_getSuperclass(class), selector)) {
			class_addMethod(class, selector, methods[i].ours, method_getTypeEncoding(method));
		} else {
			method_setImplementation(method, methods[i].ours);
		}
		replaced++;
	}
	say("%u of %zu methods of EAGLContext are ours; OpenGL ES by %s (%s), at %d/10 of the layers' points\n", replaced,
	    sizeof(methods) / sizeof(methods[0]), hakios_gl_library(),
	    getenv("GALLIUM_DRIVER") ? getenv("GALLIUM_DRIVER") : "softpipe", gl_scale);
}
