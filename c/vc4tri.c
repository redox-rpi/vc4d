/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * vc4tri: the triangle of v3d21client, drawn the way Mesa's vc4 driver
 * talks to the GPU: open(), ioctl() and mmap() on the DRM render node with
 * Linux's request numbers and structs (include/uapi/drm/vc4_drm.h). On
 * Redox, relibc turns each ioctl() into a call on v3d21d's /scheme/v3d
 * (redox-rpi/redox-rpi#1104). No libdrm and no Redox-specific call here.
 *
 *   vc4tri [--device PATH] [--width W] [--height H] [--loops N] [--check-only]
 *
 * It draws the triangle, checks the pixels (unless --check-only, which
 * QEMU needs: there v3d21d checks jobs but has no V3D to run them), then
 * makes calls that must be refused and checks their errno. The last line
 * is "vc4tri: PASS: all" or "vc4tri: FAIL: ..."; the exit code is 0 only
 * after PASS.
 */

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "vc4tri_shaders.h"

/* include/uapi/drm/drm.h and vc4_drm.h */
struct drm_gem_close {
	uint32_t handle;
	uint32_t pad;
};

struct drm_vc4_submit_rcl_surface {
	uint32_t hindex;
	uint32_t offset;
	uint16_t bits;
	uint16_t flags;
};

struct drm_vc4_submit_cl {
	uint64_t bin_cl;
	uint64_t shader_rec;
	uint64_t uniforms;
	uint64_t bo_handles;
	uint32_t bin_cl_size;
	uint32_t shader_rec_size;
	uint32_t shader_rec_count;
	uint32_t uniforms_size;
	uint32_t bo_handle_count;
	uint16_t width;
	uint16_t height;
	uint8_t min_x_tile;
	uint8_t min_y_tile;
	uint8_t max_x_tile;
	uint8_t max_y_tile;
	struct drm_vc4_submit_rcl_surface color_read;
	struct drm_vc4_submit_rcl_surface color_write;
	struct drm_vc4_submit_rcl_surface zs_read;
	struct drm_vc4_submit_rcl_surface zs_write;
	struct drm_vc4_submit_rcl_surface msaa_color_write;
	struct drm_vc4_submit_rcl_surface msaa_zs_write;
	uint32_t clear_color[2];
	uint32_t clear_z;
	uint8_t clear_s;
	uint8_t pad[3];
	uint32_t flags;
	uint64_t seqno;
	uint32_t perfmonid;
	uint32_t in_sync;
	uint32_t out_sync;
	uint32_t pad2;
};

struct drm_vc4_wait_seqno {
	uint64_t seqno;
	uint64_t timeout_ns;
};

struct drm_vc4_wait_bo {
	uint32_t handle;
	uint32_t pad;
	uint64_t timeout_ns;
};

struct drm_vc4_create_bo {
	uint32_t size;
	uint32_t flags;
	uint32_t handle;
	uint32_t pad;
};

struct drm_vc4_mmap_bo {
	uint32_t handle;
	uint32_t flags;
	uint64_t offset;
};

struct drm_vc4_create_shader_bo {
	uint32_t size;
	uint32_t flags;
	uint64_t data;
	uint32_t handle;
	uint32_t pad;
};

struct drm_vc4_get_param {
	uint32_t param;
	uint32_t pad;
	uint64_t value;
};

_Static_assert(sizeof(struct drm_vc4_submit_cl) == 176, "drm_vc4_submit_cl");
_Static_assert(sizeof(struct drm_vc4_create_shader_bo) == 24, "drm_vc4_create_shader_bo");

/* asm-generic/ioctl.h: direction in bits 30-31 (1 write, 2 read), size in
 * 16-29, type in 8-15, number in 0-7. */
#define IOC(dir, nr, size) (((unsigned long)(dir) << 30) | ((unsigned long)(size) << 16) | ('d' << 8) | (nr))
#define DRM_IOW(nr, type) IOC(1, nr, sizeof(type))
#define DRM_IOWR(nr, type) IOC(3, nr, sizeof(type))

#define DRM_COMMAND_BASE 0x40
#define DRM_IOCTL_GEM_CLOSE DRM_IOW(0x09, struct drm_gem_close)
#define DRM_IOCTL_VC4_SUBMIT_CL DRM_IOWR(DRM_COMMAND_BASE + 0x00, struct drm_vc4_submit_cl)
#define DRM_IOCTL_VC4_WAIT_SEQNO DRM_IOWR(DRM_COMMAND_BASE + 0x01, struct drm_vc4_wait_seqno)
#define DRM_IOCTL_VC4_WAIT_BO DRM_IOWR(DRM_COMMAND_BASE + 0x02, struct drm_vc4_wait_bo)
#define DRM_IOCTL_VC4_CREATE_BO DRM_IOWR(DRM_COMMAND_BASE + 0x03, struct drm_vc4_create_bo)
#define DRM_IOCTL_VC4_MMAP_BO DRM_IOWR(DRM_COMMAND_BASE + 0x04, struct drm_vc4_mmap_bo)
#define DRM_IOCTL_VC4_CREATE_SHADER_BO DRM_IOWR(DRM_COMMAND_BASE + 0x05, struct drm_vc4_create_shader_bo)
#define DRM_IOCTL_VC4_GET_HANG_STATE_NR (DRM_COMMAND_BASE + 0x06)
#define DRM_IOCTL_VC4_GET_PARAM DRM_IOWR(DRM_COMMAND_BASE + 0x07, struct drm_vc4_get_param)

#define DRM_VC4_PARAM_V3D_IDENT0 0
#define DRM_VC4_PARAM_SUPPORTS_MADVISE 7
#define VC4_SUBMIT_CL_USE_CLEAR_COLOR (1 << 0)
#define VC4_RENDER_CONFIG_FORMAT_RGBA8888 (1 << 2)

/* vc4_packet.h */
enum {
	FLUSH = 4,
	START_TILE_BINNING = 6,
	INCREMENT_SEMAPHORE = 7,
	INDEXED_PRIMITIVE_LIST = 32,
	PRIMITIVE_LIST_FORMAT = 56,
	GL_SHADER_STATE = 64,
	CONFIGURATION_BITS = 96,
	CLIP_WINDOW = 102,
	VIEWPORT_OFFSET = 103,
	CLIPPER_XY_SCALING = 105,
	CLIPPER_Z_SCALING = 106,
	TILE_BINNING_MODE_CONFIG = 112,
	GEM_HANDLES = 254,
};

#define CLEAR 0xff202020u
#define TRIANGLE 0xff00ff00u
#define TILE 64

/* The job's handle list: 0 fragment shader, 1 indices, 2 vertices,
 * 3 vertex shader, 4 coordinate shader, 5 render target. */
enum { H_FS, H_IB, H_VB, H_VS, H_CS, H_FB, HANDLES };

/* The GL shader record stream (handle indices of fs, vs, cs and the two
 * attribute arrays, then the packed record) and the fragment shader's one
 * uniform. Both are const and so in read-only memory: relibc must send
 * them without writing them back. */
static const uint8_t shader_rec[] = {
	/* relocations: fs, vs, cs, attribute 0 and 1 */
	0, 0, 0, 0, 3, 0, 0, 0, 4, 0, 0, 0, 2, 0, 0, 0, 2, 0, 0, 0,
	/* flags single thread | clipped, 1 fs uniform, 0 varyings, code and
	 * uniform addresses (the daemon's) */
	5, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	/* vs: 0 uniforms, attribute 1 (12 bytes) */
	0, 0, 2, 12, 0, 0, 0, 0, 0, 0, 0, 0,
	/* cs: 0 uniforms, attributes 0 and 1 (28 bytes) */
	0, 0, 3, 28, 0, 0, 0, 0, 0, 0, 0, 0,
	/* attribute 0: offset 0, 16 bytes, stride 28, VPM offsets 0 0 */
	0, 0, 0, 0, 15, 28, 0, 0,
	/* attribute 1: offset 16, 12 bytes, stride 28, VPM offsets 0 16 */
	16, 0, 0, 0, 11, 28, 0, 16,
};
static const uint32_t uniforms[] = {TRIANGLE};

static int dev = -1;
static int failed;

static void say(const char *line) { printf("vc4tri: %s\n", line); fflush(stdout); }

static void fail(const char *what)
{
	printf("vc4tri: FAIL: %s\n", what);
	fflush(stdout);
	failed = 1;
}

/* ioctl() that gives the errno, 0 on success. */
static int call(unsigned long request, void *arg) { return ioctl(dev, request, arg) == 0 ? 0 : errno; }

struct cl {
	uint8_t b[256];
	unsigned n;
};
static void u8(struct cl *c, uint8_t v) { c->b[c->n++] = v; }
static void u16(struct cl *c, uint16_t v) { u8(c, v); u8(c, v >> 8); }
static void u32(struct cl *c, uint32_t v) { u16(c, v); u16(c, v >> 16); }
static void f32(struct cl *c, float v) { uint32_t u; memcpy(&u, &v, 4); u32(c, u); }
static uint32_t fbits(float v) { uint32_t u; memcpy(&u, &v, 4); return u; }

/* The bin control list of cl.rs's gl_triangle_bcl() with Linux's list end
 * (INCREMENT_SEMAPHORE, FLUSH), as Mesa's vc4 hands it over. */
static void bin_cl(struct cl *c, unsigned w, unsigned h)
{
	c->n = 0;
	u8(c, TILE_BINNING_MODE_CONFIG); u32(c, 0); u32(c, 0); u32(c, 0);
	u8(c, (w + TILE - 1) / TILE); u8(c, (h + TILE - 1) / TILE); u8(c, 0);
	u8(c, START_TILE_BINNING);
	u8(c, PRIMITIVE_LIST_FORMAT); u8(c, 0x32);
	u8(c, CLIP_WINDOW); u16(c, 0); u16(c, 0); u16(c, w); u16(c, h);
	u8(c, CONFIGURATION_BITS); u8(c, 0x03); u8(c, 0x00); u8(c, 0x02);
	u8(c, VIEWPORT_OFFSET); u16(c, w * 8); u16(c, h * 8);
	u8(c, CLIPPER_XY_SCALING); f32(c, w * 8.0f); f32(c, -(float)h * 8.0f);
	u8(c, CLIPPER_Z_SCALING); f32(c, 0.5f); f32(c, 0.5f);
	u8(c, GL_SHADER_STATE); u32(c, 2);
	u8(c, GEM_HANDLES); u32(c, H_IB); u32(c, 0);
	u8(c, INDEXED_PRIMITIVE_LIST); u8(c, 0x04); u32(c, 3); u32(c, 0); u32(c, 2);
	u8(c, INCREMENT_SEMAPHORE);
	u8(c, FLUSH);
}

/* cl.rs's gl_vertex(): clip coordinates, then the 12.4 screen position
 * relative to the centre, Zs and 1/Wc. */
static void vertex(uint32_t *v, unsigned w, unsigned h, unsigned x, unsigned y)
{
	uint16_t xs = (uint16_t)(int16_t)(((int)x - (int)(w / 2)) * 16);
	uint16_t ys = (uint16_t)(int16_t)(((int)y - (int)(h / 2)) * 16);
	v[0] = fbits(2.0f * x / w - 1.0f);
	v[1] = fbits(1.0f - 2.0f * y / h);
	v[2] = fbits(0.0f);
	v[3] = fbits(1.0f);
	v[4] = xs | (uint32_t)ys << 16;
	v[5] = fbits(0.5f);
	v[6] = fbits(1.0f);
}

static int create_bo(uint32_t size, uint32_t *handle)
{
	struct drm_vc4_create_bo a = {.size = size};
	int e = call(DRM_IOCTL_VC4_CREATE_BO, &a);
	*handle = a.handle;
	return e;
}

static int create_shader_bo(const void *code, uint32_t size, uint32_t *handle)
{
	struct drm_vc4_create_shader_bo a = {.size = size, .data = (uintptr_t)code};
	int e = call(DRM_IOCTL_VC4_CREATE_SHADER_BO, &a);
	*handle = a.handle;
	return e;
}

static void *map_bo(uint32_t handle, size_t size)
{
	struct drm_vc4_mmap_bo a = {.handle = handle};
	if (call(DRM_IOCTL_VC4_MMAP_BO, &a))
		return NULL;
	void *p = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, dev, (off_t)a.offset);
	return p == MAP_FAILED ? NULL : p;
}

static int gem_close(uint32_t handle)
{
	struct drm_gem_close a = {.handle = handle};
	return call(DRM_IOCTL_GEM_CLOSE, &a);
}

struct scene {
	uint32_t handles[HANDLES];
	unsigned w, h;
	uint32_t *fb;
	size_t fb_len;
	struct cl bcl;
};

static int setup(struct scene *s, unsigned w, unsigned h)
{
	char line[200];
	int e;
	s->w = w;
	s->h = h;
	if ((e = create_shader_bo(vc4tri_fs, sizeof vc4tri_fs, &s->handles[H_FS])) ||
	    (e = create_shader_bo(vc4tri_vs, sizeof vc4tri_vs, &s->handles[H_VS])) ||
	    (e = create_shader_bo(vc4tri_cs, sizeof vc4tri_cs, &s->handles[H_CS]))) {
		snprintf(line, sizeof line, "CREATE_SHADER_BO: %s", strerror(e));
		fail(line);
		return -1;
	}
	uint32_t verts[3 * 7];
	vertex(verts, w, h, w / 2, h / 8);
	vertex(verts + 7, w, h, w / 8, h * 7 / 8);
	vertex(verts + 14, w, h, w * 7 / 8, h * 7 / 8);
	s->fb_len = (size_t)w * h * 4;
	if ((e = create_bo(4, &s->handles[H_IB])) || (e = create_bo(sizeof verts, &s->handles[H_VB])) ||
	    (e = create_bo(s->fb_len, &s->handles[H_FB]))) {
		snprintf(line, sizeof line, "CREATE_BO: %s", strerror(e));
		fail(line);
		return -1;
	}
	uint8_t *ib = map_bo(s->handles[H_IB], 4);
	uint32_t *vb = map_bo(s->handles[H_VB], sizeof verts);
	s->fb = map_bo(s->handles[H_FB], s->fb_len);
	if (!ib || !vb || !s->fb) {
		snprintf(line, sizeof line, "MMAP_BO or mmap: %s", strerror(errno));
		fail(line);
		return -1;
	}
	ib[0] = 0;
	ib[1] = 1;
	ib[2] = 2;
	memcpy(vb, verts, sizeof verts);
	munmap(ib, 4);
	munmap(vb, sizeof verts);
	bin_cl(&s->bcl, w, h);
	return 0;
}

static struct drm_vc4_submit_cl job(struct scene *s, uint32_t *handles)
{
	struct drm_vc4_submit_cl a = {
		.bin_cl = (uintptr_t)s->bcl.b,
		.bin_cl_size = s->bcl.n,
		.shader_rec = (uintptr_t)shader_rec,
		.shader_rec_size = sizeof shader_rec,
		.shader_rec_count = 1,
		.uniforms = (uintptr_t)uniforms,
		.uniforms_size = sizeof uniforms,
		.bo_handles = (uintptr_t)handles,
		.bo_handle_count = HANDLES,
		.width = s->w,
		.height = s->h,
		.max_x_tile = (s->w + TILE - 1) / TILE - 1,
		.max_y_tile = (s->h + TILE - 1) / TILE - 1,
		.color_read = {.hindex = ~0u},
		.color_write = {.hindex = H_FB, .bits = VC4_RENDER_CONFIG_FORMAT_RGBA8888},
		.zs_read = {.hindex = ~0u},
		.zs_write = {.hindex = ~0u},
		.msaa_color_write = {.hindex = ~0u},
		.msaa_zs_write = {.hindex = ~0u},
		.clear_color = {CLEAR, CLEAR},
		.flags = VC4_SUBMIT_CL_USE_CLEAR_COLOR,
	};
	return a;
}

static void draw(struct scene *s, int check_only)
{
	char line[256];
	unsigned w = s->w, h = s->h;
	for (size_t i = 0; i < s->fb_len / 4; i++)
		s->fb[i] = 0xdeadbeef;
	struct drm_vc4_submit_cl a = job(s, s->handles);
	int e = call(DRM_IOCTL_VC4_SUBMIT_CL, &a);
	if (e) {
		snprintf(line, sizeof line, "SUBMIT_CL: %s", strerror(e));
		fail(line);
		return;
	}
	struct drm_vc4_wait_seqno ws = {.seqno = a.seqno, .timeout_ns = ~0ull};
	struct drm_vc4_wait_bo wb = {.handle = s->handles[H_FB], .timeout_ns = ~0ull};
	if ((e = call(DRM_IOCTL_VC4_WAIT_SEQNO, &ws)) || (e = call(DRM_IOCTL_VC4_WAIT_BO, &wb))) {
		snprintf(line, sizeof line, "job %llu: WAIT_SEQNO or WAIT_BO: %s", (unsigned long long)a.seqno, strerror(e));
		fail(line);
		return;
	}
	if (check_only) {
		snprintf(line, sizeof line, "job %llu accepted (check only, picture not checked)", (unsigned long long)a.seqno);
		say(line);
		return;
	}
	unsigned long long tri = 0, clear = 0, other = 0;
	for (size_t i = 0; i < (size_t)w * h; i++) {
		if (s->fb[i] == TRIANGLE)
			tri++;
		else if (s->fb[i] == CLEAR)
			clear++;
		else
			other++;
	}
	unsigned long long area = (unsigned long long)(w * 3 / 4) * (h * 3 / 4) / 2;
	unsigned long long diff = tri > area ? tri - area : area - tri;
	int ok = diff * 50 <= area && other == 0 && s->fb[(h * 5 / 8) * w + w / 2] == TRIANGLE && s->fb[w + 1] == CLEAR &&
		 s->fb[w + w - 2] == CLEAR;
	snprintf(line, sizeof line, "%s: job %llu, %ux%u: %llu triangle pixels (area %llu), %llu clear, %llu other",
		 ok ? "PASS" : "FAIL", (unsigned long long)a.seqno, w, h, tri, area, clear, other);
	say(line);
	if (!ok)
		failed = 1;
}

static void refused(const char *what, int got, int want)
{
	char line[256];
	snprintf(line, sizeof line, "%s: refused %s: %s (%s)", got == want ? "PASS" : "FAIL", what,
		 got ? strerror(got) : "accepted", got == want ? "as it should" : strerror(want));
	say(line);
	if (got != want)
		failed = 1;
}

static void refusals(struct scene *s)
{
	uint32_t handle;
	struct drm_vc4_mmap_bo m = {.handle = 9999};
	struct drm_vc4_get_param p = {.param = 99};
	struct drm_vc4_create_bo b = {.size = 0};
	static const uint64_t no_end[2] = {0x100009e7009e7000ull, 0x100009e7009e7000ull};
	refused("GEM_CLOSE of a handle that is not ours", gem_close(9999), ENOENT);
	refused("MMAP_BO of a handle that is not ours", call(DRM_IOCTL_VC4_MMAP_BO, &m), ENOENT);
	refused("CREATE_BO of 0 bytes", call(DRM_IOCTL_VC4_CREATE_BO, &b), EINVAL);
	refused("GET_PARAM 99", call(DRM_IOCTL_VC4_GET_PARAM, &p), EINVAL);
	refused("CREATE_SHADER_BO without a program end", create_shader_bo(no_end, sizeof no_end, &handle), EINVAL);

	uint32_t bad[HANDLES];
	memcpy(bad, s->handles, sizeof bad);
	bad[H_FB] = 9999;
	struct drm_vc4_submit_cl a = job(s, bad);
	refused("SUBMIT_CL with a handle that is not ours", call(DRM_IOCTL_VC4_SUBMIT_CL, &a), ENOENT);
	a = job(s, s->handles);
	a.bin_cl_size -= 2; /* without INCREMENT_SEMAPHORE and FLUSH */
	refused("SUBMIT_CL whose bin list does not end with a flush", call(DRM_IOCTL_VC4_SUBMIT_CL, &a), EINVAL);
	a = job(s, s->handles);
	a.color_write.hindex = H_FS;
	refused("SUBMIT_CL that renders into a shader BO", call(DRM_IOCTL_VC4_SUBMIT_CL, &a), EINVAL);

	/* relibc's side: a request it does not know, and one whose size is
	 * not the struct's. */
	struct drm_vc4_get_param hang = {0};
	refused("GET_HANG_STATE (not passed on)", call(IOC(3, DRM_IOCTL_VC4_GET_HANG_STATE_NR, sizeof hang), &hang), EINVAL);
	refused("CREATE_BO with an 8-byte struct", call(IOC(3, DRM_COMMAND_BASE + 0x03, 8), &b), EINVAL);
}

int main(int argc, char **argv)
{
	const char *path = "/dev/dri/renderD128";
	unsigned w = 256, h = 256, loops = 1;
	int check_only = 0;
	char line[256];
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--check-only"))
			check_only = 1;
		else if (i + 1 < argc && !strcmp(argv[i], "--device"))
			path = argv[++i];
		else if (i + 1 < argc && !strcmp(argv[i], "--width"))
			w = strtoul(argv[++i], NULL, 0);
		else if (i + 1 < argc && !strcmp(argv[i], "--height"))
			h = strtoul(argv[++i], NULL, 0);
		else if (i + 1 < argc && !strcmp(argv[i], "--loops"))
			loops = strtoul(argv[++i], NULL, 0);
		else {
			fprintf(stderr, "usage: vc4tri [--device PATH] [--width W] [--height H] [--loops N] [--check-only]\n");
			return 2;
		}
	}
	if (w < 16 || h < 16 || w > 2048 || h > 2048 || w % 16 || h % 16) {
		fprintf(stderr, "vc4tri: width and height must be multiples of 16 from 16 to 2048\n");
		return 2;
	}
	dev = open(path, O_RDWR | O_CLOEXEC);
	if (dev < 0) {
		snprintf(line, sizeof line, "FAIL: open %s: %s", path, strerror(errno));
		say(line);
		return 1;
	}
	struct drm_vc4_get_param p = {.param = DRM_VC4_PARAM_V3D_IDENT0};
	struct drm_vc4_get_param madv = {.param = DRM_VC4_PARAM_SUPPORTS_MADVISE};
	int e = call(DRM_IOCTL_VC4_GET_PARAM, &p);
	if (e || call(DRM_IOCTL_VC4_GET_PARAM, &madv)) {
		snprintf(line, sizeof line, "FAIL: GET_PARAM on %s: %s", path, strerror(e ? e : errno));
		say(line);
		return 1;
	}
	snprintf(line, sizeof line, "%s: V3D_IDENT0 0x%08llx, madvise %llu", path, (unsigned long long)p.value,
		 (unsigned long long)madv.value);
	say(line);
	if (p.value == 0 && !check_only) {
		say("FAIL: V3D_IDENT0 0: the daemon has no V3D (use --check-only in QEMU)");
		return 1;
	}
	struct scene s;
	if (setup(&s, w, h) == 0) {
		for (unsigned i = 0; i < loops; i++)
			draw(&s, check_only);
		refusals(&s);
		/* The triangle still draws after the refused calls. */
		draw(&s, check_only);
		munmap(s.fb, s.fb_len);
		for (int i = 0; i < HANDLES; i++) {
			if ((e = gem_close(s.handles[i]))) {
				snprintf(line, sizeof line, "GEM_CLOSE %u: %s", s.handles[i], strerror(e));
				fail(line);
			}
		}
	}
	close(dev);
	say(failed ? "FAIL: see above" : "PASS: all");
	return failed;
}
