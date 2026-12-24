/* Live OX05B1S frames through rkisp-vir0, about 2 fps, two eyes. */
#define _GNU_SOURCE
#include <sched.h>
#include <stdarg.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <sys/time.h>
#include <unistd.h>

#define W 2592
#define H 1944
#define STRIDE 3328
#define RAW_SIZE (STRIDE * H)
static int out_w = W;
static int out_h = H;
static int out_scale = 1;

static int scale_for(int fps)
{
	FILE *f = fopen("/tmp/ox-scale", "r");
	int s = 0;

	if (f) {
		if (fscanf(f, "%d", &s) != 1)
			s = 0;
		fclose(f);
	}
	if (s == 1 || s == 2 || s == 4)
		return s;
	if (fps >= 20)
		return 2;
	return 1;
}

static int ioc(int dir, int nr, int size)
{
	return (dir << 30) | (size << 16) | ('V' << 8) | nr;
}

static const int REQ = 0, QBUF = 0, QUERY = 0, ON = 0, OFF = 0;

static int xioctl(int fd, unsigned long request, void *arg)
{
	int r;

	do {
		r = ioctl(fd, request, arg);
	} while (r < 0 && errno == EINTR);
	return r;
}

static void pack_q(unsigned char *b, unsigned char *plane, int index, int typ,
		   int used, int length)
{
	uint32_t u;
	uint64_t p;

	memset(b, 0, 88);
	memset(plane, 0, 64);
	u = index;
	memcpy(b + 0, &u, 4);
	u = typ;
	memcpy(b + 4, &u, 4);
	u = used;
	memcpy(b + 8, &u, 4);
	u = 1;
	memcpy(b + 60, &u, 4);
	p = (uint64_t)(uintptr_t)plane;
	memcpy(b + 64, &p, 8);
	u = 1;
	memcpy(b + 72, &u, 4);
	if (used || length) {
		u = used;
		memcpy(plane + 0, &u, 4);
		u = length;
		memcpy(plane + 4, &u, 4);
	}
}

static int query_map(int fd, int typ, int index, void **map, uint32_t *len)
{
	unsigned char b[88], plane[64];
	uint32_t length, offset;

	pack_q(b, plane, index, typ, 0, 0);
	if (xioctl(fd, (unsigned)ioc(3, 9, 88), b) < 0)
		return -1;
	memcpy(&length, plane + 4, 4);
	memcpy(&offset, plane + 8, 4);
	*len = length;
	*map = mmap(NULL, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, offset);
	return *map == MAP_FAILED ? -1 : 0;
}

static int reqbufs(int fd, int typ, int count)
{
	unsigned char b[20];
	uint32_t u;

	memset(b, 0, sizeof b);
	u = count;
	memcpy(b + 0, &u, 4);
	u = typ;
	memcpy(b + 4, &u, 4);
	u = 1;
	memcpy(b + 8, &u, 4);
	return xioctl(fd, (unsigned)ioc(3, 8, 20), b);
}

static int stream(int fd, int typ, int on)
{
	uint32_t u = typ;

	return xioctl(fd, (unsigned)ioc(1, on ? 18 : 19, 4), &u);
}

static int shade(int v, int mul)
{
	int s;

	if (v < 64)
		return 0;
	s = (v - 64) * 2 * mul / 100;
	if (s > 255)
		s = 255;
	/* Lift the room. The lamps are already at the clip. */
	return s;
}

static uint8_t LUT_R[1024];
static uint8_t LUT_G[1024];
static uint8_t LUT_B[1024];
static uint8_t LUT_IR[1024];
static uint8_t SAT_Q[256];

static pthread_mutex_t lut_mu = PTHREAD_MUTEX_INITIALIZER;
static int lut_hdr = -1;

static int hdr_requested(void)
{
	FILE *f = fopen("/tmp/ox-hdr", "r");
	int on = 0;

	if (!f)
		return 0;
	if (fscanf(f, "%d", &on) != 1)
		on = 0;
	fclose(f);
	return on ? 1 : 0;
}

static uint8_t tone(int v, int mul, int hdr)
{
	int s;

	if (v < 72)
		return 0;
	/* Even row is R G B G. Odd row is G, then the infrared site. Black
	 * sits at 72: 64 from the sensor plus veiling glare from the lamps. */
	s = (v - 72) * mul / 64;
	if (hdr && s) {
		if (s < 176)
			s = s + ((176 - s) * 2) / 5;
		else
			s = 176 + (s - 176) / 3;
	} else if (s > 190) {
		/* Soft knee: paper keeps its texture under the lamps. */
		s = 190 + (s - 190) / 4;
	}
	if (s > 255)
		s = 255;
	return (uint8_t)s;
}

static void init_luts(int hdr)
{
	int v;

	for (v = 0; v < 1024; v++) {
		LUT_R[v] = tone(v, 54, hdr);
		LUT_G[v] = tone(v, 30, hdr);
		LUT_B[v] = tone(v, 55, hdr);
	}
	for (v = 0; v < 256; v++)
		SAT_Q[v] = v < 48 ? 16 + (28 - 16) * v / 48 : 28;
}

static void luts_sync(void)
{
	int on = hdr_requested();

	pthread_mutex_lock(&lut_mu);
	if (on != lut_hdr) {
		lut_hdr = on;
		init_luts(on);
	}
	pthread_mutex_unlock(&lut_mu);
}

static inline uint8_t clamp8(int v)
{
	if (v < 0)
		return 0;
	if (v > 255)
		return 255;
	return (uint8_t)v;
}

static void chroma(int r, int g, int b, int *rr, int *gg, int *bb)
{
	int lum = (r + 2 * g + b) >> 2;
	/* Saturate midtones x1.75; fade to neutral in the shadows, where the
	 * RGB-IR colour sites are mostly noise. */
	int s = SAT_Q[lum];

	*rr = clamp8(lum + (r - lum) * s / 16);
	*gg = clamp8(lum + (g - lum) * s / 16);
	*bb = clamp8(lum + (b - lum) * s / 16);
}

static inline uint8_t y8(int r, int g, int b)
{
	return clamp8((77 * r + 150 * g + 29 * b) >> 8);
}

static inline uint8_t u8(int r, int g, int b)
{
	return clamp8(128 + ((-43 * r - 85 * g + 128 * b) >> 8));
}

static inline uint8_t v8(int r, int g, int b)
{
	return clamp8(128 + ((128 * r - 107 * g - 21 * b) >> 8));
}

static void demosaic_range(const uint8_t *raw, uint8_t *yuyv, int y0, int y1)
{
	int y, x;

	for (y = y0; y < y1; y += 2) {
		const uint8_t *a = raw + (size_t)y * STRIDE;
		const uint8_t *b = raw + (size_t)(y + 1) * STRIDE;
		uint8_t *o0 = yuyv + (size_t)y * W * 2;
		uint8_t *o1 = yuyv + (size_t)(y + 1) * W * 2;

		for (x = 0; x < W; x += 4) {
			int g = x * 5 / 4;
			int p0 = a[g] | ((a[g + 1] & 3) << 8);
			int p1 = (a[g + 1] >> 2) | ((a[g + 2] & 15) << 6);
			int p2 = (a[g + 2] >> 4) | ((a[g + 3] & 63) << 4);
			int p3 = (a[g + 3] >> 6) | (a[g + 4] << 2);
			int q0 = b[g] | ((b[g + 1] & 3) << 8);
			int q1 = (b[g + 1] >> 2) | ((b[g + 2] & 15) << 6);
			int q2 = (b[g + 2] >> 4) | ((b[g + 3] & 63) << 4);
			int q3 = (b[g + 3] >> 6) | (b[g + 4] << 2);
			int yy, uu, vv;
			int pair;

			{
				int red = LUT_R[p0];
				int blue = LUT_B[p2];

				for (pair = 0; pair < 2; pair++) {
					int ge = LUT_G[pair ? p3 : p1];
					int go = LUT_G[pair ? q2 : q0];
					int off = (x + pair * 2) * 2;
					int r0, g0, b0, r1, g1, b1;

					chroma(red, ge, blue, &r0, &g0, &b0);
					chroma(red, go, blue, &r1, &g1, &b1);
					uu = u8(r0, g0, b0);
					vv = v8(r0, g0, b0);
					yy = y8(r0, g0, b0);
					o0[off] = yy;
					o0[off + 1] = uu;
					o0[off + 2] = yy;
					o0[off + 3] = vv;
					o1[off] = y8(r1, g1, b1);
					o1[off + 1] = uu;
					o1[off + 2] = o1[off];
					o1[off + 3] = vv;
				}
			}
		}
	}
}

struct dem_job {
	const uint8_t *raw;
	uint8_t *yuyv;
	int y0, y1;
};

static void tone_row(const uint8_t *a, uint8_t *o, int pairs);
static void full_tone_row(const uint8_t *a, uint8_t *o);

static void full_fast_range(const uint8_t *raw, uint8_t *yuyv, int y0, int y1)
{
	int y;

	if (y0 & 1)
		y0++;
	for (y = y0; y + 1 < y1; y += 2) {
		uint8_t *o = yuyv + (size_t)y * W * 2;

		full_tone_row(raw + (size_t)y * STRIDE, o);
		memcpy(o + W * 2, o, (size_t)W * 2);
	}
}

static void *dem_worker(void *arg)
{
	struct dem_job *job = arg;

	if (lut_hdr)
		demosaic_range(job->raw, job->yuyv, job->y0, job->y1);
	else
		full_fast_range(job->raw, job->yuyv, job->y0, job->y1);
	return NULL;
}

static int stage_dem, stage_isp, stage_jpg;

static void demosaic(const uint8_t *raw, uint8_t *yuyv)
{
	struct dem_job job[2];
	pthread_t th[2];
	struct timeval t0, t1;
	int i;

	gettimeofday(&t0, NULL);
	for (i = 0; i < 2; i++) {
		job[i].raw = raw;
		job[i].yuyv = yuyv;
		job[i].y0 = i * (H / 3);
		job[i].y1 = (i + 1) * (H / 3);
		if (job[i].y0 & 1)
			job[i].y0++;
		if (job[i].y1 & 1)
			job[i].y1++;
		pthread_create(&th[i], NULL, dem_worker, &job[i]);
	}
	if (lut_hdr)
		demosaic_range(raw, yuyv, job[1].y1, H);
	else
		full_fast_range(raw, yuyv, job[1].y1, H);
	for (i = 0; i < 2; i++)
		pthread_join(th[i], NULL);
	gettimeofday(&t1, NULL);
	stage_dem = (int)((t1.tv_sec - t0.tv_sec) * 1000 + (t1.tv_usec - t0.tv_usec) / 1000);
}

static int pix_at(const uint8_t *row, int x)
{
	int g = (x >> 2) * 5;

	switch (x & 3) {
	case 0:
		return row[g] | ((row[g + 1] & 3) << 8);
	case 1:
		return (row[g + 1] >> 2) | ((row[g + 2] & 15) << 6);
	case 2:
		return (row[g + 2] >> 4) | ((row[g + 3] & 63) << 4);
	default:
		return (row[g + 3] >> 6) | (row[g + 4] << 2);
	}
}

static void put_pair(uint8_t *o, int r, int g, int b, int r2, int g2, int b2)
{
	int r0, g0, b0, r1, g1, b1;

	chroma(r, g, b, &r0, &g0, &b0);
	chroma(r2, g2, b2, &r1, &g1, &b1);
	o[0] = y8(r0, g0, b0);
	o[1] = u8(r0, g0, b0);
	o[2] = y8(r1, g1, b1);
	o[3] = v8(r1, g1, b1);
}

/* Same, but the two pixels share one chroma evaluation. The pair already
 * shares red and blue; only the greens differ. */
static void put_pair_sh(uint8_t *o, int r, int g, int b, int g2)
{
	int lum = (r + g + g2 + b) >> 2;
	int s = SAT_Q[lum];
	int r0 = clamp8(lum + (r - lum) * s / 16);
	int b0 = clamp8(lum + (b - lum) * s / 16);
	int g0 = clamp8(lum + (g - lum) * s / 16);
	int g1 = clamp8(lum + (g2 - lum) * s / 16);

	o[0] = y8(r0, g0, b0);
	o[1] = u8(r0, g0, b0);
	o[2] = y8(r0, g1, b0);
	o[3] = v8(r0, g1, b0);
}

/* One scale-2 output row, no table lookups: the tone curve, saturation ramp
 * and YUYV conversion are all plain arithmetic so the compiler can vectorize
 * the pixel loop. Muls must match init_luts (54/30/55, black 72). Even rows
 * only: red and blue never came from the odd rows, and the page downscales
 * again, which restores the odd-row green average. */
static void tone_row(const uint8_t *a, uint8_t *o, int pairs)
{
	uint16_t rv[1296], bv[1296], g0v[1296], g1v[1296];
	int i, g;

	if (pairs > 1296)
		pairs = 1296;
	for (i = 0, g = 0; i < pairs; i++, g += 5) {
		rv[i] = a[g] | ((a[g + 1] & 3) << 8);
		g0v[i] = (a[g + 1] >> 2) | ((a[g + 2] & 15) << 6);
		bv[i] = (a[g + 2] >> 4) | ((a[g + 3] & 63) << 4);
		g1v[i] = (a[g + 3] >> 6) | (a[g + 4] << 2);
	}
	for (i = 0; i < pairs; i++) {
		int r = (rv[i] - 72) * 54 >> 6;
		int b = (bv[i] - 72) * 55 >> 6;
		int ga = (g0v[i] - 72) * 30 >> 6;
		int gb = (g1v[i] - 72) * 30 >> 6;
		int gm, lum, s, rr, bb, y0, y1, uu, vv;

		r = r < 0 ? 0 : r;
		b = b < 0 ? 0 : b;
		ga = ga < 0 ? 0 : ga;
		gb = gb < 0 ? 0 : gb;
		r = r < 190 + ((r - 190) >> 2) ? r : 190 + ((r - 190) >> 2);
		b = b < 190 + ((b - 190) >> 2) ? b : 190 + ((b - 190) >> 2);
		ga = ga < 190 + ((ga - 190) >> 2) ? ga : 190 + ((ga - 190) >> 2);
		gb = gb < 190 + ((gb - 190) >> 2) ? gb : 190 + ((gb - 190) >> 2);
		r = r > 255 ? 255 : r;
		b = b > 255 ? 255 : b;
		ga = ga > 255 ? 255 : ga;
		gb = gb > 255 ? 255 : gb;
		gm = (ga + gb) >> 1;
		lum = (r + 2 * gm + b) >> 2;
		s = 16 + (lum >> 2);
		s = s > 28 ? 28 : s;
		rr = lum + (r - lum) * s / 16;
		bb = lum + (b - lum) * s / 16;
		ga = lum + (ga - lum) * s / 16;
		gb = lum + (gb - lum) * s / 16;
		rr = rr < 0 ? 0 : rr > 255 ? 255 : rr;
		bb = bb < 0 ? 0 : bb > 255 ? 255 : bb;
		ga = ga < 0 ? 0 : ga > 255 ? 255 : ga;
		gb = gb < 0 ? 0 : gb > 255 ? 255 : gb;
		gm = (ga + gb) >> 1;

		y0 = (77 * rr + 150 * ga + 29 * bb) >> 8;
		y1 = (77 * rr + 150 * gb + 29 * bb) >> 8;
		uu = 128 + ((-43 * rr - 85 * gm + 128 * bb) >> 8);
		vv = 128 + ((128 * rr - 107 * gm - 21 * bb) >> 8);
		o[0] = y0 < 0 ? 0 : y0 > 255 ? 255 : y0;
		o[2] = y1 < 0 ? 0 : y1 > 255 ? 255 : y1;
		o[1] = uu < 0 ? 0 : uu > 255 ? 255 : uu;
		o[3] = vv < 0 ? 0 : vv > 255 ? 255 : vv;
		o += 4;
	}
}

/* Full-width row. tone_row halves the width, so the full frame cannot use it.
 * Even row is R G B G. Each group of four sensor pixels becomes four YUYV pixels. */
static void full_tone_row(const uint8_t *a, uint8_t *o)
{
	uint16_t rv[648], bv[648], g0v[648], g1v[648];
	int i, g;

	for (i = 0, g = 0; i < 648; i++, g += 5) {
		rv[i] = a[g] | ((a[g + 1] & 3) << 8);
		g0v[i] = (a[g + 1] >> 2) | ((a[g + 2] & 15) << 6);
		bv[i] = (a[g + 2] >> 4) | ((a[g + 3] & 63) << 4);
		g1v[i] = (a[g + 3] >> 6) | (a[g + 4] << 2);
	}
	for (i = 0; i < 648; i++) {
		int r = (rv[i] - 72) * 54 >> 6;
		int b = (bv[i] - 72) * 55 >> 6;
		int ga = (g0v[i] - 72) * 30 >> 6;
		int gb = (g1v[i] - 72) * 30 >> 6;
		int gm, lum, s, rr, bb, y0, y1, uu, vv;

		r = r < 0 ? 0 : r;
		b = b < 0 ? 0 : b;
		ga = ga < 0 ? 0 : ga;
		gb = gb < 0 ? 0 : gb;
		r = r < 190 + ((r - 190) >> 2) ? r : 190 + ((r - 190) >> 2);
		b = b < 190 + ((b - 190) >> 2) ? b : 190 + ((b - 190) >> 2);
		ga = ga < 190 + ((ga - 190) >> 2) ? ga : 190 + ((ga - 190) >> 2);
		gb = gb < 190 + ((gb - 190) >> 2) ? gb : 190 + ((gb - 190) >> 2);
		r = r > 255 ? 255 : r;
		b = b > 255 ? 255 : b;
		ga = ga > 255 ? 255 : ga;
		gb = gb > 255 ? 255 : gb;
		gm = (ga + gb) >> 1;
		lum = (r + 2 * gm + b) >> 2;
		s = 16 + (lum >> 2);
		s = s > 28 ? 28 : s;
		rr = lum + (r - lum) * s / 16;
		bb = lum + (b - lum) * s / 16;
		ga = lum + (ga - lum) * s / 16;
		gb = lum + (gb - lum) * s / 16;
		rr = rr < 0 ? 0 : rr > 255 ? 255 : rr;
		bb = bb < 0 ? 0 : bb > 255 ? 255 : bb;
		ga = ga < 0 ? 0 : ga > 255 ? 255 : ga;
		gb = gb < 0 ? 0 : gb > 255 ? 255 : gb;
		gm = (ga + gb) >> 1;

		y0 = (77 * rr + 150 * ga + 29 * bb) >> 8;
		y1 = (77 * rr + 150 * gb + 29 * bb) >> 8;
		uu = 128 + ((-43 * rr - 85 * gm + 128 * bb) >> 8);
		vv = 128 + ((128 * rr - 107 * gm - 21 * bb) >> 8);
		o[0] = y0 < 0 ? 0 : y0 > 255 ? 255 : y0;
		o[2] = y0 < 0 ? 0 : y0 > 255 ? 255 : y0;
		o[4] = y1 < 0 ? 0 : y1 > 255 ? 255 : y1;
		o[6] = y1 < 0 ? 0 : y1 > 255 ? 255 : y1;
		o[1] = uu < 0 ? 0 : uu > 255 ? 255 : uu;
		o[5] = uu < 0 ? 0 : uu > 255 ? 255 : uu;
		o[3] = vv < 0 ? 0 : vv > 255 ? 255 : vv;
		o[7] = vv < 0 ? 0 : vv > 255 ? 255 : vv;
		o += 8;
	}
}

static int tone8(int v, int mul)
{
	int s = (v - 72) * mul >> 6;

	if (s < 0)
		return 0;
	if (s > 190)
		s = 190 + ((s - 190) >> 2);
	return s > 255 ? 255 : s;
}

static void scale4_row(const uint8_t *a, uint8_t *o, int pairs)
{
	int i;

	for (i = 0; i < pairs; i++) {
		const uint8_t *p = a + i * 10;
		const uint8_t *q = p + 5;
		int r0 = tone8(p[0] | ((p[1] & 3) << 8), 54);
		int g0 = tone8((p[1] >> 2) | ((p[2] & 15) << 6), 30);
		int b0 = tone8((p[2] >> 4) | ((p[3] & 63) << 4), 55);
		int r1 = tone8(q[0] | ((q[1] & 3) << 8), 54);
		int g1 = tone8((q[1] >> 2) | ((q[2] & 15) << 6), 30);
		int b1 = tone8((q[2] >> 4) | ((q[3] & 63) << 4), 55);
		int lum0 = (r0 + 2 * g0 + b0) >> 2;
		int lum1 = (r1 + 2 * g1 + b1) >> 2;
		int s0 = 16 + (lum0 >> 2);
		int s1 = 16 + (lum1 >> 2);
		int rr0, bb0, gg0, rr1, bb1, gg1, y0, y1, uu, vv;

		if (s0 > 28)
			s0 = 28;
		if (s1 > 28)
			s1 = 28;
		rr0 = lum0 + (r0 - lum0) * s0 / 16;
		gg0 = lum0 + (g0 - lum0) * s0 / 16;
		bb0 = lum0 + (b0 - lum0) * s0 / 16;
		rr1 = lum1 + (r1 - lum1) * s1 / 16;
		gg1 = lum1 + (g1 - lum1) * s1 / 16;
		bb1 = lum1 + (b1 - lum1) * s1 / 16;
		rr0 = rr0 < 0 ? 0 : rr0 > 255 ? 255 : rr0;
		gg0 = gg0 < 0 ? 0 : gg0 > 255 ? 255 : gg0;
		bb0 = bb0 < 0 ? 0 : bb0 > 255 ? 255 : bb0;
		rr1 = rr1 < 0 ? 0 : rr1 > 255 ? 255 : rr1;
		gg1 = gg1 < 0 ? 0 : gg1 > 255 ? 255 : gg1;
		bb1 = bb1 < 0 ? 0 : bb1 > 255 ? 255 : bb1;
		y0 = (77 * rr0 + 150 * gg0 + 29 * bb0) >> 8;
		y1 = (77 * rr1 + 150 * gg1 + 29 * bb1) >> 8;
		uu = 128 + ((-43 * rr0 - 85 * gg0 + 128 * bb0) >> 8);
		vv = 128 + ((128 * rr1 - 107 * gg1 - 21 * bb1) >> 8);
		o[0] = y0 < 0 ? 0 : y0 > 255 ? 255 : y0;
		o[2] = y1 < 0 ? 0 : y1 > 255 ? 255 : y1;
		o[1] = uu < 0 ? 0 : uu > 255 ? 255 : uu;
		o[3] = vv < 0 ? 0 : vv > 255 ? 255 : vv;
		o += 4;
	}
}

static void demosaic_scaled_range(const uint8_t *raw, uint8_t *yuyv, int y0, int y1)
{
	int y;
	int ow = out_w;

	if (out_scale == 2) {
		if (lut_hdr) {
			for (y = y0; y < y1; y++) {
				const uint8_t *a = raw + (size_t)(y * 2) * STRIDE;
				const uint8_t *b = a + STRIDE;
				uint8_t *o = yuyv + (size_t)y * ow * 2;
				int g;

				for (g = 0; g < ow / 2 * 5; g += 5) {
					int p0 = a[g] | ((a[g + 1] & 3) << 8);
					int p1 = (a[g + 1] >> 2) | ((a[g + 2] & 15) << 6);
					int p2 = (a[g + 2] >> 4) | ((a[g + 3] & 63) << 4);
					int p3 = (a[g + 3] >> 6) | (a[g + 4] << 2);
					int q0 = b[g] | ((b[g + 1] & 3) << 8);
					int q2 = (b[g + 2] >> 4) | ((b[g + 3] & 63) << 4);

					put_pair_sh(o, LUT_R[p0], (LUT_G[p1] + LUT_G[q0]) >> 1,
						    LUT_B[p2], (LUT_G[p3] + LUT_G[q2]) >> 1);
					o += 4;
				}
			}
			return;
		}
		for (y = y0; y < y1; y++)
			tone_row(raw + (size_t)(y * 2) * STRIDE,
				 yuyv + (size_t)y * ow * 2, ow / 2);
		return;
	}
	if (!lut_hdr) {
		for (y = y0; y < y1; y++)
			scale4_row(raw + (size_t)(y * 4) * STRIDE,
				   yuyv + (size_t)y * ow * 2, ow / 2);
		return;
	}
	for (y = y0; y < y1; y++) {
		const uint8_t *a = raw + (size_t)(y * 4) * STRIDE;
		const uint8_t *b = a + STRIDE;
		uint8_t *o = yuyv + (size_t)y * ow * 2;
		int x;

		for (x = 0; x < ow; x += 2) {
			int s0 = x * 4;
			int s1 = s0 + 4;

			put_pair(o,
				 LUT_R[pix_at(a, s0)], LUT_G[pix_at(a, s0 + 1)], LUT_B[pix_at(a, s0 + 2)],
				 LUT_R[pix_at(a, s1)], LUT_G[pix_at(a, s1 + 1)], LUT_B[pix_at(a, s1 + 2)]);
			o += 4;
		}
	}
}

struct dem_sc {
	const uint8_t *raw;
	uint8_t *yuyv;
	int y0, y1;
};

static void *dem_scaled_worker(void *arg)
{
	struct dem_sc *job = arg;

	demosaic_scaled_range(job->raw, job->yuyv, job->y0, job->y1);
	return NULL;
}

static void demosaic_scaled(const uint8_t *raw, uint8_t *yuyv)
{
	struct dem_sc job[2];
	pthread_t th;
	struct timeval t0, t1;
	int mid = out_h / 2;

	gettimeofday(&t0, NULL);
	job[0].raw = job[1].raw = raw;
	job[0].yuyv = job[1].yuyv = yuyv;
	job[0].y0 = 0;
	job[0].y1 = mid;
	job[1].y0 = mid;
	job[1].y1 = out_h;
	pthread_create(&th, NULL, dem_scaled_worker, &job[0]);
	demosaic_scaled_range(raw, yuyv, job[1].y0, job[1].y1);
	pthread_join(th, NULL);
	gettimeofday(&t1, NULL);
	stage_dem = (int)((t1.tv_sec - t0.tv_sec) * 1000 + (t1.tv_usec - t0.tv_usec) / 1000);
}

struct isp {
	int cap, raw, par;
	uint8_t *cmap, *rmap[2], *pmap;
	uint32_t clen, rlen, plen, poff;
	int started;
	int raw_i;
};

static int sh(const char *fmt, ...)
{
	char cmd[320];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(cmd, sizeof cmd, fmt, ap);
	va_end(ap);
	return system(cmd);
}

static int isp_open(struct isp *s, int media, const char *raw_dev,
		    const char *cap_dev, const char *par_dev)
{
	unsigned char b[88], plane[64];
	uint32_t u;

	if (sh("media-ctl -d /dev/media%d -l '\"rkisp_rawrd0_m\":0->\"rkisp-isp-subdev\":0[0]'", media) ||
	    sh("media-ctl -d /dev/media%d -l '\"rkisp_rawrd2_s\":0->\"rkisp-isp-subdev\":0[1]'", media) ||
	    sh("media-ctl -d /dev/media%d -V '\"rkisp-isp-subdev\":0[fmt:YUYV8_2X8/%dx%d crop:(0,0)/%dx%d]'",
	       media, out_w, out_h, out_w, out_h) ||
	    sh("media-ctl -d /dev/media%d -V '\"rkisp-isp-subdev\":2[fmt:YUYV8_2X8/%dx%d]'", media, out_w, out_h) ||
	    sh("v4l2-ctl -d %s --set-fmt-video-out=width=%d,height=%d,pixelformat=YUYV", raw_dev, out_w, out_h) ||
	    sh("v4l2-ctl -d %s --set-fmt-video=width=%d,height=%d,pixelformat=NV12", cap_dev, out_w, out_h) ||
	    sh("v4l2-ctl -d %s --set-selection=target=crop,left=0,top=0,width=%d,height=%d", cap_dev, out_w, out_h))
		return -1;
	s->cap = open(cap_dev, O_RDWR | O_NONBLOCK);
	s->raw = open(raw_dev, O_RDWR | O_NONBLOCK);
	s->par = open(par_dev, O_RDWR | O_NONBLOCK);
	if (s->cap < 0 || s->raw < 0 || s->par < 0)
		return -1;
	if (reqbufs(s->cap, 9, 2) || reqbufs(s->raw, 10, 2) || reqbufs(s->par, 14, 1))
		return -1;
	if (query_map(s->cap, 9, 0, (void **)&s->cmap, &s->clen))
		return -1;
	if (query_map(s->raw, 10, 0, (void **)&s->rmap[0], &s->rlen))
		return -1;
	if (query_map(s->raw, 10, 1, (void **)&s->rmap[1], &s->rlen))
		return -1;
	memset(b, 0, sizeof b);
	u = 14;
	memcpy(b + 4, &u, 4);
	u = 1;
	memcpy(b + 60, &u, 4);
	if (xioctl(s->par, (unsigned)ioc(3, 9, 88), b) < 0)
		return -1;
	memcpy(&s->plen, b + 72, 4);
	memcpy(&s->poff, b + 64, 4);
	s->pmap = mmap(NULL, s->plen, PROT_READ | PROT_WRITE, MAP_SHARED, s->par, s->poff);
	if (s->pmap == MAP_FAILED)
		return -1;
	memset(s->pmap, 0, s->plen);
	pack_q(b, plane, 0, 9, 0, 0);
	if (xioctl(s->cap, (unsigned)ioc(3, 15, 88), b) < 0)
		return -1;
	return 0;
}

struct mppenc {
	void *ctx;
	void *frame;
	void *own_buf;
	void *packet;
	unsigned long base_packet;
	void *ptr;
	void *hold;
	size_t hold_n;
	int n;
	int (*control)(void *, int, void *);
	int (*put_frame)(void *, void *);
	int (*get_packet)(void *, void **);
	int (*set_len)(void *, size_t);
	void *(*get_pos)(void *);
	size_t (*get_len)(void *);
	int (*deinit_pkt)(void **);
	int ready;
};

static struct mppenc MPP[2];

static int mpp_setup(int slot)
{
	void *lib, *mpi = NULL, *cfg = NULL, *grp = NULL, *buf = NULL;
	int (*create)(void **, void **);
	int (*minit)(void *, int, int);
	int (*cfg_init)(void **);
	int (*cfg_s32)(void *, const char *, int);
	int (*grp_get)(void **, int, int, const char *, const char *);
	int (*buf_get)(void *, void **, size_t, const char *, const char *);
	void *(*buf_ptr)(void *, const char *);
	int (*frame_init)(void **);
	void (*set_w)(void *, unsigned);
	void (*set_h)(void *, unsigned);
	void (*set_hs)(void *, unsigned);
	void (*set_vs)(void *, unsigned);
	void (*set_fmt)(void *, int);
	void (*set_buf)(void *, void *);
	int (*pkt_init)(void **, void *, size_t);
	void **vt;
	long long timeout = 1000;
	const char *names[] = {
		"prep:width", "prep:height", "prep:hor_stride", "prep:ver_stride",
		"prep:format", "codec:type", "jpeg:q_factor", "jpeg:qf_min",
		"jpeg:qf_max", "rc:mode",
	};
	int vals[] = { out_w, out_h, out_w, out_h, 0, 8, 40, 10, 95, 2 };
	int i;

	if (MPP[slot].ready)
		return 0;
	lib = dlopen("/oem/usr/lib/librockchip_mpp.so", RTLD_NOW);
	if (!lib)
		return -1;
	create = dlsym(lib, "mpp_create");
	minit = dlsym(lib, "mpp_init");
	cfg_init = dlsym(lib, "mpp_enc_cfg_init");
	cfg_s32 = dlsym(lib, "mpp_enc_cfg_set_s32");
	grp_get = dlsym(lib, "mpp_buffer_group_get");
	buf_get = dlsym(lib, "mpp_buffer_get_with_tag");
	buf_ptr = dlsym(lib, "mpp_buffer_get_ptr_with_caller");
	frame_init = dlsym(lib, "mpp_frame_init");
	set_w = dlsym(lib, "mpp_frame_set_width");
	set_h = dlsym(lib, "mpp_frame_set_height");
	set_hs = dlsym(lib, "mpp_frame_set_hor_stride");
	set_vs = dlsym(lib, "mpp_frame_set_ver_stride");
	set_fmt = dlsym(lib, "mpp_frame_set_fmt");
	set_buf = dlsym(lib, "mpp_frame_set_buffer");
	pkt_init = dlsym(lib, "mpp_packet_init");
	MPP[slot].set_len = dlsym(lib, "mpp_packet_set_length");
	MPP[slot].get_pos = dlsym(lib, "mpp_packet_get_pos");
	MPP[slot].get_len = dlsym(lib, "mpp_packet_get_length");
	MPP[slot].deinit_pkt = dlsym(lib, "mpp_packet_deinit");
	if (!create || !minit || !cfg_init || !cfg_s32 || !grp_get || !buf_get || !buf_ptr ||
	    !frame_init || !set_w || !pkt_init || !MPP[slot].set_len || !MPP[slot].get_pos)
		return -1;
	if (create(&MPP[slot].ctx, &mpi) || !mpi || minit(MPP[slot].ctx, 1, 8))
		return -1;
	vt = (void **)((char *)mpi + 8);
	MPP[slot].control = vt[13];
	MPP[slot].put_frame = vt[4];
	MPP[slot].get_packet = vt[5];
	if (cfg_init(&cfg))
		return -1;
	if (MPP[slot].control(MPP[slot].ctx, 0x00320002, cfg))
		return -1;
	for (i = 0; i < 10; i++)
		cfg_s32(cfg, names[i], vals[i]);
	if (MPP[slot].control(MPP[slot].ctx, 0x00320001, cfg))
		return -1;
	MPP[slot].control(MPP[slot].ctx, 0x00200006, &timeout);
	MPP[slot].control(MPP[slot].ctx, 0x00200007, &timeout);
	if (grp_get(&grp, 4, 0, "ego", "srv"))
		return -1;
	MPP[slot].n = out_w * out_h * 3 / 2;
	if (buf_get(grp, &buf, MPP[slot].n, "ego", "srv"))
		return -1;
	MPP[slot].ptr = buf_ptr(buf, "srv");
	MPP[slot].own_buf = buf;
	if (!MPP[slot].ptr || frame_init(&MPP[slot].frame))
		return -1;
	set_w(MPP[slot].frame, out_w);
	set_h(MPP[slot].frame, out_h);
	set_hs(MPP[slot].frame, out_w);
	set_vs(MPP[slot].frame, out_h);
	set_fmt(MPP[slot].frame, 0);
	set_buf(MPP[slot].frame, buf);
	MPP[slot].hold_n = (size_t)out_w * out_h;
	MPP[slot].hold = malloc(MPP[slot].hold_n);
	if (!MPP[slot].hold || pkt_init(&MPP[slot].packet, MPP[slot].hold, MPP[slot].hold_n))
		return -1;
	MPP[slot].base_packet = (unsigned long)MPP[slot].packet;
	MPP[slot].ready = 1;
	return 0;
}

static int mpp_jpeg(uint8_t *nv, const char *path, int slot)
{
	struct mppenc *enc = &MPP[slot & 1];
	void *pos;
	size_t length;
	int fd, n;

	if (!enc->ready && mpp_setup(slot & 1))
		return -1;
	memcpy(enc->ptr, nv, enc->n);
	enc->set_len(enc->packet, 0);
	if (enc->put_frame(enc->ctx, enc->frame) || enc->get_packet(enc->ctx, &enc->packet))
		return -1;
	pos = enc->get_pos(enc->packet);
	length = enc->get_len(enc->packet);
	if (!pos || length < 4 || length > enc->hold_n)
		n = -1;
	else {
		fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
		if (fd < 0)
			n = -1;
		else {
			n = write(fd, pos, length) == (ssize_t)length ? 0 : -1;
			close(fd);
		}
	}
	if ((unsigned long)enc->packet != enc->base_packet) {
		enc->deinit_pkt(&enc->packet);
		enc->packet = (void *)enc->base_packet;
	}
	return n;
}

static int jpeg_nv12(uint8_t *nv, const char *path, int slot)
{
	static void *lib, *handle;
	static int (*fromyuv)(void *, const unsigned char *, int, int, int, int,
			      unsigned char **, unsigned long *, int, int);
	static void (*release)(unsigned char *);
	static uint8_t *i420;
	unsigned char *jpeg = NULL;
	unsigned long jlen = 0;
	uint8_t *u, *v, *uv;
	int i, n, fd, uvn;

	if (!mpp_jpeg(nv, path, slot))
		return 0;
	if (!lib) {
		void *(*init)(void);

		lib = dlopen("/oem/usr/lib/libturbojpeg.so", RTLD_NOW);
		if (!lib)
			return -1;
		init = dlsym(lib, "tjInitCompress");
		fromyuv = dlsym(lib, "tjCompressFromYUV");
		release = dlsym(lib, "tjFree");
		if (!init || !fromyuv || !release)
			return -1;
		handle = init();
		i420 = malloc((size_t)W * H * 3 / 2);
		if (!handle || !i420)
			return -1;
	}
	uvn = out_w * out_h / 4;
	memcpy(i420, nv, (size_t)out_w * out_h);
	u = i420 + out_w * out_h;
	v = u + uvn;
	uv = nv + out_w * out_h;
	for (i = 0; i < uvn; i++) {
		u[i] = uv[i * 2];
		v[i] = uv[i * 2 + 1];
	}
	/* subsamp 2 is 4:2:0. Quality 60 keeps the file small enough to send. */
	if (fromyuv(handle, i420, out_w, 1, out_h, 2, &jpeg, &jlen, 60, 0))
		return -1;
	fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	if (fd < 0) {
		release(jpeg);
		return -1;
	}
	n = write(fd, jpeg, jlen);
	close(fd);
	release(jpeg);
	return n == (int)jlen ? 0 : -1;
}

static int isp_frame(struct isp *s, const uint8_t *raw, const char *jpg)
{
	unsigned char b[88], plane[64];
	uint32_t u;
	fd_set fds;
	struct timeval tv;
	int ready;

	struct timeval t0, t1;
	int ms_dem, ms_isp;

	if (s->rlen < (uint32_t)(out_w * out_h * 2))
		return -1;
	gettimeofday(&t0, NULL);
	if (raw)
		demosaic(raw, s->rmap[s->raw_i]);
	gettimeofday(&t1, NULL);
	ms_dem = (int)((t1.tv_sec - t0.tv_sec) * 1000 + (t1.tv_usec - t0.tv_usec) / 1000);
	gettimeofday(&t0, NULL);
	pack_q(b, plane, s->raw_i, 10, out_w * out_h * 2, s->rlen);
	if (xioctl(s->raw, (unsigned)ioc(3, 15, 88), b) < 0)
		return -1;
	if (!s->started) {
		/* first time: start the three streams */
		if (stream(s->raw, 10, 1) || stream(s->cap, 9, 1))
			return -1;
		memset(b, 0, 88);
		u = 14;
		memcpy(b + 4, &u, 4);
		u = s->plen;
		memcpy(b + 8, &u, 4);
		u = 1;
		memcpy(b + 60, &u, 4);
		u = s->poff;
		memcpy(b + 64, &u, 4);
		u = s->plen;
		memcpy(b + 72, &u, 4);
		if (xioctl(s->par, (unsigned)ioc(3, 15, 88), b) < 0)
			return -1;
		if (stream(s->par, 14, 1))
			return -1;
		s->started = 1;
	}
	FD_ZERO(&fds);
	FD_SET(s->cap, &fds);
	tv.tv_sec = 2;
	tv.tv_usec = 0;
	ready = select(s->cap + 1, &fds, NULL, NULL, &tv);
	if (ready <= 0)
		return -1;
	pack_q(b, plane, 0, 9, 0, 0);
	if (xioctl(s->cap, (unsigned)ioc(3, 17, 88), b) < 0)
		return -1;
	for (;;) {
		pack_q(b, plane, 0, 10, 0, 0);
		if (xioctl(s->raw, (unsigned)ioc(3, 17, 88), b) < 0)
			break;
	}
	s->raw_i ^= 1;
	pack_q(b, plane, 0, 9, 0, 0);
	if (xioctl(s->cap, (unsigned)ioc(3, 15, 88), b) < 0)
		return -1;
	gettimeofday(&t1, NULL);
	ms_isp = (int)((t1.tv_sec - t0.tv_sec) * 1000 + (t1.tv_usec - t0.tv_usec) / 1000);
	if (raw)
		stage_dem = ms_dem;
	stage_isp = ms_isp;
	if (!jpg)
		return 0;
	gettimeofday(&t0, NULL);
	ready = jpeg_nv12(s->cmap, jpg, 0);
	gettimeofday(&t1, NULL);
	stage_jpg = (int)((t1.tv_sec - t0.tv_sec) * 1000 + (t1.tv_usec - t0.tv_usec) / 1000);
	return ready;
}

struct cam {
	int fd;
	uint8_t *map[3];
	uint32_t len;
};

static int cam_open(struct cam *c, const char *node)
{
	char cmd[128];
	unsigned char b[88], plane[64];
	int i;

	snprintf(cmd, sizeof cmd,
		 "v4l2-ctl -d %s --set-fmt-video=width=2592,height=1944,pixelformat=BA10",
		 node);
	if (system(cmd))
		return -1;
	c->fd = open(node, O_RDWR | O_NONBLOCK);
	if (c->fd < 0)
		return -1;
	if (reqbufs(c->fd, 9, 3))
		return -1;
	for (i = 0; i < 3; i++) {
		if (query_map(c->fd, 9, i, (void **)&c->map[i], &c->len))
			return -1;
		pack_q(b, plane, i, 9, 0, 0);
		if (xioctl(c->fd, (unsigned)ioc(3, 15, 88), b) < 0)
			return -1;
	}
	if (stream(c->fd, 9, 1))
		return -1;
	return 0;
}

static int cam_acquire(struct cam *c, const uint8_t **ptr, int *index)
{
	unsigned char b[88], plane[64];
	fd_set fds;
	struct timeval tv;
	uint32_t got;

	FD_ZERO(&fds);
	FD_SET(c->fd, &fds);
	tv.tv_sec = 1;
	tv.tv_usec = 0;
	if (select(c->fd + 1, &fds, NULL, NULL, &tv) <= 0)
		return -1;
	pack_q(b, plane, 0, 9, 0, 0);
	if (xioctl(c->fd, (unsigned)ioc(3, 17, 88), b) < 0)
		return -1;
	memcpy(&got, b + 0, 4);
	if (got > 2)
		return -1;
	*index = (int)got;
	*ptr = c->map[got];
	return 0;
}

static int cam_release(struct cam *c, int index)
{
	unsigned char b[88], plane[64];

	pack_q(b, plane, index, 9, 0, 0);
	return xioctl(c->fd, (unsigned)ioc(3, 15, 88), b);
}

struct eye {
	const char *name;
	const char *sensor;
	const char *jpg;
	const char *tmpjpg;
	int media;
	const char *raw_dev;
	const char *cap_dev;
	const char *par_dev;
};

static int wanted_fps(void)
{
	FILE *f = fopen("/tmp/ox-fps", "r");
	int fps = 10;

	if (f) {
		if (fscanf(f, "%d", &fps) != 1)
			fps = 10;
		fclose(f);
	}
	if (fps != 10 && fps != 20 && fps != 30)
		fps = 10;
	return fps;
}

#define GRAY_W 648
#define GRAY_H 486

static void write_gray(const char *name, const uint8_t *yuyv, uint8_t *gray)
{
	char path[64], tmp[72];
	FILE *f;
	int y, x;

	int step_x = out_w / GRAY_W;
	int step_y = out_h / GRAY_H;

	if (step_x < 1)
		step_x = 1;
	if (step_y < 1)
		step_y = 1;
	for (y = 0; y < GRAY_H; y++) {
		int sy = y * step_y;
		const uint8_t *row;
		uint8_t *dst = gray + y * GRAY_W;

		if (sy >= out_h)
			sy = out_h - 1;
		row = yuyv + (size_t)sy * out_w * 2;
		for (x = 0; x < GRAY_W; x++) {
			int sx = x * step_x;

			if (sx >= out_w)
				sx = out_w - 1;
			dst[x] = row[sx * 2];
		}
	}
	snprintf(path, sizeof path, "/tmp/ox-gray-%s", name);
	snprintf(tmp, sizeof tmp, "/tmp/ox-gray-%s.part", name);
	f = fopen(tmp, "wb");
	if (!f)
		return;
	if (fwrite(gray, 1, GRAY_W * GRAY_H, f) == GRAY_W * GRAY_H) {
		fclose(f);
		rename(tmp, path);
	} else {
		fclose(f);
	}
}

static void write_sites(const char *name, const uint8_t *raw, uint8_t *buf)
{
	char path[64], tmp[72];
	FILE *f;
	int y, x;
	uint8_t *p0p = buf;
	uint8_t *p1p = buf + GRAY_W * GRAY_H;
	uint8_t *p2p = buf + 2 * GRAY_W * GRAY_H;
	uint8_t *p3p = buf + 3 * GRAY_W * GRAY_H;
	uint8_t *q0p = buf + 4 * GRAY_W * GRAY_H;
	uint8_t *q1p = buf + 5 * GRAY_W * GRAY_H;
	uint8_t *q2p = buf + 6 * GRAY_W * GRAY_H;
	uint8_t *q3p = buf + 7 * GRAY_W * GRAY_H;

	for (y = 0; y < GRAY_H; y++) {
		const uint8_t *a = raw + (size_t)(y * 4) * STRIDE;
		const uint8_t *b = a + STRIDE;

		for (x = 0; x < GRAY_W; x++) {
			int g = x * 5;
			int p0 = a[g] | ((a[g + 1] & 3) << 8);
			int p1 = (a[g + 1] >> 2) | ((a[g + 2] & 15) << 6);
			int p2 = (a[g + 2] >> 4) | ((a[g + 3] & 63) << 4);
			int p3 = (a[g + 3] >> 6) | (a[g + 4] << 2);
			int q0 = b[g] | ((b[g + 1] & 3) << 8);
			int q1 = (b[g + 1] >> 2) | ((b[g + 2] & 15) << 6);
			int q2 = (b[g + 2] >> 4) | ((b[g + 3] & 63) << 4);
			int q3 = (b[g + 3] >> 6) | (b[g + 4] << 2);
			int i = y * GRAY_W + x;

			p0p[i] = (uint8_t)(p0 >> 2);
			p1p[i] = (uint8_t)(p1 >> 2);
			p2p[i] = (uint8_t)(p2 >> 2);
			p3p[i] = (uint8_t)(p3 >> 2);
			q0p[i] = (uint8_t)(q0 >> 2);
			q1p[i] = (uint8_t)(q1 >> 2);
			q2p[i] = (uint8_t)(q2 >> 2);
			q3p[i] = (uint8_t)(q3 >> 2);
		}
	}
	snprintf(path, sizeof path, "/tmp/ox-sites-%s", name);
	snprintf(tmp, sizeof tmp, "/tmp/ox-sites-%s.part", name);
	f = fopen(tmp, "wb");
	if (!f)
		return;
	if (fwrite(buf, 1, 8 * GRAY_W * GRAY_H, f) == 8 * GRAY_W * GRAY_H) {
		fclose(f);
		rename(tmp, path);
	} else {
		fclose(f);
	}
}

static void write_rate(const char *name, int ms)
{
	char path[64];
	FILE *f;
	double hz = ms > 0 ? 1000.0 / ms : 0;

	snprintf(path, sizeof path, "/tmp/ox-hz-%s", name);
	f = fopen(path, "w");
	if (!f)
		return;
	fprintf(f, "%.2f\n", hz);
	fclose(f);
}

struct dem_full {
	const uint8_t *raw;
	uint8_t *yuyv;
};

struct jpg_job {
	uint8_t *nv;
	char path[80];
	int slot;
};

static void *dem_full(void *arg)
{
	struct dem_full *job = arg;

	if (out_scale == 1)
		demosaic(job->raw, job->yuyv);
	else
		demosaic_scaled(job->raw, job->yuyv);
	return NULL;
}

static void *jpg_worker(void *arg)
{
	struct jpg_job *job = arg;
	char tmp[96];

	snprintf(tmp, sizeof tmp, "%s.part", job->path);
	if (!jpeg_nv12(job->nv, tmp, job->slot))
		rename(tmp, job->path);
	return NULL;
}

static void *eye_loop(void *arg)
{
	struct eye *e = arg;
	struct isp isp;
	struct cam cam;
	const uint8_t *warm;
	int warm_i = 0;
	int n = 0;
	cpu_set_t own;

	/* Two cores per eye, or the two demosaic threads starve each other. */
	CPU_ZERO(&own);
	CPU_SET(e->media == 3 ? 0 : 2, &own);
	CPU_SET(e->media == 3 ? 1 : 3, &own);
	pthread_setaffinity_np(pthread_self(), sizeof own, &own);
	memset(&isp, 0, sizeof isp);
	memset(&cam, 0, sizeof cam);
	if (isp_open(&isp, e->media, e->raw_dev, e->cap_dev, e->par_dev)) {
		fprintf(stderr, "%s isp open failed\n", e->name);
		return NULL;
	}
	if (cam_open(&cam, e->sensor)) {
		fprintf(stderr, "%s cam open failed\n", e->name);
		return NULL;
	}
	if (cam_acquire(&cam, &warm, &warm_i))
		return NULL;
	if (out_scale == 1)
		demosaic(warm, isp.rmap[0]);
	else
		demosaic_scaled(warm, isp.rmap[0]);
	cam_release(&cam, warm_i);
	isp.raw_i = 0;
	{
		uint8_t *nvcopy = malloc((size_t)W * H * 3 / 2);
		uint8_t *gray = malloc(GRAY_W * GRAY_H);
		uint8_t *sites = malloc(8 * GRAY_W * GRAY_H);
		pthread_t jth;
		struct jpg_job jj;
		int jrun = 0;
		struct timeval published;
		int nv_n = out_w * out_h * 3 / 2;

		if (!nvcopy || !gray || !sites)
			return NULL;
		gettimeofday(&published, NULL);
		for (;;) {
			struct timeval t0, t1;
			struct dem_full job;
			pthread_t th;
			const uint8_t *raw;
			int held = 0;
			int nxt_i = isp.raw_i ^ 1;
			int ms, fps, budget, took, grab_ms;

			fps = wanted_fps();
			if (scale_for(fps) != out_scale)
				_exit(0);
			gettimeofday(&t0, NULL);
			if (cam_acquire(&cam, &raw, &held)) {
				fprintf(stderr, "%s grab %s\n", e->name, strerror(errno));
				usleep(20000);
				continue;
			}
			gettimeofday(&t1, NULL);
			grab_ms = (int)((t1.tv_sec - t0.tv_sec) * 1000 + (t1.tv_usec - t0.tv_usec) / 1000);
			job.raw = raw;
			job.yuyv = isp.rmap[nxt_i];
			luts_sync();
			pthread_create(&th, NULL, dem_full, &job);
			if (isp_frame(&isp, NULL, NULL)) {
				pthread_join(th, NULL);
				cam_release(&cam, held);
				fprintf(stderr, "%s isp %s\n", e->name, strerror(errno));
				usleep(20000);
				continue;
			}
			pthread_join(th, NULL);
			{
				unsigned sum = 0, cnt = 0;
				size_t i, nbytes = (size_t)out_w * out_h * 2;
				char ypath[64];
				FILE *yf;

				for (i = 0; i < nbytes; i += 256) {
					sum += isp.rmap[nxt_i][i];
					cnt++;
				}
				snprintf(ypath, sizeof ypath, "/tmp/ox-y-%s", e->name);
				yf = fopen(ypath, "w");
				if (yf) {
					fprintf(yf, "%u\n", cnt ? sum / cnt : 0);
					fclose(yf);
				}
				write_gray(e->name, isp.rmap[nxt_i], gray);
				if (out_scale == 1 && (n & 7) == 0)
					write_sites(e->name, raw, sites);
			}
			cam_release(&cam, held);
			if (jrun)
				pthread_join(jth, NULL);
			memcpy(nvcopy, isp.cmap, nv_n);
			jj.nv = nvcopy;
			jj.slot = e->name[3] == '1' ? 1 : 0;
			snprintf(jj.path, sizeof jj.path, "%s", e->jpg);
			pthread_create(&jth, NULL, jpg_worker, &jj);
			jrun = 1;
			isp.raw_i = nxt_i;
			budget = 1000000 / fps;
			gettimeofday(&t1, NULL);
			took = (int)((t1.tv_sec - t0.tv_sec) * 1000000 + (t1.tv_usec - t0.tv_usec));
			if (took > 0 && took < budget)
				usleep(budget - took);
			gettimeofday(&t1, NULL);
			ms = (int)((t1.tv_sec - published.tv_sec) * 1000 +
				   (t1.tv_usec - published.tv_usec) / 1000);
			published = t1;
			n++;
			write_rate(e->name, ms);
			if (n <= 8 || n % 30 == 0)
				fprintf(stderr, "%s %d %d ms want %d %dx%d grab %d dem %d isp %d jpg %d\n",
					e->name, n, ms, fps, out_w, out_h, grab_ms, stage_dem, stage_isp, stage_jpg);
		}
	}
	return NULL;
}

static void *pulse_loop(void *arg)
{
	int mem, fps, period_us;
	volatile uint32_t *g4, *g6;
	const uint32_t sync = (1u << 1) | (1u << 0);
	const uint32_t trig = (1u << 2) | (1u << 3);

	(void)arg;
	mem = open("/dev/mem", O_RDWR | O_SYNC);
	if (mem < 0)
		return NULL;
	g4 = mmap(NULL, 0x80, PROT_READ | PROT_WRITE, MAP_SHARED, mem, 0x21800000);
	g6 = mmap(NULL, 0x80, PROT_READ | PROT_WRITE, MAP_SHARED, mem, 0x21A00000);
	if (g4 == MAP_FAILED || g6 == MAP_FAILED)
		return NULL;
	g4[2] = (sync << 16) | sync;
	g6[3] = (trig << 16) | trig;
	g4[0] = (sync << 16);
	g6[1] = (trig << 16);
	fprintf(stderr, "pulse on\n");
	for (;;) {
		struct timeval t0, t1;
		int used;
		static unsigned pulses;
		static FILE *pf;

		fps = wanted_fps();
		period_us = 1000000 / fps;
		pulses++;
		if (!pf)
			pf = fopen("/tmp/ox-pulses", "w");
		if (pf) {
			rewind(pf);
			fprintf(pf, "%u\n", pulses);
			fflush(pf);
		}
		gettimeofday(&t0, NULL);
		g4[0] = (sync << 16) | sync;
		g6[1] = (trig << 16) | trig;
		usleep(50);
		g4[0] = (sync << 16);
		g6[1] = (trig << 16);
		gettimeofday(&t1, NULL);
		used = (int)((t1.tv_sec - t0.tv_sec) * 1000000 + (t1.tv_usec - t0.tv_usec));
		if (used < period_us)
			usleep(period_us - used);
	}
	return NULL;
}

int main(int argc, char **argv)
{
	static struct eye eyes[2] = {
		{ "cam0", "/dev/video1", "/tmp/eye0.jpg", "/tmp/eye0-next.jpg",
		  3, "/dev/video28", "/dev/video24", "/dev/video30" },
		{ "cam1", "/dev/video12", "/tmp/eye1.jpg", "/tmp/eye1-next.jpg",
		  4, "/dev/video36", "/dev/video32", "/dev/video38" },
	};
	pthread_t th[2];
	FILE *wh;
	int fps0;

	fps0 = wanted_fps();
	out_scale = scale_for(fps0);
	if (out_scale >= 4) {
		/* 640x480 stays on a 16-pixel stride. 648 does not, and the ISP tears it. */
		out_w = 640;
		out_h = 480;
	} else {
		out_w = W / out_scale;
		out_h = H / out_scale;
	}
	wh = fopen("/tmp/ox-wh", "w");
	if (wh) {
		fprintf(wh, "%dx%d\n", out_w, out_h);
		fclose(wh);
	}
	fprintf(stderr, "live %dx%d scale %d fps %d\n", out_w, out_h, out_scale, fps0);
	luts_sync();
	if (argc > 1) {
		struct isp isp;
		uint8_t *raw = malloc(RAW_SIZE);
		int fd;

		memset(&isp, 0, sizeof isp);
		if (isp_open(&isp, 3, "/dev/video28", "/dev/video24", "/dev/video30"))
			return 1;
		fd = open(argv[1], O_RDONLY);
		if (fd < 0 || !raw || read(fd, raw, RAW_SIZE) != RAW_SIZE)
			return 1;
		close(fd);
		if (isp_frame(&isp, raw, "/tmp/eye0.jpg"))
			return 1;
		printf("file frame ok\n");
		return 0;
	}
	pthread_t pulse;
	if (pthread_create(&pulse, NULL, pulse_loop, NULL) ||
	    pthread_create(&th[0], NULL, eye_loop, &eyes[0]) ||
	    pthread_create(&th[1], NULL, eye_loop, &eyes[1])) {
		perror("eye");
		return 1;
	}
	pthread_join(th[0], NULL);
	pthread_join(th[1], NULL);
	return 0;
}
