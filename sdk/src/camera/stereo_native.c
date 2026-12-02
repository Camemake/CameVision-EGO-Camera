/* Fast stereo + NV12 overlay for RV1126B. Built as libego_stereo.so */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#ifndef FIONREAD
#define FIONREAD 0x541B
#endif

void ego_y_down(const uint8_t *y, int w, int h, uint8_t *out, int bw, int bh) {
    const int xs = w / bw;
    const int ys = h / bh;
    for (int j = 0; j < bh; j++) {
        const uint8_t *row = y + (j * ys) * w;
        uint8_t *dst = out + j * bw;
        for (int i = 0; i < bw; i++) {
            int acc = 0;
            const uint8_t *p = row + i * xs;
            acc += p[0] + p[1];
            acc += p[w] + p[w + 1];
            dst[i] = (uint8_t)(acc >> 2);
        }
    }
}

void ego_stereo_bm(const uint8_t *L, const uint8_t *R, uint8_t *disp,
                   int w, int h, int nd, int thresh) {
    memset(disp, 0, (size_t)w * (size_t)h);
    if (nd < 2) {
        return;
    }
    for (int y = 1; y < h - 1; y++) {
        const uint8_t *l0 = L + (y - 1) * w;
        const uint8_t *l1 = L + y * w;
        const uint8_t *l2 = L + (y + 1) * w;
        const uint8_t *r0 = R + (y - 1) * w;
        const uint8_t *r1 = R + y * w;
        const uint8_t *r2 = R + (y + 1) * w;
        uint8_t *drow = disp + y * w;
        for (int x = nd + 1; x < w - 1; x++) {
            int best = 1 << 30;
            int second = 1 << 30;
            int bd = 0;
            for (int d = 0; d < nd; d++) {
                const int rx = x - d;
                int s = 0;
                int t;
                t = l0[x - 1] - r0[rx - 1]; s += t < 0 ? -t : t;
                t = l0[x]     - r0[rx];     s += t < 0 ? -t : t;
                t = l0[x + 1] - r0[rx + 1]; s += t < 0 ? -t : t;
                t = l1[x - 1] - r1[rx - 1]; s += t < 0 ? -t : t;
                t = l1[x]     - r1[rx];     s += t < 0 ? -t : t;
                t = l1[x + 1] - r1[rx + 1]; s += t < 0 ? -t : t;
                t = l2[x - 1] - r2[rx - 1]; s += t < 0 ? -t : t;
                t = l2[x]     - r2[rx];     s += t < 0 ? -t : t;
                t = l2[x + 1] - r2[rx + 1]; s += t < 0 ? -t : t;
                if (s < best) {
                    second = best;
                    best = s;
                    bd = d;
                } else if (s < second) {
                    second = s;
                }
            }
            if (best < thresh && (second <= best || (second - best) > 6)) {
                drow[x] = (uint8_t)bd;
            }
        }
    }
}

void ego_paint_nv12(uint8_t *nv12, int w, int h, const uint8_t *disp,
                    int bw, int bh, const uint8_t *lut_y, const uint8_t *lut_u,
                    const uint8_t *lut_v, int nd) {
    const int ysize = w * h;
    uint8_t *y = nv12;
    uint8_t *uv = nv12 + ysize;
    const int uw = w / 2;
    const int xs = w / bw;
    const int ys = h / bh;
    for (int j = 0; j < bh; j++) {
        for (int i = 0; i < bw; i++) {
            const int d = disp[j * bw + i];
            if (d < 2 || d >= nd) {
                continue;
            }
            const uint8_t yy = lut_y[d];
            const uint8_t uu = lut_u[d];
            const uint8_t vv = lut_v[d];
            const int y0 = j * ys * w + i * xs;
            for (int dy = 0; dy < ys; dy++) {
                uint8_t *row = y + y0 + dy * w;
                for (int dx = 0; dx < xs; dx++) {
                    row[dx] = (uint8_t)((row[dx] * 3 + yy) >> 2);
                }
            }
            const int urow = (j * ys / 2) * uw + (i * xs / 2);
            for (int dy = 0; dy < ys / 2; dy++) {
                uint8_t *p = uv + (urow + dy * uw) * 2;
                for (int dx = 0; dx < xs / 2; dx++) {
                    p[dx * 2] = uu;
                    p[dx * 2 + 1] = vv;
                }
            }
        }
    }
}

/* Reverse 8 bytes. */
static inline uint64_t ego_bswap64(uint64_t v) {
    return __builtin_bswap64(v);
}

/* 180° (same as the live CSS scale(-1,-1)) and center-crop width src_w -> dst_w. */
void ego_nv12_rot180_crop(const uint8_t *src, int src_w, int src_h,
                          uint8_t *dst, int dst_w) {
    const int x0 = (src_w - dst_w) / 2;
    const uint8_t *sy = src;
    const uint8_t *suv = src + src_w * src_h;
    uint8_t *dy = dst;
    uint8_t *duv = dst + dst_w * src_h;
    for (int y = 0; y < src_h; y++) {
        const uint8_t *srow = sy + (size_t)(src_h - 1 - y) * src_w + x0;
        uint8_t *drow = dy + (size_t)y * dst_w;
        int x = 0;
        for (; x + 8 <= dst_w; x += 8) {
            uint64_t v;
            memcpy(&v, srow + dst_w - 8 - x, 8);
            v = ego_bswap64(v);
            memcpy(drow + x, &v, 8);
        }
        for (; x < dst_w; x++) {
            drow[x] = srow[dst_w - 1 - x];
        }
    }
    const int ch = src_h / 2;
    for (int y = 0; y < ch; y++) {
        const uint8_t *srow = suv + (size_t)(ch - 1 - y) * src_w + x0;
        uint8_t *drow = duv + (size_t)y * dst_w;
        int x = 0;
        for (; x + 8 <= dst_w; x += 8) {
            uint64_t v;
            memcpy(&v, srow + dst_w - 8 - x, 8);
            /* Byte-reverse, then restore each UV pair. */
            v = ego_bswap64(v);
            v = ((v & 0x00FF00FF00FF00FFull) << 8) | ((v & 0xFF00FF00FF00FF00ull) >> 8);
            memcpy(drow + x, &v, 8);
        }
        for (; x + 1 < dst_w; x += 2) {
            const int sx = dst_w - 2 - x;
            drow[x] = srow[sx];
            drow[x + 1] = srow[sx + 1];
        }
    }
}

static int ego_nv12_prep_loop_fd(int in_fd, int out_fd, int src_w, int src_h, int dst_w,
                                 volatile int *stop, volatile int *frames, int ts_fd) {
    const size_t src_n = (size_t)src_w * (size_t)src_h * 3u / 2u;
    const size_t dst_n = (size_t)dst_w * (size_t)src_h * 3u / 2u;
    uint8_t *src = (uint8_t *)malloc(src_n);
    uint8_t *dst = (uint8_t *)malloc(dst_n);
    if (!src || !dst) {
        free(src);
        free(dst);
        return -1;
    }
    while (!stop || !*stop) {
        size_t got = 0;
        while (got < src_n) {
            if (stop && *stop) {
                goto done;
            }
            ssize_t n = read(in_fd, src + got, src_n - got);
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                goto done;
            }
            if (n == 0) {
                goto done;
            }
            got += (size_t)n;
        }
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        const uint64_t t_ns = (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
        ego_nv12_rot180_crop(src, src_w, src_h, dst, dst_w);
        size_t put = 0;
        while (put < dst_n) {
            if (stop && *stop) {
                goto done;
            }
            ssize_t n = write(out_fd, dst + put, dst_n - put);
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                goto done;
            }
            if (n == 0) {
                goto done;
            }
            put += (size_t)n;
        }
        if (ts_fd >= 0) {
            const uint8_t *p = (const uint8_t *)&t_ns;
            size_t wrote = 0;
            while (wrote < sizeof(t_ns)) {
                ssize_t n = write(ts_fd, p + wrote, sizeof(t_ns) - wrote);
                if (n < 0) {
                    if (errno == EINTR) {
                        continue;
                    }
                    break;
                }
                if (n == 0) {
                    break;
                }
                wrote += (size_t)n;
            }
        }
        if (frames) {
            __sync_add_and_fetch(frames, 1);
        }
    }
done:
    free(src);
    free(dst);
    return 0;
}

int ego_nv12_prep_loop(int in_fd, int out_fd, int src_w, int src_h, int dst_w,
                       volatile int *stop, volatile int *frames) {
    return ego_nv12_prep_loop_fd(in_fd, out_fd, src_w, src_h, dst_w, stop, frames, -1);
}

int ego_nv12_prep_loop_ts(int in_fd, int out_fd, int src_w, int src_h, int dst_w,
                          volatile int *stop, volatile int *frames, int ts_fd) {
    return ego_nv12_prep_loop_fd(in_fd, out_fd, src_w, src_h, dst_w, stop, frames, ts_fd);
}

static void ego_write_ts(int ts_fd, uint64_t t_ns) {
    if (ts_fd < 0) {
        return;
    }
    const uint8_t *p = (const uint8_t *)&t_ns;
    size_t wrote = 0;
    while (wrote < sizeof(t_ns)) {
        ssize_t n = write(ts_fd, p + wrote, sizeof(t_ns) - wrote);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return;
        }
        if (n == 0) {
            return;
        }
        wrote += (size_t)n;
    }
}

/* Move each frame from the camera pipe to the encoder pipe. No pixel rotate. */
int ego_nv12_pass_loop(int in_fd, int out_fd, int nbytes, volatile int *stop,
                       volatile int *frames, int ts_fd) {
    const size_t need = (size_t)nbytes;
    while (!stop || !*stop) {
        size_t got = 0;
        int stamped = 0;
        uint64_t t_ns = 0;
        while (got < need) {
            if (stop && *stop) {
                return 0;
            }
            if (!stamped) {
                int avail = 0;
                if (ioctl(in_fd, FIONREAD, &avail) == 0 && (size_t)avail >= need - got) {
                    struct timespec ts;
                    clock_gettime(CLOCK_MONOTONIC, &ts);
                    t_ns = (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
                    stamped = 1;
                }
            }
            ssize_t n = splice(in_fd, NULL, out_fd, NULL, need - got, 1);
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                return 0;
            }
            if (n == 0) {
                return 0;
            }
            got += (size_t)n;
        }
        if (!stamped) {
            struct timespec ts;
            clock_gettime(CLOCK_MONOTONIC, &ts);
            t_ns = (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
        }
        ego_write_ts(ts_fd, t_ns);
        if (frames) {
            __sync_add_and_fetch(frames, 1);
        }
    }
    return 0;
}

static int ego_read_full(int fd, uint8_t *dst, size_t need) {
    size_t got = 0;
    while (got < need) {
        ssize_t n = read(fd, dst + got, need - got);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        if (n == 0) {
            return -1;
        }
        got += (size_t)n;
    }
    return 0;
}

static int ego_splice_full(int in_fd, int out_fd, size_t need) {
    size_t got = 0;
    while (got < need) {
        ssize_t n = splice(in_fd, NULL, out_fd, NULL, need - got, 1);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        if (n == 0) {
            return -1;
        }
        got += (size_t)n;
    }
    return 0;
}

static int ego_set_nonblock(int fd) {
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl < 0) {
        return -1;
    }
    return fcntl(fd, F_SETFL, fl | O_NONBLOCK);
}

/* 0 = done, 1 = would block, -1 = error. */
static int ego_write_nb(int fd, const uint8_t *src, size_t *put, size_t need) {
    while (*put < need) {
        ssize_t n = write(fd, src + *put, need - *put);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                return 1;
            }
            return -1;
        }
        if (n == 0) {
            return -1;
        }
        *put += (size_t)n;
    }
    return 0;
}

static void ego_pair_log(const char *msg);
struct EgoSide {
    pthread_mutex_t mu;
    pthread_cond_t cv;
    int in_fd;
    uint8_t *src;
    uint8_t *dst;
    int out_fd;
    size_t need;
    volatile int *stop;
    int cmd;
    int result;
    int started;
    pthread_t th;
    uint64_t us_rd;
    uint64_t us_rot;
    uint64_t us_wr;
};

static uint64_t ego_now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void ego_pin(int core) {
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(core, &set);
    sched_setaffinity(0, sizeof(set), &set);
    struct sched_param sp;
    sp.sched_priority = 12;
    sched_setscheduler(0, SCHED_FIFO, &sp);
}

static int ego_read_stop(int fd, uint8_t *dst, size_t need, volatile int *stop) {
    size_t got = 0;
    while (got < need) {
        if (stop && *stop) {
            return -1;
        }
        struct pollfd p;
        p.fd = fd;
        p.events = POLLIN;
        p.revents = 0;
        if (poll(&p, 1, 2) <= 0) {
            continue;
        }
        ssize_t n = read(fd, dst + got, need - got);
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            return -1;
        }
        if (n == 0) {
            return -1;
        }
        got += (size_t)n;
    }
    return 0;
}


static __thread uint64_t tls_io;

static int ego_emit(int fd, const uint8_t *src, size_t n, volatile int *stop) {
    size_t put = 0;
    uint64_t t0 = ego_now_ns();
    int rc = 0;
    while (put < n) {
        if (stop && *stop) {
            rc = -1;
            break;
        }
        ssize_t w = write(fd, src + put, n - put);
        if (w < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                struct pollfd p;
                p.fd = fd;
                p.events = POLLOUT;
                p.revents = 0;
                poll(&p, 1, 2);
                continue;
            }
            rc = -1;
            break;
        }
        if (w == 0) {
            rc = -1;
            break;
        }
        put += (size_t)w;
    }
    tls_io += (ego_now_ns() - t0) / 1000ull;
    return rc;
}

static int ego_rot_write(const uint8_t *src, int fd, volatile int *stop, uint64_t *io_us) {
    enum { W = 1920, H = 1200, ROWS = 32 };
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0) {
        fcntl(fd, F_SETFL, fl & ~O_NONBLOCK);
    }
    tls_io = 0;
    uint8_t chunk[ROWS * W];
    const uint8_t *sy = src;
    const uint8_t *suv = src + W * H;
    int filled = 0;
    for (int y = 0; y < H; y++) {
        uint8_t *row = chunk + filled * W;
        const uint8_t *srow = sy + (size_t)(H - 1 - y) * W;
        for (int x = 0; x < W; x += 8) {
            uint64_t v;
            memcpy(&v, srow + W - 8 - x, 8);
            v = ego_bswap64(v);
            memcpy(row + x, &v, 8);
        }
        filled++;
        if (filled == ROWS) {
            if (ego_emit(fd, chunk, (size_t)filled * W, stop) != 0) {
                return -1;
            }
            filled = 0;
        }
    }
    if (filled && ego_emit(fd, chunk, (size_t)filled * W, stop) != 0) {
        return -1;
    }
    filled = 0;
    const int ch = H / 2;
    for (int y = 0; y < ch; y++) {
        uint8_t *row = chunk + filled * W;
        const uint8_t *srow = suv + (size_t)(ch - 1 - y) * W;
        for (int x = 0; x < W; x += 8) {
            uint64_t v;
            memcpy(&v, srow + W - 8 - x, 8);
            v = ego_bswap64(v);
            v = ((v & 0x00FF00FF00FF00FFull) << 8) | ((v & 0xFF00FF00FF00FF00ull) >> 8);
            memcpy(row + x, &v, 8);
        }
        filled++;
        if (filled == ROWS) {
            if (ego_emit(fd, chunk, (size_t)filled * W, stop) != 0) {
                return -1;
            }
            filled = 0;
        }
    }
    if (filled && ego_emit(fd, chunk, (size_t)filled * W, stop) != 0) {
        return -1;
    }
    if (io_us) {
        *io_us = tls_io;
    }
    return 0;
}

static int ego_side_work(int in_fd, uint8_t *src, uint8_t *dst, int out_fd,
                         size_t need, volatile int *stop,
                         uint64_t *us_rd, uint64_t *us_rot, uint64_t *us_wr) {
    uint64_t t0 = ego_now_ns();
    if (ego_read_stop(in_fd, src, need, stop) != 0) {
        return -1;
    }
    uint64_t t1 = ego_now_ns();
    (void)dst;
    (void)need;
    uint64_t io = 0;
    if (ego_rot_write(src, out_fd, stop, &io) != 0) {
        return -1;
    }
    uint64_t t2 = ego_now_ns();
    if (us_rd) *us_rd = (t1 - t0) / 1000ull;
    if (us_rot) *us_rot = (t2 - t1) / 1000ull - io;
    if (us_wr) *us_wr = io;
    return 0;
}

static void *ego_side_thread(void *arg) {
    struct EgoSide *e = arg;
    ego_pin(1);
    for (;;) {
        pthread_mutex_lock(&e->mu);
        while (e->cmd == 0) {
            pthread_cond_wait(&e->cv, &e->mu);
        }
        if (e->cmd == 2) {
            pthread_mutex_unlock(&e->mu);
            return NULL;
        }
        int in_fd = e->in_fd;
        uint8_t *src = e->src;
        uint8_t *dst = e->dst;
        int out_fd = e->out_fd;
        size_t need = e->need;
        volatile int *stop = e->stop;
        pthread_mutex_unlock(&e->mu);
        uint64_t rd = 0, rot = 0, wr = 0;
        int rc = ego_side_work(in_fd, src, dst, out_fd, need, stop, &rd, &rot, &wr);
        pthread_mutex_lock(&e->mu);
        e->result = rc;
        e->us_rd = rd;
        e->us_rot = rot;
        e->us_wr = wr;
        e->cmd = 0;
        pthread_cond_signal(&e->cv);
        pthread_mutex_unlock(&e->mu);
    }
}

static struct EgoSide EGO_SIDE;

static int ego_side_pair(int in0, uint8_t *s0, uint8_t *d0, int out0,
                         int in1, uint8_t *s1, uint8_t *d1, int out1,
                         size_t need, volatile int *stop) {
    struct EgoSide *e = &EGO_SIDE;
    if (!e->started) {
        pthread_mutex_init(&e->mu, NULL);
        pthread_cond_init(&e->cv, NULL);
        e->cmd = 0;
        int rc = pthread_create(&e->th, NULL, ego_side_thread, e);
        if (rc == 0) {
            e->started = 1;
            ego_pin(2);
            ego_pair_log("parallel eyes on\\n");
        } else {
            char em[64];
            snprintf(em, sizeof em, "pthread fail %d\\n", rc);
            ego_pair_log(em);
        }
    }
    if (e->started) {
        pthread_mutex_lock(&e->mu);
        e->in_fd = in1;
        e->src = s1;
        e->dst = d1;
        e->out_fd = out1;
        e->need = need;
        e->stop = stop;
        e->result = -1;
        e->cmd = 1;
        pthread_cond_signal(&e->cv);
        pthread_mutex_unlock(&e->mu);
        uint64_t rd0 = 0, rot0 = 0, wr0 = 0;
        int mine = ego_side_work(in0, s0, d0, out0, need, stop, &rd0, &rot0, &wr0);
        pthread_mutex_lock(&e->mu);
        while (e->cmd == 1) {
            pthread_cond_wait(&e->cv, &e->mu);
        }
        int other = e->result;
        uint64_t rd1 = e->us_rd, rot1 = e->us_rot, wr1 = e->us_wr;
        pthread_mutex_unlock(&e->mu);
        if (mine == 0 && other == 0) {
            static uint64_t a0, b0, c0, a1, b1, c1;
            static int n;
            a0 += rd0; b0 += rot0; c0 += wr0;
            a1 += rd1; b1 += rot1; c1 += wr1;
            n += 1;
            if (n >= 30) {
                char em[160];
                snprintf(em, sizeof em,
                         "phase rd=%llu/%llu rot=%llu/%llu wr=%llu/%llu\n",
                         (unsigned long long)(a0 / n), (unsigned long long)(a1 / n),
                         (unsigned long long)(b0 / n), (unsigned long long)(b1 / n),
                         (unsigned long long)(c0 / n), (unsigned long long)(c1 / n));
                ego_pair_log(em);
                a0 = b0 = c0 = a1 = b1 = c1 = 0;
                n = 0;
            }
            return 0;
        }
        return -1;
    }
    if (ego_side_work(in0, s0, d0, out0, need, stop, NULL, NULL, NULL) != 0) {
        return -1;
    }
    return ego_side_work(in1, s1, d1, out1, need, stop, NULL, NULL, NULL);
}

static int ego_write_full(int fd, const uint8_t *src, size_t need) {
    size_t put = 0;
    while (put < need) {
        ssize_t n = write(fd, src + put, need - put);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        if (n == 0) {
            return -1;
        }
        put += (size_t)n;
    }
    return 0;
}

static void ego_pair_log(const char *msg) {
    int fd = open("/tmp/ego_pair.log", O_WRONLY | O_CREAT | O_APPEND, 0644);
    if (fd < 0) {
        return;
    }
    size_t n = 0;
    while (msg[n]) {
        n++;
    }
    if (n) {
        write(fd, msg, n);
    }
    close(fd);
}

static int ego_avail(int fd) {
    int avail = 0;
    if (ioctl(fd, FIONREAD, &avail) != 0 || avail < 0) {
        return 0;
    }
    return avail;
}

/* Take one frame from each eye once both have one. Do not drop a frame.
   Full 1920x1200 frames are turned 180°, the same way the live page does. */
int ego_nv12_pass_pair(int in0, int out0, int in1, int out1, int nbytes,
                       volatile int *stop, volatile int *frames0, volatile int *frames1,
                       int ts0, int ts1) {
    const size_t need = (size_t)nbytes;
    const int turn = (nbytes == 1920 * 1200 * 3 / 2);
    uint8_t *src0 = NULL;
    uint8_t *src1 = NULL;
    uint8_t *dst0 = NULL;
    uint8_t *dst1 = NULL;
    if (need == 0) {
        return -1;
    }
    if (turn) {
        src0 = (uint8_t *)malloc(need);
        src1 = (uint8_t *)malloc(need);
        dst0 = (uint8_t *)malloc(need);
        dst1 = (uint8_t *)malloc(need);
        if (!src0 || !src1 || !dst0 || !dst1) {
            free(src0);
            free(src1);
            free(dst0);
            free(dst1);
            return -1;
        }
    }
    /* A blocking 3.4 MB encoder write lets v4l2 fill the camera pipe and
       stall mid-frame. Keep pulling camera bytes while that write is pending. */
    uint8_t *alt0 = NULL;
    uint8_t *alt1 = NULL;
    if (turn) {
        alt0 = (uint8_t *)malloc(need);
        alt1 = (uint8_t *)malloc(need);
        if (!alt0 || !alt1 || ego_set_nonblock(out0) != 0 || ego_set_nonblock(out1) != 0) {
            free(src0);
            free(src1);
            free(dst0);
            free(dst1);
            free(alt0);
            free(alt1);
            return -1;
        }
    }
    size_t got0 = 0;
    size_t got1 = 0;
    size_t ag0 = 0;
    size_t ag1 = 0;
    size_t put0 = 0;
    size_t put1 = 0;
    int holding = 0;
    while (!stop || !*stop) {
        if (!turn) {
            if ((size_t)ego_avail(in0) >= need && (size_t)ego_avail(in1) >= need) {
                if (ego_splice_full(in0, out0, need) != 0 || ego_splice_full(in1, out1, need) != 0) {
                    if (stop && *stop) {
                        break;
                    }
                    usleep(20000);
                    continue;
                }
                struct timespec ts;
                clock_gettime(CLOCK_MONOTONIC, &ts);
                uint64_t t_ns = (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
                ego_write_ts(ts0, t_ns);
                ego_write_ts(ts1, t_ns);
                if (frames0) {
                    __sync_add_and_fetch(frames0, 1);
                }
                if (frames1) {
                    __sync_add_and_fetch(frames1, 1);
                }
                continue;
            }
        } else {
            uint64_t t0 = ego_now_ns();
            if (ego_side_pair(in0, src0, dst0, out0, in1, src1, dst1, out1, need, stop) != 0) {
                if (stop && *stop) {
                    break;
                }
                continue;
            }
            struct timespec ts;
            clock_gettime(CLOCK_MONOTONIC, &ts);
            uint64_t t_ns = (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
            ego_write_ts(ts0, t_ns);
            ego_write_ts(ts1, t_ns);
            if (frames0) {
                __sync_add_and_fetch(frames0, 1);
            }
            if (frames1) {
                __sync_add_and_fetch(frames1, 1);
            }
            static uint64_t acc_gap = 0, acc_t = 0;
            static int acc_n = 0;
            uint64_t dt = ego_now_ns() - t0;
            if (acc_n == 0) {
                acc_t = t0;
            }
            acc_gap += dt;
            acc_n += 1;
            if (acc_n >= 30) {
                char em[96];
                snprintf(em, sizeof em, "eye gap=%llu n=%d\n",
                         (unsigned long long)(acc_gap / acc_n / 1000ull), acc_n);
                ego_pair_log(em);
                acc_gap = 0;
                acc_n = 0;
            }
            continue;
        }
        struct pollfd pf[4];
        nfds_t np = 2;
        pf[0].fd = in0;
        pf[0].events = POLLIN;
        pf[0].revents = 0;
        pf[1].fd = in1;
        pf[1].events = POLLIN;
        pf[1].revents = 0;
        if (holding) {
            pf[2].fd = out0;
            pf[2].events = POLLOUT;
            pf[2].revents = 0;
            pf[3].fd = out1;
            pf[3].events = POLLOUT;
            pf[3].revents = 0;
            np = 4;
        }
        poll(pf, np, 20);
    }
    free(src0);
    free(src1);
    free(dst0);
    free(dst1);
    free(alt0);
    free(alt1);
    return 0;
}


void ego_render_xyz(uint8_t *out, int xw, int xh, const uint8_t *disp,
                    int bw, int bh, const uint8_t *lut_y, const uint8_t *lut_u,
                    const uint8_t *lut_v, int nd) {
    const int ysize = xw * xh;
    memset(out, 16, (size_t)ysize);
    uint8_t *uv = out + ysize;
    const int uvn = ysize / 2;
    for (int i = 0; i < uvn; i += 2) {
        uv[i] = 128;
        uv[i + 1] = 110;
    }
    const int uw = xw / 2;
    uint8_t *y = out;
    for (int j = 0; j < bh; j++) {
        for (int i = 0; i < bw; i++) {
            const int d = disp[j * bw + i];
            if (d < 2 || d >= nd) {
                continue;
            }
            const int u = 24 + i * (xw - 48) / bw + ((i - bw / 2) * d) / 16;
            const int v = 8 + j * (xh - 24) / bh + d * 2;
            if (u < 1 || v < 1 || u >= xw - 2 || v >= xh - 2) {
                continue;
            }
            const uint8_t yy = lut_y[d];
            const uint8_t uu = lut_u[d];
            const uint8_t vv = lut_v[d];
            y[v * xw + u] = yy;
            y[v * xw + u + 1] = yy;
            y[(v + 1) * xw + u] = yy;
            y[(v + 1) * xw + u + 1] = yy;
            const int up = (v / 2) * uw + (u / 2);
            uv[up * 2] = uu;
            uv[up * 2 + 1] = vv;
        }
    }
}

/* CIF compact RAW10 (LE 40-bit) GRBG → 90° CCW NV12 (1400×1600 from 1600×1400). */
void ego_raw10_color_nv12(const uint8_t *raw, int stride, int sw, int sh,
                          uint8_t *nv12, const uint8_t *lut_r,
                          const uint8_t *lut_g, const uint8_t *lut_b) {
    const int dw = sh;
    uint8_t *y = nv12;
    uint8_t *uv = nv12 + (size_t)dw * (size_t)sw;
    const int uw = dw / 2;

    for (int sy = 0; sy + 1 < sh; sy += 2) {
        const uint8_t *row0 = raw + (size_t)sy * (size_t)stride;
        const uint8_t *row1 = raw + (size_t)(sy + 1) * (size_t)stride;
        for (int sx = 0; sx + 3 < sw; sx += 4) {
            const uint8_t *p = row0 + (sx >> 2) * 5;
            const uint8_t *q = row1 + (sx >> 2) * 5;
            const int g1 = lut_g[p[0] | ((p[1] & 3) << 8)];
            const int r0 = lut_r[(p[1] >> 2) | ((p[2] & 15) << 6)];
            const int g3 = lut_g[(p[2] >> 4) | ((p[3] & 63) << 4)];
            const int r1 = lut_r[(p[3] >> 6) | (p[4] << 2)];
            const int b0 = lut_b[q[0] | ((q[1] & 3) << 8)];
            const int g2 = lut_g[(q[1] >> 2) | ((q[2] & 15) << 6)];
            const int b1 = lut_b[(q[2] >> 4) | ((q[3] & 63) << 4)];
            const int g4 = lut_g[(q[3] >> 6) | (q[4] << 2)];
            const int ga = (g1 + g2) >> 1;
            const int gb = (g3 + g4) >> 1;
            /* dest[sw-1-x][y] = src[y][x]  (90° CCW) */
            y[(size_t)(sw - 1 - sx) * (size_t)dw + (size_t)sy] =
                (uint8_t)((r0 + g1 + g1 + b0) >> 2);
            y[(size_t)(sw - 2 - sx) * (size_t)dw + (size_t)sy] =
                (uint8_t)((r0 + ga + ga + b0) >> 2);
            y[(size_t)(sw - 1 - sx) * (size_t)dw + (size_t)(sy + 1)] =
                (uint8_t)((r0 + ga + ga + b0) >> 2);
            y[(size_t)(sw - 2 - sx) * (size_t)dw + (size_t)(sy + 1)] =
                (uint8_t)((r0 + g2 + g2 + b0) >> 2);
            y[(size_t)(sw - 3 - sx) * (size_t)dw + (size_t)sy] =
                (uint8_t)((r1 + g3 + g3 + b1) >> 2);
            y[(size_t)(sw - 4 - sx) * (size_t)dw + (size_t)sy] =
                (uint8_t)((r1 + gb + gb + b1) >> 2);
            y[(size_t)(sw - 3 - sx) * (size_t)dw + (size_t)(sy + 1)] =
                (uint8_t)((r1 + gb + gb + b1) >> 2);
            y[(size_t)(sw - 4 - sx) * (size_t)dw + (size_t)(sy + 1)] =
                (uint8_t)((r1 + g4 + g4 + b1) >> 2);
            const int u0 = 128 + ((b0 - ga) >> 1);
            const int v0 = 128 + ((r0 - ga) >> 1);
            const int u1 = 128 + ((b1 - gb) >> 1);
            const int v1 = 128 + ((r1 - gb) >> 1);
            const int p0 = (((sw - 2 - sx) >> 1) * uw + (sy >> 1)) * 2;
            const int p1 = (((sw - 4 - sx) >> 1) * uw + (sy >> 1)) * 2;
            uv[p0] = (uint8_t)(u0 < 0 ? 0 : u0 > 255 ? 255 : u0);
            uv[p0 + 1] = (uint8_t)(v0 < 0 ? 0 : v0 > 255 ? 255 : v0);
            uv[p1] = (uint8_t)(u1 < 0 ? 0 : u1 > 255 ? 255 : u1);
            uv[p1 + 1] = (uint8_t)(v1 < 0 ? 0 : v1 > 255 ? 255 : v1);
        }
    }
    /* Dummy / buffer rows after 90° CCW become a solid white right band. */
    int good = dw - 1;
    while (good >= 0) {
        int sat = 0, n = 0;
        for (int r = 0; r < sw; r += 16) {
            sat += y[(size_t)r * (size_t)dw + (size_t)good] > 248;
            n++;
        }
        if (sat < n - 1)
            break;
        good--;
    }
    if (good >= 0 && good < dw - 1) {
        for (int c = good + 1; c < dw; c++) {
            for (int r = 0; r < sw; r++)
                y[(size_t)r * (size_t)dw + (size_t)c] =
                    y[(size_t)r * (size_t)dw + (size_t)good];
        }
        const int gc = good & ~1;
        for (int r = 0; r < sw; r += 2) {
            const int src = ((r >> 1) * uw + (gc >> 1)) * 2;
            for (int c = gc + 2; c < dw; c += 2) {
                const int dst = ((r >> 1) * uw + (c >> 1)) * 2;
                uv[dst] = uv[src];
                uv[dst + 1] = uv[src + 1];
            }
        }
    }
}
