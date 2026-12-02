/* Scale a camera NV12 buffer with the hardware 2D block. The CPU copy of a
 * full 1920x1200 frame was taking longer than one 60 fps picture. */
#include <fcntl.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

typedef struct {
    unsigned char raw[96];
} rga_buf;

extern unsigned _Z15importbuffer_fdii(int fd, int size);
extern unsigned _Z24importbuffer_virtualaddrPvi(void *addr, int size);
extern int releasebuffer_handle(unsigned handle);
extern rga_buf wrapbuffer_handle_t(unsigned handle, int width, int height, int wstride, int hstride, int format);
extern int imresize_t(const rga_buf *src, rga_buf *dst, double fx, double fy, int interpolation, int sync);

enum { NV12 = 0x0a00, HANDLES = 16 };

static int have_fd[HANDLES];
static unsigned have_handle[HANDLES];
static void *dst_mem[2];
static unsigned dst_handle[2];
static int dst_w[2];
static int dst_h[2];
static pthread_mutex_t scale_lock = PTHREAD_MUTEX_INITIALIZER;

static unsigned dest_for(int eye, int dw, int dh, int dst_size) {
    int slot = eye & 1;
    if (dst_handle[slot] && dst_w[slot] == dw && dst_h[slot] == dh) {
        return dst_handle[slot];
    }
    if (dst_handle[slot]) {
        releasebuffer_handle(dst_handle[slot]);
        free(dst_mem[slot]);
        dst_handle[slot] = 0;
        dst_mem[slot] = NULL;
    }
    void *mem = NULL;
    if (posix_memalign(&mem, 64, (size_t)dst_size) != 0 || !mem) {
        return 0;
    }
    unsigned handle = _Z24importbuffer_virtualaddrPvi(mem, dst_size);
    if (!handle) {
        free(mem);
        return 0;
    }
    dst_mem[slot] = mem;
    dst_handle[slot] = handle;
    dst_w[slot] = dw;
    dst_h[slot] = dh;
    return handle;
}

static unsigned handle_for(int fd, int size) {
    int i;
    int free_slot = -1;
    for (i = 0; i < HANDLES; i++) {
        if (have_fd[i] == fd && have_handle[i]) {
            return have_handle[i];
        }
        if (free_slot < 0 && !have_fd[i]) {
            free_slot = i;
        }
    }
    if (free_slot < 0) {
        free_slot = 0;
    }
    unsigned handle = _Z15importbuffer_fdii(fd, size);
    if (!handle) {
        return 0;
    }
    have_fd[free_slot] = fd;
    have_handle[free_slot] = handle;
    return handle;
}

int ego_scale_nv12(int src_fd, int src_size, int sw, int sh, void *dst, int dw, int dh, int eye) {
    if (src_fd < 0 || !dst || sw < 2 || sh < 2 || dw < 2 || dh < 2) {
        return -1;
    }
    if ((sw | sh | dw | dh) & 1) {
        return -1;
    }
    int dst_size = dw * dh * 3 / 2;
    pthread_mutex_lock(&scale_lock);
    unsigned src_h = handle_for(src_fd, src_size);
    unsigned dst_h = dest_for(eye, dw, dh, dst_size);
    void *aligned = dst_mem[eye & 1];
    pthread_mutex_unlock(&scale_lock);
    if (!src_h || !dst_h || !aligned) {
        return -2;
    }
    rga_buf src = wrapbuffer_handle_t(src_h, sw, sh, sw, sh, NV12);
    rga_buf out = wrapbuffer_handle_t(dst_h, dw, dh, dw, dh, NV12);
    int rc = imresize_t(&src, &out, (double)dw / (double)sw, (double)dh / (double)sh, 0, 1);
    if (rc > 0) {
        memcpy(dst, aligned, (size_t)dst_size);
    }
    return rc;
}
