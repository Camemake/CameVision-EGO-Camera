/* Frame pulse for both sensors. Runs outside Python so a pause in the
 * page cannot skip a pulse and drop a picture on both eyes. */
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <time.h>

static volatile uint32_t *sync_reg;
static volatile uint32_t *trig_reg;
static uint32_t sync_bits;
static uint32_t trig_bits;
static atomic_llong period_ns;
static atomic_int run_flag;
static pthread_t thread;
static int started;
static atomic_ullong pulse_seq;
static atomic_ullong ring_ns[128];

static void wr(volatile uint32_t *reg, uint32_t bits, uint32_t value) {
    *reg = (bits << 16) | (value & 0xFFFFu);
}

static void spin_ns(long ns) {
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (;;) {
        clock_gettime(CLOCK_MONOTONIC, &b);
        long dt = (long)(b.tv_sec - a.tv_sec) * 1000000000L + (long)(b.tv_nsec - a.tv_nsec);
        if (dt >= ns) {
            break;
        }
    }
}

static void *pulse_loop(void *arg) {
    (void)arg;
    struct sched_param sp;
    sp.sched_priority = 20;
    sched_setscheduler(0, SCHED_FIFO, &sp);
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    while (atomic_load(&run_flag)) {
        long long period = atomic_load(&period_ns);
        if (period < 1000000) {
            period = 16666667;
        }
        next.tv_nsec += (long)period;
        while (next.tv_nsec >= 1000000000L) {
            next.tv_sec += 1;
            next.tv_nsec -= 1000000000L;
        }
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        if (now.tv_sec > next.tv_sec || (now.tv_sec == next.tv_sec && now.tv_nsec > next.tv_nsec)) {
            next = now;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        if (!atomic_load(&run_flag)) {
            break;
        }
        wr(sync_reg, sync_bits, sync_bits);
        wr(trig_reg, trig_bits, trig_bits);
        struct timespec stamped;
        clock_gettime(CLOCK_MONOTONIC, &stamped);
        unsigned long long slot = atomic_load(&pulse_seq);
        unsigned long long ns = (unsigned long long)stamped.tv_sec * 1000000000ull + (unsigned long long)stamped.tv_nsec;
        atomic_store(&ring_ns[slot & 127u], ns);
        atomic_store(&pulse_seq, slot + 1);
        spin_ns(50000);
        wr(trig_reg, trig_bits, 0);
        wr(sync_reg, sync_bits, 0);
    }
    if (trig_reg) {
        wr(trig_reg, trig_bits, 0);
    }
    if (sync_reg) {
        wr(sync_reg, sync_bits, 0);
    }
    return NULL;
}

int ego_trig_start(void *sync, void *trig, unsigned sync_b, unsigned trig_b, long long period) {
    if (started) {
        atomic_store(&period_ns, period);
        return 0;
    }
    sync_reg = (volatile uint32_t *)sync;
    trig_reg = (volatile uint32_t *)trig;
    sync_bits = sync_b;
    trig_bits = trig_b;
    atomic_store(&period_ns, period);
    atomic_store(&run_flag, 1);
    if (pthread_create(&thread, NULL, pulse_loop, NULL) != 0) {
        atomic_store(&run_flag, 0);
        return -1;
    }
    started = 1;
    return 0;
}

void ego_trig_set_period(long long period) {
    atomic_store(&period_ns, period);
}

unsigned long long ego_trig_seq(void) {
    return atomic_load(&pulse_seq);
}

/* 1-based id of the pulse at or before frame_ns. 0 if this frame is before the ring. */
unsigned long long ego_trig_seq_at(long long frame_ns) {
    unsigned long long s = atomic_load(&pulse_seq);
    unsigned n = 128;
    long long best = -1;
    unsigned long long best_id = 0;
    if (s < n) {
        n = (unsigned)s;
    }
    for (unsigned i = 0; i < n; i++) {
        unsigned long long id = s - 1 - i;
        long long p = (long long)atomic_load(&ring_ns[id & 127u]);
        if (p > 0 && p <= frame_ns && p >= best) {
            best = p;
            best_id = id + 1;
        }
    }
    return best_id;
}

void ego_trig_stop(void) {
    if (!started) {
        return;
    }
    atomic_store(&run_flag, 0);
    pthread_join(thread, NULL);
    started = 0;
}
