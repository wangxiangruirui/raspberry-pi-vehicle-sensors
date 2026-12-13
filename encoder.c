#define _POSIX_C_SOURCE 200809L
#include "vehicle_hw.h"
#include <errno.h>
#include <linux/gpio.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/prctl.h>
#include <time.h>
#include <unistd.h>

struct Encoder {
    int fd;
    pthread_t worker;
    atomic_bool stop;
    atomic_int error;
    pthread_mutex_t lock;
    int64_t position;
    uint64_t total, samples, invalid;
};

int quadrature_advance(Quadrature *q, unsigned state)
{
    static const int step[] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};
    unsigned previous = q->state;
    q->state = state;
    if ((previous ^ state) == 3)
        q->partial = 0;
    q->partial += step[previous * 4 + state];
    if (abs(q->partial) < 4)
        return 0;
    int direction = q->partial / 4;
    q->partial = 0;
    return direction;
}

static uint64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

static void *sample(void *arg)
{
    Encoder *e = arg;
    struct gpio_v2_line_values v = {.mask = 7};
    Quadrature q = {0};
    uint64_t next = now_ns(), switched = next, samples = 0;
    unsigned prev = 0;
    bool released = false;
    /* Keep the three inputs in one snapshot. No per-edge interrupts or Python GIL. */
    prctl(PR_SET_TIMERSLACK, 1UL, 0UL, 0UL, 0UL);
    while (!atomic_load(&e->stop)) {
        if (ioctl(e->fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &v) < 0) {
            if (errno == EINTR)
                continue;
            atomic_store(&e->error, errno);
            break;
        }
        uint64_t now = now_ns();
        unsigned bits = v.bits & 7;
        if (!samples) {
            prev = bits;
            q.state = bits & 3;
        }
        ++samples;
        if ((prev ^ bits) & 4)
            switched = now;
        bool reset = false;
        if (now - switched >= 30000000) {
            reset = released && !(bits & 4);
            released = (bits & 4) != 0;
        }
        /* Require two consecutive equal samples on each channel independently. */
        unsigned stable = ~(bits ^ prev) & 3;
        unsigned state = (bits & stable) | (q.state & ~stable);
        prev = bits;
        bool invalid = (q.state ^ state) == 3;
        int step = quadrature_advance(&q, state);
        if (reset || step || invalid || samples % 100 == 0) {
            pthread_mutex_lock(&e->lock);
            e->samples = samples;
            e->invalid += invalid;
            if (reset) {
                e->total = 0;
                e->position = q.partial = 0;
            } else if (step) {
                e->position += step;
                ++e->total;
            }
            pthread_mutex_unlock(&e->lock);
        }
        next += 50000;
        if (next <= now)
            next = now + 50000;
        struct timespec wake = {.tv_sec = next / 1000000000, .tv_nsec = next % 1000000000};
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wake, NULL);
    }
    return NULL;
}

Encoder *encoder_open(int chip)
{
    struct gpio_v2_line_request request = {
        .offsets = {5, 6, 13}, .num_lines = 3, .consumer = "vehicle-encoder",
        .config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_PULL_UP,
    };
    Encoder *e = calloc(1, sizeof *e);
    if (!e)
        return NULL;
    if (ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &request) < 0) {
        free(e);
        return NULL;
    }
    e->fd = request.fd;
    atomic_init(&e->stop, false);
    atomic_init(&e->error, 0);
    int error = pthread_mutex_init(&e->lock, NULL);
    if (!error) {
        error = pthread_create(&e->worker, NULL, sample, e);
        if (!error)
            return e;
        pthread_mutex_destroy(&e->lock);
    }
    close(e->fd);
    free(e);
    errno = error;
    return NULL;
}

int encoder_read(Encoder *e, int64_t *position, uint64_t *total, uint64_t *stats)
{
    int error = atomic_load(&e->error);
    if (error) {
        errno = error;
        return -1;
    }
    pthread_mutex_lock(&e->lock);
    *position = e->position;
    *total = e->total;
    if (stats) {
        stats[0] = e->samples;
        stats[1] = e->invalid;
    }
    pthread_mutex_unlock(&e->lock);
    return 0;
}

void encoder_close(Encoder *e)
{
    if (e) {
        atomic_store(&e->stop, true);
        pthread_join(e->worker, NULL);
        pthread_mutex_destroy(&e->lock);
        close(e->fd);
        free(e);
    }
}
