// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// fifo.c: Cross-thread SDR to demodulator FIFO support
//
// Copyright (c) 2020 FlightAware LLC
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.
//
// This file is distributed in the hope that it will be useful, but
// WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.

#include "fifo.h"
#include "util.h"

#include <stdlib.h>
#include <stdio.h>
#include <errno.h>
#include <string.h>
#include <pthread.h>
#include <assert.h>

static pthread_mutex_t fifo_mutex = PTHREAD_MUTEX_INITIALIZER;        // mutex protecting the queues
static pthread_cond_t fifo_notempty_cond = PTHREAD_COND_INITIALIZER;  // condition used to signal FIFO-not-empty
static pthread_cond_t fifo_empty_cond = PTHREAD_COND_INITIALIZER;     // condition used to signal FIFO-empty
static pthread_cond_t fifo_free_cond = PTHREAD_COND_INITIALIZER;      // condition used to signal freelist-not-empty

// One queue per receiver. Producers use the queue that fifo_select() chose for their thread,
// the demodulator takes buffers from all of them
struct fifo {
    struct mag_buf *head;           // head of queued buffers awaiting demodulation
    struct mag_buf *tail;           // tail of queued buffers awaiting demodulation
    struct mag_buf *freelist;       // freelist of preallocated buffers
    unsigned overlap_length;        // desired overlap size in samples (size of overlap_buffer)
    uint16_t *overlap_buffer;       // buffer used to save overlapping data
    struct fifo *next;              // next receiver's queue
};

static struct fifo *fifos;          // all queues, in order of creation
static __thread struct fifo *selected;
static bool fifo_halted;            // true if the queues have been halted
unsigned fifo_values_per_sample = 1;

static inline struct fifo *fifo_current()
{
    return selected ? selected : fifos;
}

void fifo_select(struct fifo *f)
{
    selected = f;
}

// Create the queue structures. Not threadsafe.
struct fifo *fifo_create(unsigned buffer_count, unsigned buffer_size, unsigned dtype_iq, unsigned overlap)
{
    const unsigned esize = dtype_iq ? 2 : 1;
    fifo_values_per_sample = esize;

    struct fifo *f = calloc(1, sizeof(*f));
    if (!f)
        return NULL;

    struct fifo **last = &fifos;
    while (*last)
        last = &(*last)->next;
    *last = f;

    if (!(f->overlap_buffer = calloc(overlap, sizeof(f->overlap_buffer[0]) * esize)))
        goto nomem;

    f->overlap_length = overlap;

    for (unsigned i = 0; i < buffer_count; ++i) {
        struct mag_buf *newbuf;
        if (!(newbuf = calloc(1, sizeof(*newbuf)))) {
            goto nomem;
        }

        if (!(newbuf->data = calloc(buffer_size, sizeof(newbuf->data[0])*esize))) {
            free(newbuf);
            goto nomem;
        }

        newbuf->totalLength = buffer_size;
        newbuf->fifo = f;
        newbuf->next = f->freelist;
        f->freelist = newbuf;
    }

    return f;

 nomem:
    fifo_destroy();
    return NULL;
}

static void free_buffer_list(struct mag_buf *head)
{
    while (head) {
        struct mag_buf *next = head->next;
        free(head->data);
        free(head);
        head = next;
    }
}

void fifo_destroy()
{
    while (fifos) {
        struct fifo *f = fifos;
        fifos = f->next;
        free_buffer_list(f->head);
        free_buffer_list(f->freelist);
        free(f->overlap_buffer);
        free(f);
    }
}

void fifo_drain()
{
    struct fifo *f = fifo_current();
    pthread_mutex_lock(&fifo_mutex);
    while (f->head && !fifo_halted) {
        pthread_cond_wait(&fifo_empty_cond, &fifo_mutex);
    }
    pthread_mutex_unlock(&fifo_mutex);
}

void fifo_halt()
{
    pthread_mutex_lock(&fifo_mutex);

    // Drain all enqueued buffers to the freelist
    for (struct fifo *f = fifos; f; f = f->next) {
        while (f->head) {
            struct mag_buf *freebuf = f->head;
            f->head = freebuf->next;

            freebuf->next = f->freelist;
            f->freelist = freebuf;
        }
        f->tail = NULL;
    }

    fifo_halted = true;

    // wake all waiters
    pthread_cond_broadcast(&fifo_notempty_cond);
    pthread_cond_broadcast(&fifo_empty_cond);
    pthread_cond_broadcast(&fifo_free_cond);
    pthread_mutex_unlock(&fifo_mutex);
}

struct mag_buf *fifo_acquire(uint32_t timeout_ms)
{
    struct fifo *f = fifo_current();
    struct timespec deadline;
    if (timeout_ms)
        get_deadline(timeout_ms, &deadline);

    pthread_mutex_lock(&fifo_mutex);

    struct mag_buf *result = NULL;
    while (!fifo_halted && !f->freelist) {
        if (!timeout_ms) {
            // Non-blocking
            goto done;
        }

        // No free buffers, wait for one
        int err = pthread_cond_timedwait(&fifo_free_cond, &fifo_mutex, &deadline);
        if (err) {
            if (err != ETIMEDOUT) {
                fprintf(stderr, "fifo_acquire: pthread_cond_timedwait unexpectedly returned %s\n", strerror(err));
            }

            goto done; // done waiting
        }
    }

    if (!fifo_halted) {
        result = f->freelist;
        f->freelist = result->next;

        result->overlap = f->overlap_length;
        result->validLength = result->overlap;
        result->sampleTimestamp = 0;
        result->sysTimestamp = 0;
        result->flags = 0;
        result->mean_level = 0;
        result->mean_power = 0;
        result->dropped = 0;
        result->next = NULL;
    }

 done:
    pthread_mutex_unlock(&fifo_mutex);
    return result;
}

void fifo_enqueue(struct mag_buf *buf)
{
    struct fifo *f = buf->fifo;
    assert(buf->validLength <= buf->totalLength);
    assert(buf->validLength >= f->overlap_length);

    pthread_mutex_lock(&fifo_mutex);

    if (fifo_halted) {
        // Shutting down, just return the buffer to the freelist.
        buf->next = f->freelist;
        f->freelist = buf;
        goto done;
    }

    // Populate the overlap region
    const size_t overlap_bytes = f->overlap_length * fifo_values_per_sample * sizeof(buf->data[0]);
    if (buf->flags & MAGBUF_DISCONTINUOUS) {
        // This buffer is discontinuous to the previous, so the overlap region is not valid; zero it out
        memset(buf->data, 0, overlap_bytes);
    } else {
        memcpy(buf->data, f->overlap_buffer, overlap_bytes);
    }

    // Save the tail of the buffer for next time
    memcpy(f->overlap_buffer, magbuf_sample(buf, buf->validLength - f->overlap_length), overlap_bytes);

    // enqueue and tell the main thread
    buf->next = NULL;
    if (!f->head) {
        f->head = f->tail = buf;
        pthread_cond_signal(&fifo_notempty_cond);
    } else {
        f->tail->next = buf;
        f->tail = buf;
    }

 done:
    pthread_mutex_unlock(&fifo_mutex);
}

// The queue whose first buffer is the oldest, or NULL if they're all empty
static struct fifo *fifo_oldest()
{
    struct fifo *best = NULL;
    for (struct fifo *f = fifos; f; f = f->next) {
        if (f->head && (!best || f->head->sysTimestamp < best->head->sysTimestamp))
            best = f;
    }
    return best;
}

struct mag_buf *fifo_dequeue(uint32_t timeout_ms)
{
    struct timespec deadline;
    if (timeout_ms)
        get_deadline(timeout_ms, &deadline);

    pthread_mutex_lock(&fifo_mutex);

    struct mag_buf *result = NULL;
    struct fifo *f;
    while (!(f = fifo_oldest()) && !fifo_halted) {
        if (!timeout_ms) {
            // Non-blocking
            goto done;
        }

        // No data pending, wait for some
        int err = pthread_cond_timedwait(&fifo_notempty_cond, &fifo_mutex, &deadline);
        if (err) {
            if (err != ETIMEDOUT) {
                fprintf(stderr, "fifo_dequeue: pthread_cond_timedwait unexpectedly returned %s\n", strerror(err));
            }

            goto done; // done waiting
        }
    }

    if (!fifo_halted) {
        result = f->head;
        f->head = result->next;
        result->next = NULL;
        if (!f->head) {
            f->tail = NULL;
            pthread_cond_broadcast(&fifo_empty_cond);
        }
    }

 done:
    pthread_mutex_unlock(&fifo_mutex);
    return result;
}

void fifo_release(struct mag_buf *buf)
{
    struct fifo *f = buf->fifo;
    pthread_mutex_lock(&fifo_mutex);
    if (!f->freelist)
        pthread_cond_broadcast(&fifo_free_cond);    // the waiters may use different queues
    buf->next = f->freelist;
    f->freelist = buf;
    pthread_mutex_unlock(&fifo_mutex);
}
