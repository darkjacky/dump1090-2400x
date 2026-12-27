// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// airspy.c: Airspy real samples to the I/Q the DEMOD_2400X demodulator uses
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

#include "airspy.h"
#include "airspy_coeffs.h"

#include <stdlib.h>
#include <string.h>

#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

// The signal is at a quarter of the ADC rate, so mixing it to 0 multiplies the samples by
// 1, -j, -1, j, ...: each one is needed for I or for Q only. Mixing, low-pass filter and
// decimation together then cost one multiplication per tap for each I/Q pair.

struct airspy_state {
    const int16_t *coeffs;      // taps for each phase
    unsigned taps, phases;
    unsigned step[3];           // ADC samples from output 'phase' to the next one
    unsigned phase;
    unsigned turn;              // position in the mixer's period of 4, at the next output
    unsigned skip;              // samples to skip before 'tail' or the next input starts
    unsigned ntail;             // samples kept from the last call, from the next output on
    uint16_t tail[AIRSPY_MAX_TAPS + 16];
};

struct airspy_state *airspyInit(int rate)
{
    struct airspy_state *s = calloc(1, sizeof(*s));
    if (!s)
        return NULL;

    switch (rate) {
#define SET(r, p, s0, s1, s2) \
        s->coeffs = airspy_taps_ ## r[0]; s->taps = sizeof(airspy_taps_ ## r[0]) / sizeof(int16_t); s->phases = p; \
        s->step[0] = s0; s->step[1] = s1; s->step[2] = s2
    case 12: SET(12, 1, 5, 5, 5);  break;
    case 20: SET(20, 3, 8, 8, 9);  break;       // 25 samples for 3 outputs
    case 24: SET(24, 1, 10, 10, 10); break;
#undef SET
    default:
        free(s);
        return NULL;
    }
    return s;
}

void airspyFree(struct airspy_state *s)
{
    free(s);
}

unsigned airspyInputFor(const struct airspy_state *s, unsigned n)
{
    // Outputs are never closer than step[0]
    return n * s->step[0];
}

static inline int16_t clamp12(int32_t v)
{
    return (int16_t) (v > 2047 ? 2047 : v < -2048 ? -2048 : v);
}

// Even taps give I, odd taps give Q. Unsigned 12-bit samples are the same as signed ones
static inline __attribute__((always_inline))
void filterOne(const uint16_t * restrict x, const int16_t * restrict c, unsigned taps, int32_t *re, int32_t *im)
{
#ifdef __ARM_NEON
    // The products alternate between I and Q, and so do the lanes of the sums
    const int16x8_t v0 = vld1q_s16((const int16_t *) x), c0 = vld1q_s16(c);
    int32x4_t a = vmull_s16(vget_low_s16(v0), vget_low_s16(c0)), b = vmull_s16(vget_high_s16(v0), vget_high_s16(c0));
    for (unsigned k = 8; k < taps; k += 8) {
        const int16x8_t v = vld1q_s16((const int16_t *) x + k), d = vld1q_s16(c + k);
        a = vmlal_s16(a, vget_low_s16(v), vget_low_s16(d));
        b = vmlal_s16(b, vget_high_s16(v), vget_high_s16(d));
    }
    a = vaddq_s32(a, b);
    const int32x2_t s = vrshr_n_s32(vadd_s32(vget_low_s32(a), vget_high_s32(a)), AIRSPY_SHIFT);
    *re = vget_lane_s32(s, 0);
    *im = vget_lane_s32(s, 1);
#else
    int32_t r = 1 << (AIRSPY_SHIFT - 1), i = r;
    for (unsigned k = 0; k < taps; k += 2) {
        r += (int16_t) x[k] * c[k];
        i += (int16_t) x[k + 1] * c[k + 1];
    }
    *re = r >> AIRSPY_SHIFT;
    *im = i >> AIRSPY_SHIFT;
#endif
}

// All outputs whose first tap is before 'end' and that fit in the n samples at x. Returns the
// position of the next output's first tap (can be more than n)
static inline __attribute__((always_inline))
unsigned filterRun(struct airspy_state *s, const uint16_t * restrict x, unsigned pos, unsigned end, unsigned n,
                   int16_t ** restrict outp, unsigned taps, unsigned phases)
{
    int16_t *out = *outp;
    unsigned phase = s->phase, turn = s->turn;

    while (pos < end && pos + taps <= n) {
        int32_t re, im;
        filterOne(x + pos, s->coeffs + phase * taps, taps, &re, &im);

        // Mixing: turn by 0, -90, 180 or 90 degrees
        switch (turn) {
        case 0: out[0] = clamp12(re);  out[1] = clamp12(im);  break;
        case 1: out[0] = clamp12(im);  out[1] = clamp12(-re); break;
        case 2: out[0] = clamp12(-re); out[1] = clamp12(-im); break;
        case 3: out[0] = clamp12(-im); out[1] = clamp12(re);  break;
        }
        out += 2;

        const unsigned step = s->step[phase];
        pos += step;
        turn = (turn + step) & 3;
        if (++phase == phases)
            phase = 0;
    }

    s->phase = phase;
    s->turn = turn;
    *outp = out;
    return pos;
}

static unsigned filter(struct airspy_state *s, const uint16_t *x, unsigned pos, unsigned end, unsigned n, int16_t **out)
{
    // Constant sizes let the compiler unroll the filter
    switch (s->taps) {
    case 48: return filterRun(s, x, pos, end, n, out, 48, 1);
    case 80: return filterRun(s, x, pos, end, n, out, 80, 3);
    default: return filterRun(s, x, pos, end, n, out, 96, 1);
    }
}

unsigned airspyConvert(struct airspy_state *s, const uint16_t *in, unsigned n, int16_t *out)
{
    int16_t * const start = out;
    unsigned pos = s->skip;                     // of the next output in 'in'

    if (s->ntail) {
        // Outputs that start in the samples kept from the last call
        uint16_t join[2 * (AIRSPY_MAX_TAPS + 16)];
        const unsigned old = s->ntail, more = n < AIRSPY_MAX_TAPS + 16 ? n : AIRSPY_MAX_TAPS + 16;
        memcpy(join, s->tail, old * sizeof(*join));
        memcpy(join + old, in, more * sizeof(*join));
        pos = filter(s, join, 0, old, old + more, &out);
        if (pos < old) {
            // Still not enough for the next one: 'in' was short
            s->ntail = old + more - pos;
            memmove(s->tail, join + pos, s->ntail * sizeof(*join));
            return (unsigned) (out - start) / 2;
        }
        pos -= old;
    }

    pos = filter(s, in, pos, n, n, &out);
    s->ntail = pos < n ? n - pos : 0;
    s->skip = pos < n ? 0 : pos - n;
    memcpy(s->tail, in + n - s->ntail, s->ntail * sizeof(*in));
    return (unsigned) (out - start) / 2;
}

void airspyUnpack(const uint32_t *in, uint16_t *out, unsigned n)
{
    for (unsigned k = 0; k + 8 <= n; k += 8, in += 3, out += 8) {
        const uint32_t a = in[0], b = in[1], c = in[2];
        out[0] = (uint16_t) (a >> 20);
        out[1] = (uint16_t) ((a >> 8) & 0xfff);
        out[2] = (uint16_t) (((a & 0xff) << 4) | (b >> 28));
        out[3] = (uint16_t) ((b >> 16) & 0xfff);
        out[4] = (uint16_t) ((b >> 4) & 0xfff);
        out[5] = (uint16_t) (((b & 0xf) << 8) | (c >> 24));
        out[6] = (uint16_t) ((c >> 12) & 0xfff);
        out[7] = (uint16_t) (c & 0xfff);
    }
}
