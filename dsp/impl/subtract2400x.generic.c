// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// subtract2400x.generic.c: remove a decoded message from 2.4 MS/s I/Q samples
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

// The SIMD flavours are compiled with -ffast-math, so the compiler can use vectors for the sums

#include "airspy_coeffs.h"

#include <math.h>
#include <string.h>

#define MAX_SAMPLES 320
#define PULSE 12                        // samples that a pulse reaches
#define MAX_BYTES 14

// A 0.5 us pulse after the receive filter, for each position of the pulse relative to the samples
static float pulse_at[5][PULSE] __attribute__((aligned(16)));
static int ready;

// 5 bits last 12 samples, so all groups of 5 bits of a message start at the same place between
// samples: the sum of the pulses of each combination
#define GROUP 24
static float group_at[5][32][GROUP] __attribute__((aligned(16)));

static void makePulses(void)
{
    static const int sign[4] = { 1, -1, -1, 1 };        // undoes the mixer in the coefficients
    float h[48], sum = 0, pulse[60] = { 0 };
    for (int k = 0; k < 48; ++k)
        sum += h[k] = airspy_taps_12[0][k] * sign[k & 3];
    for (int n = 0; n < 53; ++n)
        for (int k = 0; k < 6; ++k)
            if (n >= k && n - k < 48)
                pulse[n] += h[n - k] / sum;
    for (int f = 0; f < 5; ++f)
        for (int k = 0; k < PULSE && 5 * k + f < 60; ++k)
            pulse_at[f][k] = pulse[5 * k + f];
}

// Add a pulse that starts at 'tick' (12 MHz, from sample 0 of t)
static inline void addPulse(float * restrict t, int tick)
{
    const int s = (tick + 4) / 5;
    const float * restrict p = pulse_at[s * 5 - tick];
    for (int k = 0; k < PULSE; ++k)
        t[s + k] += p[k];
}

static void makeGroups(void)
{
    makePulses();
    for (int f = 0; f < 5; ++f)
        for (int m = 0; m < 32; ++m) {
            float t[GROUP + PULSE] = { 0 };
            for (int i = 0; i < 5; ++i)
                addPulse(t, f + 12 * i + 6 * !((m >> (4 - i)) & 1));
            memcpy(group_at[f][m], t, sizeof(group_at[f][m]));
        }
    ready = 1;
}

// Fit t, at a few delays, to the samples (already without their frequency offset) and get the fit
static void fit(const float * restrict t, const float * restrict re, const float * restrict im, int n,
                float * restrict fr, float * restrict fi)
{
    // t is a real signal, so its autocorrelation is all that the equations need
    float a0 = 1e-6f, a1 = 0, a2 = 0, r[3] = { 0 }, q[3] = { 0 };
    for (int i = 0; i < n; ++i) {
        a0 += t[i] * t[i];
        a1 += t[i] * t[i + 1];
        a2 += t[i] * t[i + 2];
    }
    for (int i = 0; i < n; ++i) {
        r[0] += t[i - 1] * re[i]; q[0] += t[i - 1] * im[i];
        r[1] += t[i] * re[i];     q[1] += t[i] * im[i];
        r[2] += t[i + 1] * re[i]; q[2] += t[i + 1] * im[i];
    }
    // [a0 a1 a2; a1 a0 a1; a2 a1 a0] x = r: split in the sum and the difference of the outer ones
    a0 *= 1.001f;
    float x[3], y[3];
    const float det = (a0 + a2) * a0 - 2 * a1 * a1;
#define SOLVE(x, r) do { \
        const float s_ = r[0] + r[2], d_ = (r[0] - r[2]) / (a0 - a2); \
        const float so_ = (a0 * s_ - 2 * a1 * r[1]) / det; \
        x[1] = ((a0 + a2) * r[1] - a1 * s_) / det; \
        x[0] = (so_ + d_) / 2; x[2] = (so_ - d_) / 2; \
    } while (0)
    SOLVE(x, r);
    SOLVE(y, q);
    for (int i = 0; i < n; ++i) {
        fr[i] = x[0] * t[i - 1] + x[1] * t[i] + x[2] * t[i + 1];
        fi[i] = y[0] * t[i - 1] + y[1] * t[i] + y[2] * t[i + 1];
    }
}

// re + j im times exp(j (phase + w i))
static inline void rotate(float * restrict re, float * restrict im, int n, float phase, float w)
{
    float c[8], s[8];
    for (int k = 0; k < 8; ++k) {
        c[k] = cosf(phase + w * k);
        s[k] = sinf(phase + w * k);
    }
    const float dc = cosf(8 * w), ds = sinf(8 * w);
    for (int i = 0; i < n; i += 8) {            // the arrays have room for this
        for (int k = 0; k < 8; ++k) {
            const float a = re[i + k], b = im[i + k];
            re[i + k] = a * c[k] - b * s[k];
            im[i + k] = a * s[k] + b * c[k];
            const float u = c[k];
            c[k] = u * dc - s[k] * ds;
            s[k] = u * ds + s[k] * dc;
        }
    }
}

// Frequency (radians per value) of zr + j zi, from the phase between values that are further and
// further apart. *coherence: 1 for a pure carrier
static float frequency(const float * restrict zr, const float * restrict zi, int n, float *coherence)
{
    float w = 0;
    for (int lag = 1; lag <= n / 2; lag *= 3) {
        float c = 0, s = 0;
        for (int i = 0; i < n - lag; ++i) {
            c += zr[i + lag] * zr[i] + zi[i + lag] * zi[i];
            s += zi[i + lag] * zr[i] - zr[i + lag] * zi[i];
        }
        const float phase = atan2f(s, c), expected = w * lag;
        const float turns = rintf((expected - phase) / (2 * (float) M_PI));
        w = (phase + turns * 2 * (float) M_PI) / lag;
    }
    float r[80], q[80], p = 1e-9f, c = 0, s = 0;
    memcpy(r, zr, n * sizeof(float));
    memcpy(q, zi, n * sizeof(float));
    rotate(r, q, n, 0, -w);
    for (int i = 0; i < n; ++i) {
        c += r[i];
        s += q[i];
        p += r[i] * r[i] + q[i] * q[i];
    }
    *coherence = (c * c + s * s) / (p * n);
    return w;
}

// Subtract a message from len I/Q pairs at iq; only the changed ones are stored in 'result', which
// can be the same array. 'start' is where its data bits start, in 12 MHz samples (5 for
// each pair); with 'preamble', the pulses before that are removed too. *left gets the mean power
// that is left. Returns 0 if it doesn't fit in the samples, or isn't there
int STARCH_IMPL(subtract_frame, generic) (const int16_t *iq, int16_t *result, int len, int start, const uint8_t *msg, int bits, int preamble, float *left)
{
    if (!ready)
        makeGroups();

    const int lead = preamble ? 24 : 5;                 // samples before the data
    const int first = (start + 5000) / 5 - 1000 - lead, n = lead + bits * 12 / 5 + 6;
    if (first < 0 || first + n > len)
        return 0;

    // Without the data and the preamble's pulses, as real signals
    float data[MAX_SAMPLES + 32], pre[64] = { 0 }, * const t = data + 8, * const tp = pre + 8;
    memset(data, 0, (n + 32) * sizeof(float));
    const int tick = start - 24 - 5 * first;            // the filter's delay is 24
    int done = 0;
    uint8_t m[MAX_BYTES + 1] = { 0 };
    memcpy(m, msg, bits / 8);
    for (; done + 5 <= bits; done += 5) {
        const int at = tick + 12 * done;
        const float * restrict g = group_at[at % 5][((m[done >> 3] << 8 | m[(done >> 3) + 1]) >> (11 - (done & 7))) & 31];
        float * restrict o = t + at / 5;
        for (int k = 0; k < GROUP; ++k)
            o[k] += g[k];
    }
    for (int i = done; i < bits; ++i)
        addPulse(t, tick + 12 * i + 6 * !((msg[i >> 3] >> (7 - (i & 7))) & 1));

    float re[MAX_SAMPLES + 8], im[MAX_SAMPLES + 8], fr[MAX_SAMPLES + 8], fi[MAX_SAMPLES + 8];
    const int16_t *in = iq + 2 * first;
    for (int i = 0; i < n; ++i) {
        re[i] = in[2 * i];
        im[i] = in[2 * i + 1];
    }

    // Frequency, from sums of 4 samples
    float zr[80], zi[80], coherence;
    const int nz = (n - lead) / 4;
    for (int i = 0; i < nz; ++i) {
        const int k = lead + 4 * i;
        zr[i] = t[k] * re[k] + t[k + 1] * re[k + 1] + t[k + 2] * re[k + 2] + t[k + 3] * re[k + 3];
        zi[i] = t[k] * im[k] + t[k + 1] * im[k + 1] + t[k + 2] * im[k + 2] + t[k + 3] * im[k + 3];
    }
    const float w = frequency(zr, zi, nz, &coherence) / 4;
    if (coherence < 0.1f)
        return 0;

    rotate(re, im, n, 0, -w);
    fit(t, re, im, n, fr, fi);
    if (preamble) {
        // It can have another phase than the data
        static const int at[4] = { 0, 2, 7, 9 };
        float pr[40], pi[40];
        for (int i = 0; i < 4; ++i)
            addPulse(tp, tick + (at[i] - 16) * 6);
        const int np = 32;
        for (int i = 0; i < np; ++i) {
            pr[i] = re[i] - fr[i];
            pi[i] = im[i] - fi[i];
        }
        float gr[40], gi[40];
        fit(tp, pr, pi, np, gr, gi);
        for (int i = 0; i < np; ++i) {
            fr[i] += gr[i];
            fi[i] += gi[i];
        }
    }
    rotate(fr, fi, n, 0, w);

    int16_t *out = result + 2 * first;
    float power = 0;
    for (int i = 0; i < 2 * n; i += 2) {
        // Not above full scale (Q11), which the demodulator relies on
        float a = in[i] - fr[i / 2], b = in[i + 1] - fi[i / 2];
        a = a > 2047 ? 2047 : a < -2047 ? -2047 : a;
        b = b > 2047 ? 2047 : b < -2047 ? -2047 : b;
        power += a * a + b * b;
        out[i] = (int16_t) ((int) (a + 2048.5f) - 2048);         // rounded; the sum is positive
        out[i + 1] = (int16_t) ((int) (b + 2048.5f) - 2048);
    }
    *left = power / n;
    return 1;
}
