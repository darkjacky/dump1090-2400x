// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// repair2400x.benchmark.c: starch benchmarks for the DEMOD_2400X message timing, least certain
// bits and subtraction kernels
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dsp/helpers/demod2400x_dsp.h"

// Random message and log powers
static void repair_make(uint8_t *u, uint8_t *msg)
{
    srand(5);
    for (int k = 0; k < 14; ++k)
        msg[k] = (uint8_t) (rand() >> 4);
    for (int k = 0; k < 2 * LONG_FRAME; ++k)
        u[k] = (uint8_t) (rand() >> 4);
}

void STARCH_BENCHMARK(timing_corr) (void)
{
    uint8_t u[2 * LONG_FRAME], msg[14];
    repair_make(u, msg);
    STARCH_BENCHMARK_RUN( timing_corr, u, msg, LONG_FRAME );
    STARCH_BENCHMARK_RUN( timing_corr, u, msg, SHORT_FRAME );
}

bool STARCH_BENCHMARK_VERIFY(timing_corr) (const uint8_t *u, const uint8_t *msg, int bits)
{
    // Nothing is stored, so compare all implementations with random data here
    uint8_t v[2 * LONG_FRAME], m[14];
    for (int k = 0; k < 14; ++k)
        m[k] = msg[k];
    for (int n = 0; n < 200; ++n) {
        for (int k = 0; k < 2 * bits; ++k)
            v[k] = n ? (uint8_t) (rand() >> 4) : u[k];
        const int32_t want = starch_timing_corr_generic_generic(v, m, bits);
        for (starch_timing_corr_regentry *e = starch_timing_corr_registry; e->name; ++e) {
            if (e->flavor_supported && !e->flavor_supported())
                continue;
            const int32_t got = e->callable(v, m, bits);
            if (got != want) {
                fprintf(stderr, "verification failed: %s gives %d, expected %d\n", e->name, (int) got, (int) want);
                return false;
            }
        }
    }
    return true;
}

void STARCH_BENCHMARK(weakest_bits) (void)
{
    uint8_t u[2 * LONG_FRAME], msg[14];
    int bit[16], c[16];
    repair_make(u, msg);
    STARCH_BENCHMARK_RUN( weakest_bits, u, msg, LONG_FRAME, 16, bit, c );
    STARCH_BENCHMARK_RUN( weakest_bits, u, msg, SHORT_FRAME, 10, bit, c );
}

bool STARCH_BENCHMARK_VERIFY(weakest_bits) (const uint8_t *u, const uint8_t *msg, int bits, int want, int *bit, int *c)
{
    int rbit[16], rc[16];
    starch_weakest_bits_generic_generic(u, msg, bits, want, rbit, rc);
    const bool okay = !memcmp(bit, rbit, want * sizeof(*bit)) && !memcmp(c, rc, want * sizeof(*c));
    if (!okay)
        fprintf(stderr, "verification failed: other bits or costs\n");
    memset(bit, 0, 16 * sizeof(*bit));
    memset(c, 0, 16 * sizeof(*c));
    return okay;
}

#define SUBTRACT_LEN 400

void STARCH_BENCHMARK(subtract_frame) (void)
{
    // A message with a carrier offset, with some noise
    static int16_t iq[2 * SUBTRACT_LEN], out[2 * SUBTRACT_LEN];
    uint8_t u[2 * LONG_FRAME], msg[14];
    float left = 0;
    repair_make(u, msg);
    for (int n = 0; n < SUBTRACT_LEN; ++n) {
        const int tick = 5 * n - 5 * 60;
        double a = 0;
        if (tick >= 0 && tick < 12 * LONG_FRAME) {
            const int b = tick / 12, one = (msg[b >> 3] >> (7 - (b & 7))) & 1;
            a = (tick % 12 < 6) == one ? 900 : 0;
        }
        iq[2 * n] = (int16_t) (a * cos(0.1 * n) + rand() % 21 - 10);
        iq[2 * n + 1] = (int16_t) (a * sin(0.1 * n) + rand() % 21 - 10);
    }
    memset(out, 0, sizeof(out));
    STARCH_BENCHMARK_RUN( subtract_frame, iq, out, SUBTRACT_LEN, 5 * 60 + 16, msg, LONG_FRAME, 1, &left );
}

// In floating point, so the last digit can differ
bool STARCH_BENCHMARK_VERIFY(subtract_frame) (const int16_t *iq, int16_t *result, int len, int start, const uint8_t *msg, int bits, int preamble, float *left)
{
    static int16_t ref[2 * SUBTRACT_LEN];
    float ref_left = 0;
    bool okay = true;
    memset(ref, 0, sizeof(ref));
    if (!starch_subtract_frame_generic_generic(iq, ref, len, start, msg, bits, preamble, &ref_left)) {
        fprintf(stderr, "verification failed: nothing was subtracted\n");
        okay = false;
    }
    for (int k = 0; okay && k < 2 * len; ++k) {
        if (abs(result[k] - ref[k]) > 1) {
            fprintf(stderr, "verification failed: result[%d]=%d, expected %d\n", k, result[k], ref[k]);
            okay = false;
        }
    }
    if (okay && fabsf(*left - ref_left) > 0.01f * ref_left + 1) {
        fprintf(stderr, "verification failed: left=%f, expected %f\n", (double) *left, (double) ref_left);
        okay = false;
    }
    memset(result, 0, 2 * (size_t) len * sizeof(*result));
    *left = 0;
    return okay;
}
