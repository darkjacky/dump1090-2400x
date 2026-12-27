// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// repair2400x.generic.c: DEMOD_2400X message timing and least certain bits, plain C
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

#include "dsp/helpers/demod2400x_dsp.h"

#include <string.h>

// Sum of the magnitude differences of the chip pairs of a message at u, positive if the
// pulse is where the message has it. The magnitude is 2^(L / 16): the first 16 are kept as
// 16 bits, and shifted down with rounding
int32_t STARCH_IMPL(timing_corr, generic) (const uint8_t * restrict u, const uint8_t * restrict msg, int bits)
{
    static uint16_t mag[256];
    if (!mag[255])
        for (int l = 0; l < 256; l++) {
            const int n = 15 - l / 16;
            mag[l] = (uint16_t) ((timing_mag[l % 16] + ((1U << n) >> 1)) >> n);
        }
    int32_t corr = 0;
    for (int i = 0; i < bits; i++) {
        const int32_t sign = ((msg[i >> 3] >> (7 - (i & 7))) & 1) - 1;      // 0 for a 1, -1 for a 0
        const int32_t d = mag[u[2 * i]] - mag[u[2 * i + 1]];                // first chip - second
        corr += (d ^ sign) - sign;                                          // d or -d
    }
    return corr;
}

// The 'want' (up to 16) least certain bits of a frame in order, the first one first if they are
// equal, not looking at the DF. Their numbers go to 'bit' and their costs to 'c'
void STARCH_IMPL(weakest_bits, generic) (const uint8_t * restrict u, const uint8_t * restrict msg, int bits, int want, int * restrict bit, int * restrict c)
{
    // Cost of each bit
    uint8_t cost[LONG_FRAME];
    for (int b = 0; b < bits; b += 8) {
        const unsigned m = msg[b >> 3];
        for (int k = 0; k < 8; k++) {
            const uint8_t x = u[2 * (b + k)], y = u[2 * (b + k) + 1];
            const uint8_t d = x > y ? x - y : y - x;
            const uint8_t differs = (uint8_t) ((x > y) != ((m >> (7 - k)) & 1));
            cost[b + k] = differs ? d >> 2 : d;
        }
    }

    // Sorted list of cost * 256 + bit, filled up with zeros at the start. Adding x to it:
    // entries up to x stay, the others move up by one, so each new one is
    // min(old, max(the old one before it, x)). That needs no branches, and is quick with SIMD
    enum { N = 16 };
    uint16_t list[N + 1];               // list[0] is always 0
    for (int k = 0; k <= N; k++)
        list[k] = k <= N - want ? 0 : 0xffff;
    for (int i = 5; i < bits; i++) {
        const uint16_t x = (uint16_t) (cost[i] << 8 | i);
        if (x >= list[N])
            continue;
        uint16_t old[N];
        memcpy(old, list, sizeof(old));
        for (int k = 0; k < N; k++) {
            const uint16_t m = old[k] > x ? old[k] : x;
            list[k + 1] = list[k + 1] < m ? list[k + 1] : m;
        }
    }
    for (int k = 0; k < want; k++) {
        bit[k] = list[N + 1 - want + k] & 0xff;
        c[k] = list[N + 1 - want + k] >> 8;
    }
}
