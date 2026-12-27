// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// repair2400x.neon.c: DEMOD_2400X message timing and least certain bits, NEON
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

#include "dsp/helpers/demod2400x_dsp.h"


#include <arm_neon.h>

static const uint8_t bit_mask[8] = { 128, 64, 32, 16, 8, 4, 2, 1 };

// The magnitudes of 8 log powers
static inline uint16x8_t timing_mag_neon(uint8x8_t l, uint8x8x2_t low, uint8x8x2_t high)
{
    const uint8x8_t f = vand_u8(l, vdup_n_u8(15));
    const uint8x8x2_t z = vzip_u8(vtbl2_u8(low, f), vtbl2_u8(high, f));
    return vrshlq_u16(vreinterpretq_u16_u8(vcombine_u8(z.val[0], z.val[1])),
                      vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vshr_n_u8(l, 4))), vdupq_n_s16(15)));
}

int32_t STARCH_IMPL(timing_corr, neon) (const uint8_t * restrict u, const uint8_t * restrict msg, int bits)
{
    uint8x8x2_t low, high;
    for (int k = 0; k < 2; k++) {
        const uint8x8x2_t t = vuzp_u8(vreinterpret_u8_u16(vld1_u16(timing_mag + 8 * k)), vreinterpret_u8_u16(vld1_u16(timing_mag + 8 * k + 4)));
        low.val[k] = t.val[0];
        high.val[k] = t.val[1];
    }
    const uint8x8_t mask = vld1_u8(bit_mask);
    int32x4_t sum = vdupq_n_s32(0);
    for (int b = 0; b < bits; b += 8) {
        const uint8x8x2_t p = vld2_u8(u + 2 * b);
        const uint8x8_t one = vtst_u8(vdup_n_u8(msg[b >> 3]), mask);
        // The chip that should have the pulse, minus the other one
        const uint16x8_t a = timing_mag_neon(vbsl_u8(one, p.val[0], p.val[1]), low, high);
        const uint16x8_t c = timing_mag_neon(vbsl_u8(one, p.val[1], p.val[0]), low, high);
        sum = vaddq_s32(sum, vreinterpretq_s32_u32(vsubl_u16(vget_low_u16(a), vget_low_u16(c))));
        sum = vaddq_s32(sum, vreinterpretq_s32_u32(vsubl_u16(vget_high_u16(a), vget_high_u16(c))));
    }
    const int32x2_t t = vadd_s32(vget_low_s32(sum), vget_high_s32(sum));
    return vget_lane_s32(vpadd_s32(t, t), 0);
}

void STARCH_IMPL(weakest_bits, neon) (const uint8_t * restrict u, const uint8_t * restrict msg, int bits, int want, int * restrict bit, int * restrict c)
{
    // Cost of each bit
    uint8_t cost[LONG_FRAME];
    for (int b = 0; b < bits; b += 8) {
        const uint8x8x2_t p = vld2_u8(u + 2 * b);
        const uint8x8_t d = vabd_u8(p.val[0], p.val[1]);
        const uint8x8_t differs = veor_u8(vcgt_u8(p.val[0], p.val[1]), vtst_u8(vdup_n_u8(msg[b >> 3]), vld1_u8(bit_mask)));
        vst1_u8(cost + b, vbsl_u8(differs, vshr_n_u8(d, 2), d));
    }
    // Only those up to the cost that 'want' of them have at most, by bisection
    uint8_t up_to = 255;
    for (int step = 128, below = 0; step; step >>= 1) {
        const uint8x8_t t = vdup_n_u8((uint8_t) (below + step - 1));
        uint8x8_t n = vcle_u8(vset_lane_u8(255, vset_lane_u8(255, vset_lane_u8(255, vset_lane_u8(255, vset_lane_u8(255, vld1_u8(cost), 0), 1), 2), 3), 4), t);
        for (int b = 8; b < bits; b += 8)
            n = vadd_u8(n, vcle_u8(vld1_u8(cost + b), t));
        n = vreinterpret_u8_s8(vneg_s8(vreinterpret_s8_u8(n)));
        n = vpadd_u8(n, n);
        n = vpadd_u8(n, n);
        n = vpadd_u8(n, n);
        if (vget_lane_u8(n, 0) < want)
            below += step;
        up_to = (uint8_t) below;
    }

    // Sorted list of cost * 256 + bit, filled up with zeros at the start. Adding x to it:
    // entries up to x stay, the others move up by one, so each new one is
    // min(old, max(the old one before it, x)). That needs no branches, and is quick with SIMD
    enum { N = 16 };
    uint16_t list[N + 1];               // list[0] is always 0
    for (int k = 0; k <= N; k++)
        list[k] = k <= N - want ? 0 : 0xffff;
    for (int i = 5; i < bits; i++) {
        if (cost[i] > up_to)
            continue;
        const uint16_t x = (uint16_t) (cost[i] << 8 | i);
        if (x >= list[N])
            continue;
        const uint16x8_t v = vdupq_n_u16(x);
        const uint16x8_t a = vld1q_u16(list), b = vld1q_u16(list + 8);
        const uint16x8_t a1 = vld1q_u16(list + 1), b1 = vld1q_u16(list + 9);
        vst1q_u16(list + 1, vminq_u16(a1, vmaxq_u16(a, v)));
        vst1q_u16(list + 9, vminq_u16(b1, vmaxq_u16(b, v)));
    }
    for (int k = 0; k < want; k++) {
        bit[k] = list[N + 1 - want + k] & 0xff;
        c[k] = list[N + 1 - want + k] >> 8;
    }
}

