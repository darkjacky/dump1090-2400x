// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// demod2400x.sse42.c: DEMOD_2400X kernels for x86 with SSE4.2, also used for AVX
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

#ifndef __SSE4_2__
#  error SSE4.2 support not available
#endif

#define X86_BITS 128
#include "dsp/helpers/demod2400x_x86.h"
#include "dsp/helpers/demod2400x_x86_bits.h"

int STARCH_IMPL(upsample12, sse42) (const int16_t * restrict in, int len, uint8_t * restrict oo)
{
    return X(up_run)(in, len, oo);
}

int STARCH_IMPL(locate_preamble, sse42) (const uint8_t * restrict pp, int nt, unsigned thres, uint8_t * restrict mm)
{
    return X(preamble_run)(pp, nt, thres, mm);
}

void STARCH_IMPL(iqdata_conv_uc8, sse42) (const uc8_t * restrict in, uint16_t * restrict out_u, unsigned len,
    const int32_t *dc_in, int32_t *dc_out, double *out_level, double *out_power)
{
    X(iq_run_uc8)(in, out_u, len, dc_in, dc_out, out_level, out_power);
}

void STARCH_IMPL(iqdata_conv_sc16, sse42) (const sc16_t * restrict in, uint16_t * restrict out_u, unsigned len,
    const int32_t *dc_in, int32_t *dc_out, double *out_level, double *out_power)
{
    X(iq_run_sc16)(in, out_u, len, dc_in, dc_out, out_level, out_power);
}

void STARCH_IMPL(iqdata_conv_sc16q11, sse42) (const sc16_t * restrict in, uint16_t * restrict out_u, unsigned len,
    const int32_t *dc_in, int32_t *dc_out, double *out_level, double *out_power)
{
    X(iq_run_sc16q11)(in, out_u, len, dc_in, dc_out, out_level, out_power);
}

void STARCH_IMPL(decode_bits, sse42) (const uint8_t * restrict p, unsigned nbytes, uint8_t * restrict msg, unsigned * restrict quality)
{
    decode_bits_x86(p, nbytes, msg, quality);
}

void STARCH_IMPL(coherent_decode, sse42) (const int16_t * restrict iq, int pos, unsigned thres, uint32_t long_dfs,
    uint8_t * restrict out, uint32_t * restrict info)
{
    coherent_decode_x86(iq, pos, thres, long_dfs, out, info);
}

void STARCH_IMPL(weakest_bits, sse42) (const uint8_t * restrict u, const uint8_t * restrict msg, int bits, int want, int * restrict bit, int * restrict c)
{
    weakest_bits_x86(u, msg, bits, want, bit, c);
}

int32_t STARCH_IMPL(timing_corr, sse42) (const uint8_t * restrict u, const uint8_t * restrict msg, int bits)
{
    return timing_corr_x86(u, msg, bits);
}

#include "dsp/helpers/demod2400x_x86_end.h"
