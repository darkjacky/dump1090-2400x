// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// demod2400x.avx512.c: DEMOD_2400X kernels for x86 with AVX-512 (BW, DQ, VL, VBMI and VNNI)
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

#if !defined(__AVX512BW__) || !defined(__AVX512DQ__) || !defined(__AVX512VL__) || !defined(__AVX512VBMI__) || !defined(__AVX512VNNI__)
#  error AVX-512 support not available
#endif

#define X86_BITS 512
#include "dsp/helpers/demod2400x_x86.h"

int STARCH_IMPL(upsample12, avx512) (const int16_t * restrict in, int len, uint8_t * restrict oo)
{
    return X(up_run)(in, len, oo);
}

int STARCH_IMPL(locate_preamble, avx512) (const uint8_t * restrict pp, int nt, unsigned thres, uint8_t * restrict mm)
{
    return X(preamble_run)(pp, nt, thres, mm);
}

void STARCH_IMPL(iqdata_conv_uc8, avx512) (const uc8_t * restrict in, uint16_t * restrict out_u, unsigned len,
    const int32_t *dc_in, int32_t *dc_out, double *out_level, double *out_power)
{
    X(iq_run_uc8)(in, out_u, len, dc_in, dc_out, out_level, out_power);
}

void STARCH_IMPL(iqdata_conv_sc16, avx512) (const sc16_t * restrict in, uint16_t * restrict out_u, unsigned len,
    const int32_t *dc_in, int32_t *dc_out, double *out_level, double *out_power)
{
    X(iq_run_sc16)(in, out_u, len, dc_in, dc_out, out_level, out_power);
}

void STARCH_IMPL(iqdata_conv_sc16q11, avx512) (const sc16_t * restrict in, uint16_t * restrict out_u, unsigned len,
    const int32_t *dc_in, int32_t *dc_out, double *out_level, double *out_power)
{
    X(iq_run_sc16q11)(in, out_u, len, dc_in, dc_out, out_level, out_power);
}

#include "dsp/helpers/demod2400x_x86_end.h"
