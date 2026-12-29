// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// demod2400x_x86_bits.h: DEMOD_2400X bit decoders and least certain bits for x86, SSE4.1 with some AVX2.
// Used by dsp/impl/demod2400x.{sse42,avx2}.c
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

#ifndef DEMOD2400X_X86_BITS_H
#define DEMOD2400X_X86_BITS_H

#include <immintrin.h>

#include "dsp/helpers/demod2400x_dsp.h"
#include "dsp/helpers/demod2400x_coeffs.h"
#include "dsp/helpers/demod2400x_coherent.h"

// Decode bits from chip pairs (see demod2400x_dsp.h): one byte = 8 pairs per 256-bit load,
// as 32-bit lanes with the first chip in the low half
static inline void decode_bits_x86(const uint8_t * restrict p, unsigned nbytes, uint8_t * restrict msg,
                                   unsigned * restrict quality)
{
    // Second chip minus first: negative for a 1, and that sign is all the packing has to keep
    const __m128i diff = _mm_set1_epi16(0x01FF);
    const __m128i reverse = _mm_setr_epi8(7, 6, 5, 4, 3, 2, 1, 0, 15, 14, 13, 12, 11, 10, 9, 8);  // pair 0 -> bit 7
    const __m128i ones = _mm_set1_epi16(1);
    const __m128i cap = _mm_set1_epi16(DECODE_BITS_CAP);
    __m128i qual = _mm_setzero_si128();
    unsigned i = 0;

#ifdef __AVX2__
    // Two bytes at a time
    __m256i qual2 = _mm256_setzero_si256();
    for (; i + 2 <= nbytes; i += 2) {
        const __m256i x = _mm256_loadu_si256((const __m256i *) (p + 16 * i));
        const __m256i d = _mm256_maddubs_epi16(x, _mm256_broadcastsi128_si256(diff));
        const unsigned m = (unsigned) _mm256_movemask_epi8(_mm256_shuffle_epi8(_mm256_packs_epi16(d, d), _mm256_broadcastsi128_si256(reverse)));
        msg[i] = (uint8_t) m;
        msg[i + 1] = (uint8_t) (m >> 16);
        qual2 = _mm256_add_epi32(qual2, _mm256_madd_epi16(_mm256_min_epi16(_mm256_abs_epi16(d), _mm256_broadcastsi128_si256(cap)),
                                                          _mm256_broadcastsi128_si256(ones)));
    }
    qual = _mm_add_epi32(_mm256_castsi256_si128(qual2), _mm256_extracti128_si256(qual2, 1));
#endif
    for (; i < nbytes; i++) {
        const __m128i d = _mm_maddubs_epi16(_mm_loadu_si128((const __m128i *) (p + 16 * i)), diff);
        msg[i] = (uint8_t) _mm_movemask_epi8(_mm_shuffle_epi8(_mm_packs_epi16(d, d), reverse));
        qual = _mm_add_epi32(qual, _mm_madd_epi16(_mm_min_epi16(_mm_abs_epi16(d), cap), ones));
    }

    // Horizontal sum
    __m128i q = _mm_hadd_epi32(qual, qual);
    q = _mm_hadd_epi32(q, q);
    *quality = DECODE_BITS_QUALITY((uint32_t) _mm_cvtsi128_si32(q), nbytes);
}


// Coherent decode (see demod2400x_coherent.h for the exact definition), 8 lanes at a time
// with 128-bit mulhrs: ((a*b >> 14) + 1) >> 1 = (a*b + 2^14) >> 15, as coh_mulq15().
// 8 lanes match the 8-bit blocks and bytes of the frame; integer sums are exact, so
// the lane order doesn't change any result.

static inline __attribute__((always_inline)) int32_t coh_hsum_epi32_128(__m128i v)
{
    v = _mm_add_epi32(v, _mm_shuffle_epi32(v, _MM_SHUFFLE(1, 0, 3, 2)));
    v = _mm_add_epi32(v, _mm_shuffle_epi32(v, _MM_SHUFFLE(2, 3, 0, 1)));
    return _mm_cvtsi128_si32(v);
}

// Sum of 8 int16 lanes as int32
static inline __attribute__((always_inline)) int32_t coh_hsum_epi16_128(__m128i v)
{
    return coh_hsum_epi32_128(_mm_madd_epi16(v, _mm_set1_epi16(1)));
}

static inline __attribute__((always_inline))
void coh_rot_sse(__m128i xr, __m128i xi, __m128i pr, __m128i pi, __m128i *rr, __m128i *ri)
{
    *rr = _mm_sub_epi16(_mm_mulhrs_epi16(xr, pr), _mm_mulhrs_epi16(xi, pi));
    *ri = _mm_add_epi16(_mm_mulhrs_epi16(xr, pi), _mm_mulhrs_epi16(xi, pr));
}

// Chips of the bits of a half, as 32-bit [a.i a.q b.i b.q] for each bit. The coefficients are twice in each
// 128 bits, for 4 I/Q pairs with their I first
static void coh_chips32_x86(const int16_t *iq, int t, int32_t *out)
{
    const __m128i split = _mm_setr_epi8(0, 1, 4, 5, 8, 9, 12, 13, 2, 3, 6, 7, 10, 11, 14, 15);
    const int16_t *in = iq + 2 * (t / 5);
    int c = t % 5;                                          // the next chip is 6 further
#define COH_NEXT do { in += c == 4 ? 4 : 2; c = c == 4 ? 0 : c + 1; } while (0)
#ifdef __AVX2__
    __m256i k[5];
    for (int n = 0; n < 5; n++) {
        const __m256i v = _mm256_castsi128_si256(_mm_cvtepi8_epi16(_mm_loadl_epi64((const __m128i *) upsample_coeffs[n])));
        k[n] = _mm256_permute4x64_epi64(v, 0x50);
    }
    const __m256i split2 = _mm256_broadcastsi128_si256(split);
    for (int n = 0; n < 2 * COH_HALF; n += 4, out += 8) {
        __m256i x[4];
        for (int j = 0; j < 4; j++) {
            x[j] = _mm256_madd_epi16(_mm256_shuffle_epi8(_mm256_loadu_si256((const __m256i *) in), split2), k[c]);
            COH_NEXT;
        }
        const __m256i ab = _mm256_hadd_epi32(x[0], x[1]), cd = _mm256_hadd_epi32(x[2], x[3]);
        _mm256_storeu_si256((__m256i *) out, _mm256_add_epi32(_mm256_permute2x128_si256(ab, cd, 0x20),
                                                              _mm256_permute2x128_si256(ab, cd, 0x31)));
    }
#else
    __m128i k[5][2];
    for (int n = 0; n < 5; n++) {
        const __m128i v = _mm_cvtepi8_epi16(_mm_loadl_epi64((const __m128i *) upsample_coeffs[n]));
        k[n][0] = _mm_unpacklo_epi64(v, v);
        k[n][1] = _mm_unpackhi_epi64(v, v);
    }
    for (int n = 0; n < 2 * COH_HALF; n += 2, out += 4) {
        __m128i x[2];
        for (int j = 0; j < 2; j++) {
            x[j] = _mm_add_epi32(_mm_madd_epi16(_mm_shuffle_epi8(_mm_loadu_si128((const __m128i *) in), split), k[c][0]),
                                 _mm_madd_epi16(_mm_shuffle_epi8(_mm_loadu_si128((const __m128i *) (in + 8)), split), k[c][1]));
            COH_NEXT;
        }
        _mm_storeu_si128((__m128i *) out, _mm_hadd_epi32(x[0], x[1]));
    }
#endif
#undef COH_NEXT
}

// Largest magnitude of the chips
static inline __attribute__((always_inline)) uint32_t coh_max_x86(const int32_t *v)
{
    __m128i m = _mm_setzero_si128();
#ifdef __AVX2__
    __m256i m8 = _mm256_setzero_si256();
    for (int i = 0; i < 4 * COH_HALF; i += 8)
        m8 = _mm256_max_epu32(m8, _mm256_abs_epi32(_mm256_loadu_si256((const __m256i *) (v + i))));
    m = _mm_max_epu32(_mm256_castsi256_si128(m8), _mm256_extracti128_si256(m8, 1));
#else
    for (int i = 0; i < 4 * COH_HALF; i += 4)
        m = _mm_max_epu32(m, _mm_abs_epi32(_mm_loadu_si128((const __m128i *) (v + i))));
#endif
    m = _mm_max_epu32(m, _mm_shuffle_epi32(m, _MM_SHUFFLE(1, 0, 3, 2)));
    m = _mm_max_epu32(m, _mm_shuffle_epi32(m, _MM_SHUFFLE(2, 3, 0, 1)));
    return (uint32_t) _mm_cvtsi128_si32(m);
}

// The chips of 2 bits: shifted, clamped to the chip range, as 16-bit [a.i a.i' a.q a.q' b.i b.i' b.q b.q']
static inline __attribute__((always_inline)) __m128i coh_to16_x86(const int32_t *v, __m128i shift)
{
    const __m128i lim = _mm_set1_epi16((1 << COH_CHIP_BITS) - 1), nlim = _mm_set1_epi16(-((1 << COH_CHIP_BITS) - 1));
    const __m128i x = _mm_packs_epi32(_mm_sra_epi32(_mm_loadu_si128((const __m128i *) v), shift),
                                      _mm_sra_epi32(_mm_loadu_si128((const __m128i *) (v + 4)), shift));
    return _mm_shuffle_epi8(_mm_max_epi16(_mm_min_epi16(x, lim), nlim),
                            _mm_setr_epi8(0, 1, 8, 9, 2, 3, 10, 11, 4, 5, 12, 13, 6, 7, 14, 15));
}

// Sum over n blocks of the block times 16 phasors each, and the powers of the 16 sums. The sums are 16-bit
static inline __attribute__((always_inline))
void coh_bins16_x86(const int16_t *wr, const int16_t *wi, int n, const int16_t *pr, const int16_t *pi, int step, int32_t *p)
{
#ifdef __AVX2__
    __m256i sr = _mm256_setzero_si256(), si = _mm256_setzero_si256();
    for (int m = 0; m < n; m++) {
        const __m256i xr = _mm256_set1_epi16(wr[m]), xi = _mm256_set1_epi16(wi[m]);
        const __m256i cr = _mm256_loadu_si256((const __m256i *) (pr + m * step)), ci = _mm256_loadu_si256((const __m256i *) (pi + m * step));
        sr = _mm256_add_epi16(sr, _mm256_sub_epi16(_mm256_mulhrs_epi16(xr, cr), _mm256_mulhrs_epi16(xi, ci)));
        si = _mm256_add_epi16(si, _mm256_add_epi16(_mm256_mulhrs_epi16(xr, ci), _mm256_mulhrs_epi16(xi, cr)));
    }
    __m256i lo = _mm256_unpacklo_epi16(sr, si), hi = _mm256_unpackhi_epi16(sr, si);
    lo = _mm256_madd_epi16(lo, lo);
    hi = _mm256_madd_epi16(hi, hi);
    _mm256_storeu_si256((__m256i *) p, _mm256_permute2x128_si256(lo, hi, 0x20));
    _mm256_storeu_si256((__m256i *) (p + 8), _mm256_permute2x128_si256(lo, hi, 0x31));
#else
    for (int j = 0; j < 16; j += 8) {
        __m128i sr = _mm_setzero_si128(), si = _mm_setzero_si128();
        for (int m = 0; m < n; m++) {
            __m128i rr, ri;
            coh_rot_sse(_mm_set1_epi16(wr[m]), _mm_set1_epi16(wi[m]), _mm_loadu_si128((const __m128i *) (pr + m * step + j)),
                        _mm_loadu_si128((const __m128i *) (pi + m * step + j)), &rr, &ri);
            sr = _mm_add_epi16(sr, rr);
            si = _mm_add_epi16(si, ri);
        }
        const __m128i lo = _mm_unpacklo_epi16(sr, si), hi = _mm_unpackhi_epi16(sr, si);
        _mm_storeu_si128((__m128i *) (p + j), _mm_madd_epi16(lo, lo));
        _mm_storeu_si128((__m128i *) (p + j + 4), _mm_madd_epi16(hi, hi));
    }
#endif
}

// One half of the frame, bits first .. first+55, on its own (as coh_half_generic)
// coh_wide_regroup, 8 blocks at a time: rotate by wide bin k (transposed table), sum
// each 4 with horizontal adds (int16, wrapping, so any order gives the same), >> 2
static inline __attribute__((always_inline))
void coh_wide_regroup_sse(const int16_t *wr, const int16_t *wi, int k, int16_t *br, int16_t *bi)
{
    for (int q = 0; q < 32; q += 8) {
        __m128i rr, ri;
        coh_rot_sse(_mm_loadu_si128((const __m128i *) (wr + q)), _mm_loadu_si128((const __m128i *) (wi + q)),
                    _mm_loadu_si128((const __m128i *) &coh_widet_re[k][q]), _mm_loadu_si128((const __m128i *) &coh_widet_im[k][q]), &rr, &ri);
        const __m128i pr = _mm_hadd_epi16(rr, rr), pi = _mm_hadd_epi16(ri, ri);
        const __m128i sr = _mm_srai_epi16(_mm_hadd_epi16(pr, pr), 2), si = _mm_srai_epi16(_mm_hadd_epi16(pi, pi), 2);
        const int32_t vr = _mm_cvtsi128_si32(sr), vi = _mm_cvtsi128_si32(si);
        memcpy(br + q / 4, &vr, 4);
        memcpy(bi + q / 4, &vi, 4);
    }
}

static int coh_half_x86(const int16_t *iq, int pos, int first, unsigned thres,
                         uint8_t *out, uint32_t *rho2_out, uint32_t *f_out, uint32_t *k_out, uint32_t *q)
{
    int32_t c32[4 * COH_HALF];
    int16_t ar[COH_HALF], ai[COH_HALF], br[COH_HALF], bi[COH_HALF];
    int16_t Pr[COH_HALF], Pi[COH_HALF], Qr[COH_HALF], Qi[COH_HALF];

    // Chips and their shift
    coh_chips32_x86(iq, pos + COH_DATA_OFFSET + 12 * first, c32);
    const __m128i cs = _mm_cvtsi32_si128(coh_shift(coh_max_x86(c32), COH_CHIP_BITS));
    for (int i = 0; i < COH_HALF; i += 8) {
        const __m128i x0 = coh_to16_x86(c32 + 4 * i, cs), x1 = coh_to16_x86(c32 + 4 * i + 8, cs);
        const __m128i x2 = coh_to16_x86(c32 + 4 * i + 16, cs), x3 = coh_to16_x86(c32 + 4 * i + 24, cs);
        const __m128i a0 = _mm_unpacklo_epi32(x0, x1), a1 = _mm_unpacklo_epi32(x2, x3);
        const __m128i b0 = _mm_unpackhi_epi32(x0, x1), b1 = _mm_unpackhi_epi32(x2, x3);
        _mm_storeu_si128((__m128i *) (ar + i), _mm_unpacklo_epi64(a0, a1));
        _mm_storeu_si128((__m128i *) (ai + i), _mm_unpackhi_epi64(a0, a1));
        _mm_storeu_si128((__m128i *) (br + i), _mm_unpacklo_epi64(b0, b1));
        _mm_storeu_si128((__m128i *) (bi + i), _mm_unpackhi_epi64(b0, b1));
    }

    // Carrier sample of each bit: the chip with the larger magnitude (|a|^2 >= |b|^2,
    // by madd of interleaved (re, im)), as a 16-bit lane mask per bit that is set when
    // b is taken; then 2-bit block sums of the samples (madd with ones), normalised
    __m128i pick_b[COH_NBLOCKS];
    int32_t sre[COH_WBLK], sim[COH_WBLK];
    const __m128i one16 = _mm_set1_epi16(1);
    for (int m = 0; m < COH_NBLOCKS; m++) {
        const int i = m * COH_BLOCK;
        const __m128i xar = _mm_loadu_si128((const __m128i *) (ar + i)), xai = _mm_loadu_si128((const __m128i *) (ai + i));
        const __m128i xbr = _mm_loadu_si128((const __m128i *) (br + i)), xbi = _mm_loadu_si128((const __m128i *) (bi + i));
        const __m128i al = _mm_unpacklo_epi16(xar, xai), ah = _mm_unpackhi_epi16(xar, xai);
        const __m128i bl = _mm_unpacklo_epi16(xbr, xbi), bh = _mm_unpackhi_epi16(xbr, xbi);
        pick_b[m] = _mm_packs_epi32(_mm_cmpgt_epi32(_mm_madd_epi16(bl, bl), _mm_madd_epi16(al, al)),
                                    _mm_cmpgt_epi32(_mm_madd_epi16(bh, bh), _mm_madd_epi16(ah, ah)));
        _mm_storeu_si128((__m128i *) (sre + 4 * m), _mm_madd_epi16(_mm_blendv_epi8(xar, xbr, pick_b[m]), one16));
        _mm_storeu_si128((__m128i *) (sim + 4 * m), _mm_madd_epi16(_mm_blendv_epi8(xai, xbi, pick_b[m]), one16));
    }
    uint32_t bmax = 0;
    for (int m = 0; m < COH_WBLK; m++) {
        if (coh_abs(sre[m]) > bmax) bmax = coh_abs(sre[m]);
        if (coh_abs(sim[m]) > bmax) bmax = coh_abs(sim[m]);
    }
    const int bs = coh_shift(bmax, COH_WIDE_BITS);
    int16_t wr[32] = { 0 }, wi[32] = { 0 };
    for (int m = 0; m < COH_WBLK; m++) {
        wr[m] = (int16_t) (sre[m] >> bs);
        wi[m] = (int16_t) (sim[m] >> bs);
    }

    // Wide search, first stage: the peak of each 14-block piece over 16 wide bins, 8 per
    // vector; re^2 + im^2 by madd of interleaved (re, im)
    int kc[2];
    for (int h = 0; h < 2; h++) {
        int32_t p1[COH_WBINS];
        coh_bins16_x86(wr + h * COH_WBLK / 2, wi + h * COH_WBLK / 2, COH_WBLK / 2, coh_wide_re[0], coh_wide_im[0],
                       sizeof(coh_wide_re[0]) / sizeof(int16_t), p1);
        kc[h] = coh_argmax(p1, COH_WBINS);
    }

    // Second stage: around each peak, the central fine bins; the stronger peak wins
    int k = kc[0], f = 0;
    int32_t pbest = -1;
    for (int c = 0; c < (kc[1] != kc[0] ? 2 : 1); c++) {
        int16_t br8[8], bi8[8];
        coh_wide_regroup_sse(wr, wi, kc[c], br8, bi8);
        int32_t p[COH_BINS_PAD] = { 0 };
        coh_bins16_x86(br8, bi8, COH_NBLOCKS, &coh_bin_re[0][COH_REF_LO], &coh_bin_im[0][COH_REF_LO],
                       sizeof(coh_bin_re[0]) / sizeof(int16_t), p + COH_REF_LO);
        const int best = coh_argmax(p, COH_BINS);
        if (p[best] > pbest) {
            pbest = p[best];
            k = kc[c];
            f = coh_fine_index(p, best);
        }
    }
    int16_t rbr, rbi, rcr, rci;
    coh_steps(k, f, &rbr, &rbi, &rcr, &rci);

    // Phasors: first 8 one by one (as generic), then 8 at a time
    Pr[0] = 32767; Pi[0] = 0;
    for (int i = 1; i < 8; i++) {
        Pr[i] = (int16_t) (coh_mulq15(Pr[i - 1], rbr) - coh_mulq15(Pi[i - 1], rbi));
        Pi[i] = (int16_t) (coh_mulq15(Pr[i - 1], rbi) + coh_mulq15(Pi[i - 1], rbr));
    }
    const int16_t r8r = (int16_t) (coh_mulq15(Pr[7], rbr) - coh_mulq15(Pi[7], rbi));
    const int16_t r8i = (int16_t) (coh_mulq15(Pr[7], rbi) + coh_mulq15(Pi[7], rbr));
    // P and Q, 8 at a time
    for (int i = 0; i < COH_HALF; i += 8) {
        __m128i rr, ri;
        if (i >= 8) {
            coh_rot_sse(_mm_loadu_si128((const __m128i *) (Pr + i - 8)), _mm_loadu_si128((const __m128i *) (Pi + i - 8)),
                        _mm_set1_epi16(r8r), _mm_set1_epi16(r8i), &rr, &ri);
            _mm_storeu_si128((__m128i *) (Pr + i), rr);
            _mm_storeu_si128((__m128i *) (Pi + i), ri);
        }
        coh_rot_sse(_mm_loadu_si128((const __m128i *) (Pr + i)), _mm_loadu_si128((const __m128i *) (Pi + i)),
                    _mm_set1_epi16(rcr), _mm_set1_epi16(rci), &rr, &ri);
        _mm_storeu_si128((__m128i *) (Qr + i), rr);
        _mm_storeu_si128((__m128i *) (Qi + i), ri);
    }

#define COH_LD(p) _mm_loadu_si128((const __m128i *) (p))
    // Correlation
    const __m128i ones = _mm_set1_epi16(1);
    __m128i hre = _mm_setzero_si128(), him = _mm_setzero_si128(), e2v = _mm_setzero_si128();
    for (int i = 0; i < COH_HALF; i += 8) {
        // rot(a, P) or rot(b, Q): select the chip and its phasor, then rotate once
        const __m128i k = pick_b[i / 8];
        __m128i cre, cim;
        coh_rot_sse(_mm_blendv_epi8(COH_LD(ar + i), COH_LD(br + i), k), _mm_blendv_epi8(COH_LD(ai + i), COH_LD(bi + i), k),
                    _mm_blendv_epi8(COH_LD(Pr + i), COH_LD(Qr + i), k), _mm_blendv_epi8(COH_LD(Pi + i), COH_LD(Qi + i), k),
                    &cre, &cim);
        hre = _mm_add_epi32(hre, _mm_madd_epi16(cre, ones));
        him = _mm_add_epi32(him, _mm_madd_epi16(cim, ones));
        const __m128i sr = _mm_srai_epi16(cre, 4), si = _mm_srai_epi16(cim, 4);
        e2v = _mm_add_epi32(e2v, _mm_add_epi32(_mm_madd_epi16(sr, sr), _mm_madd_epi16(si, si)));
    }
    const int32_t h_re = coh_hsum_epi32_128(hre), h_im = coh_hsum_epi32_128(him);
    const uint32_t rho2 = coh_rho2(h_re, h_im, (uint32_t) coh_hsum_epi32_128(e2v));
    *rho2_out = rho2;
    *f_out = (uint32_t) f;
    *k_out = (uint32_t) k;
    if (rho2 < thres)
        return 0;

    // Slice, one byte per vector
    int16_t gre, gim;
    coh_channel16(h_re, h_im, &gre, &gim);
    const __m128i gr = _mm_set1_epi16(gre), gi = _mm_set1_epi16(gim);
    const __m128i reverse = _mm_setr_epi8(14, 15, 12, 13, 10, 11, 8, 9, 6, 7, 4, 5, 2, 3, 0, 1);
    __m128i qual = _mm_setzero_si128(), pw = _mm_setzero_si128();
    for (int i = 0; i < COH_HALF; i += 8) {
        __m128i xar, xai, xbr, xbi;
        coh_rot_sse(COH_LD(ar + i), COH_LD(ai + i), COH_LD(Pr + i), COH_LD(Pi + i), &xar, &xai);
        coh_rot_sse(COH_LD(br + i), COH_LD(bi + i), COH_LD(Qr + i), COH_LD(Qi + i), &xbr, &xbi);
        const __m128i ya = _mm_add_epi16(_mm_mulhrs_epi16(xar, gr), _mm_mulhrs_epi16(xai, gi));
        const __m128i yb = _mm_add_epi16(_mm_mulhrs_epi16(xbr, gr), _mm_mulhrs_epi16(xbi, gi));
        const __m128i gt = _mm_shuffle_epi8(_mm_cmpgt_epi16(ya, yb), reverse);   // lane 0 -> bit 7
        out[(first + i) >> 3] = (uint8_t) _mm_movemask_epi8(_mm_packs_epi16(gt, _mm_setzero_si128()));
        qual = _mm_add_epi32(qual, _mm_madd_epi16(_mm_abs_epi16(_mm_sub_epi16(ya, yb)), ones));
        pw = _mm_add_epi32(pw, _mm_madd_epi16(_mm_add_epi16(_mm_abs_epi16(ya), _mm_abs_epi16(yb)), ones));
    }
#undef COH_LD
    *q = coh_quality((uint32_t) coh_hsum_epi32_128(qual), (uint32_t) coh_hsum_epi32_128(pw));
    return 1;
}

static inline void coherent_decode_x86(const int16_t * restrict iq, int pos, unsigned thres, uint32_t long_dfs,
                                       uint8_t * restrict out, uint32_t * restrict info)
{
    memset(out, 0, 14);
    memset(info, 0, COH_INFO_N * sizeof(*info));

    if (!coh_half_x86(iq, pos, 0, thres, out, &info[COH_INFO_RHO2], &info[COH_INFO_FINE], &info[COH_INFO_WIDE], &info[COH_INFO_Q1]))
        return;
    info[COH_INFO_DECODED] = 1;
    if (!((long_dfs >> (out[0] >> 3)) & 1))
        return;
    coh_half_x86(iq, pos, COH_HALF, 0, out, &info[COH_INFO_RHO2B], &info[COH_INFO_FINE2], &info[COH_INFO_WIDE2], &info[COH_INFO_Q2]);
}

// Least certain bits, as the generic weakest_bits
static inline void weakest_bits_x86(const uint8_t * restrict u, const uint8_t * restrict msg, int bits, int want,
                                    int * restrict bit, int * restrict c)
{
    // Cost of each bit: the difference of its chips, a quarter if the message has the other value
    uint8_t cost[(LONG_FRAME + 15) / 16 * 16 + 8];
    const __m128i lo8 = _mm_set1_epi16(0xff), mask = _mm_setr_epi16(128, 64, 32, 16, 8, 4, 2, 1);
    for (int b = 0; b < bits; b += 8) {
        const __m128i x = _mm_loadu_si128((const __m128i *) (u + 2 * b));
        const __m128i d = _mm_sub_epi16(_mm_and_si128(x, lo8), _mm_srli_epi16(x, 8));
        const __m128i zero = _mm_cmpeq_epi16(_mm_and_si128(_mm_set1_epi16(msg[b >> 3]), mask), _mm_setzero_si128());
        const __m128i same = _mm_xor_si128(_mm_cmpgt_epi16(d, _mm_setzero_si128()), zero);
        const __m128i a = _mm_abs_epi16(d);
        const __m128i v = _mm_blendv_epi8(_mm_srli_epi16(a, 2), a, same);
        _mm_storel_epi64((__m128i *) (cost + b), _mm_packus_epi16(v, v));
    }

    // Only those up to the cost that 'want' of them have at most, by bisection: which ones that are can't be
    // predicted, so this takes less time than comparing them one by one
    if (bits & 8)
        _mm_storel_epi64((__m128i *) (cost + bits), _mm_set1_epi8(-1));
    memset(cost, 255, 5);
    int up_to = 0;
    for (int step = 128; step; step >>= 1) {
        const __m128i t = _mm_set1_epi8((char) (up_to + step - 1));
        __m128i n = _mm_setzero_si128();
        for (int b = 0; b < bits; b += 16) {
            const __m128i v = _mm_loadu_si128((const __m128i *) (cost + b));
            n = _mm_sub_epi8(n, _mm_cmpeq_epi8(_mm_min_epu8(v, t), v));
        }
        n = _mm_sad_epu8(n, _mm_setzero_si128());
        up_to += _mm_cvtsi128_si32(n) + _mm_extract_epi16(n, 4) < want ? step : 0;
    }

    // Sorted list of cost * 256 + bit, filled up with zeros at the start. Adding x to it: each new entry is
    // min(old, max(the old one before it, x))
    enum { N = 16 };
    uint16_t list[N + 1];                                   // list[0] is always 0
    // 0 up to N - want, then 0xffff. Not stored first: loading that again was half of the time with AVX2
    const __m128i zeros = _mm_set1_epi16((short) (N - want)), up = _mm_setr_epi16(1, 2, 3, 4, 5, 6, 7, 8);
    __m128i a1 = _mm_cmpgt_epi16(up, zeros), b1 = _mm_cmpgt_epi16(_mm_add_epi16(up, _mm_set1_epi16(8)), zeros);
    const __m128i t = _mm_set1_epi8((char) up_to);
    for (int b = 0; b < bits; b += 16) {
        const __m128i y = _mm_loadu_si128((const __m128i *) (cost + b));
        unsigned found = (unsigned) _mm_movemask_epi8(_mm_cmpeq_epi8(_mm_min_epu8(y, t), y));
        if (b == 0)
            found &= ~31U;                                  // not the DF
        if (b + 16 > bits)
            found &= 0xff;
        for (; found; found &= found - 1) {
            const int i = b + __builtin_ctz(found);
            const __m128i v = _mm_set1_epi16((short) (cost[i] << 8 | i));
            const __m128i a = _mm_slli_si128(a1, 2), c1 = _mm_alignr_epi8(b1, a1, 14);
            a1 = _mm_min_epu16(a1, _mm_max_epu16(a, v));
            b1 = _mm_min_epu16(b1, _mm_max_epu16(c1, v));
        }
    }
    _mm_storeu_si128((__m128i *) (list + 1), a1);
    _mm_storeu_si128((__m128i *) (list + 9), b1);
    for (int k = 0; k < want; k++) {
        bit[k] = list[N + 1 - want + k] & 0xff;
        c[k] = list[N + 1 - want + k] >> 8;
    }
}

// The same steps for __m128i and __m256i. Magnitudes of log powers in 16-bit lanes: timing_mag[l % 16], shifted
// down by n = 15 - l / 16 with rounding. A multiply by 2^(16 - n) has the result in its high half, and
// the bit that rounds at the top of its low half. n = 0 needs no shift
#define TIMING_V128(op) _mm_ ## op
#define TIMING_V256(op) _mm256_ ## op
#define TIMING_MAG(V, OR, AND, l, tables) ({ \
        const __typeof__(l) none = V(set1_epi16)((short) 0x8000), h = V(srli_epi16)(l, 4); \
        const __typeof__(l) f = OR(AND(l, V(set1_epi16)(15)), none); \
        const __typeof__(l) m = OR(V(shuffle_epi8)((tables)[0], f), V(slli_epi16)(V(shuffle_epi8)((tables)[1], f), 8)); \
        const __typeof__(l) by = OR(V(shuffle_epi8)((tables)[2], OR(h, none)), \
                                    V(slli_epi16)(V(shuffle_epi8)((tables)[3], OR(h, none)), 8)); \
        const __typeof__(l) shifted = V(add_epi16)(V(mulhi_epu16)(m, by), V(srli_epi16)(V(mullo_epi16)(m, by), 15)); \
        V(blendv_epi8)(shifted, m, V(cmpeq_epi16)(h, V(set1_epi16)(15))); \
    })

// As the generic timing_corr
static inline int32_t timing_corr_x86(const uint8_t * restrict u, const uint8_t * restrict msg, int bits)
{
    uint8_t t[4][16] __attribute__((aligned(16)));
    for (int k = 0; k < 16; k++) {
        const unsigned by = k < 15 ? 2U << k : 0;
        t[0][k] = (uint8_t) timing_mag[k];
        t[1][k] = (uint8_t) (timing_mag[k] >> 8);
        t[2][k] = (uint8_t) by;
        t[3][k] = (uint8_t) (by >> 8);
    }
    // The first chip minus the second for a 1, the other way for a 0. Minus 2^15, so that they fit in 16 bits
#ifdef __AVX2__
    __m256i tables[4], sum = _mm256_setzero_si256();
    for (int k = 0; k < 4; k++)
        tables[k] = _mm256_broadcastsi128_si256(_mm_load_si128((const __m128i *) t[k]));
    const __m256i mask = _mm256_setr_epi32(128, 64, 32, 16, 8, 4, 2, 1);
    for (int b = 0; b < bits; b += 8) {
        const __m256i l = _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i *) (u + 2 * b)));
        const __m256i m = _mm256_xor_si256(TIMING_MAG(TIMING_V256, _mm256_or_si256, _mm256_and_si256, l, tables), _mm256_set1_epi16((short) 0x8000));
        const __m256i zero = _mm256_cmpeq_epi32(_mm256_and_si256(_mm256_set1_epi32(msg[b >> 3]), mask), _mm256_setzero_si256());
        const __m256i d = _mm256_madd_epi16(m, _mm256_set1_epi32((int32_t) 0xffff0001));
        sum = _mm256_add_epi32(sum, _mm256_sub_epi32(_mm256_xor_si256(d, zero), zero));
    }
    return coh_hsum_epi32_128(_mm_add_epi32(_mm256_castsi256_si128(sum), _mm256_extracti128_si256(sum, 1)));
#else
    __m128i tables[4], sum = _mm_setzero_si128();
    for (int k = 0; k < 4; k++)
        tables[k] = _mm_load_si128((const __m128i *) t[k]);
    for (int b = 0; b < bits; b += 4) {
        const __m128i mask = b & 4 ? _mm_setr_epi32(8, 4, 2, 1) : _mm_setr_epi32(128, 64, 32, 16);
        const __m128i l = _mm_cvtepu8_epi16(_mm_loadl_epi64((const __m128i *) (u + 2 * b)));
        const __m128i m = _mm_xor_si128(TIMING_MAG(TIMING_V128, _mm_or_si128, _mm_and_si128, l, tables), _mm_set1_epi16((short) 0x8000));
        const __m128i zero = _mm_cmpeq_epi32(_mm_and_si128(_mm_set1_epi32(msg[b >> 3]), mask), _mm_setzero_si128());
        const __m128i d = _mm_madd_epi16(m, _mm_set1_epi32((int32_t) 0xffff0001));
        sum = _mm_add_epi32(sum, _mm_sub_epi32(_mm_xor_si128(d, zero), zero));
    }
    return coh_hsum_epi32_128(sum);
#endif
}
#undef TIMING_MAG
#undef TIMING_V128
#undef TIMING_V256

#endif
