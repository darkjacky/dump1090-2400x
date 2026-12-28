// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// demod2400x_x86.h: DEMOD_2400X upsampler, preamble search and input conversion for x86, for vectors
// of X86_BITS: 128 (SSE4.2 or AVX), 256 (AVX2) or 512 (AVX-512 with VBMI and VNNI). Included by
// dsp/impl/demod2400x.{sse42,avx2,avx512}.c, which can end up in one file: no include guard, and
// all names get the number of bits
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

#include <immintrin.h>

#include "dsp/helpers/demod2400x_dsp.h"
#include "dsp/helpers/demod2400x_coeffs.h"
#include "dsp/helpers/demod2400x_iqconv.h"

#define X86_CAT_(a, b) a ## _ ## b
#define X86_CAT(a, b) X86_CAT_(a, b)
#define X(name) X86_CAT(name, X86_BITS)
#define X86_INLINE static inline __attribute__((always_inline))

#if X86_BITS == 128
#define VEC __m128i
#define V(op) _mm_ ## op
#define V_LOAD(p) _mm_loadu_si128((const __m128i *) (p))
#define V_STORE(p, v) _mm_storeu_si128((__m128i *) (p), v)
#define V_AND _mm_and_si128
#define V_OR _mm_or_si128
#define V_ANDNOT _mm_andnot_si128
#define V_FLOAT_BITS _mm_castps_si128
#define V_ZERO _mm_setzero_si128()
#define V_LANES(x) (x)                                  // the same 16 bytes in each lane
#define V_LANE(v, n) (v)
#define V_HALF(p) _mm_loadl_epi64((const __m128i *) (p))
#define V_BLEND16(a, b, mask) _mm_blend_epi16(a, b, mask)
#elif X86_BITS == 256
#define VEC __m256i
#define V(op) _mm256_ ## op
#define V_LOAD(p) _mm256_loadu_si256((const __m256i *) (p))
#define V_STORE(p, v) _mm256_storeu_si256((__m256i *) (p), v)
#define V_AND _mm256_and_si256
#define V_OR _mm256_or_si256
#define V_ANDNOT _mm256_andnot_si256
#define V_FLOAT_BITS _mm256_castps_si256
#define V_ZERO _mm256_setzero_si256()
#define V_LANES(x) _mm256_broadcastsi128_si256(x)
#define V_LANE(v, n) ((n) ? _mm256_extracti128_si256(v, 1) : _mm256_castsi256_si128(v))
#define V_HALF(p) _mm_loadu_si128((const __m128i *) (p))
#define V_BLEND16(a, b, mask) _mm256_blend_epi16(a, b, mask)
#else
#define VEC __m512i
#define V(op) _mm512_ ## op
#define V_LOAD(p) _mm512_loadu_si512(p)
#define V_STORE(p, v) _mm512_storeu_si512(p, v)
#define V_AND _mm512_and_si512
#define V_OR _mm512_or_si512
#define V_ANDNOT _mm512_andnot_si512
#define V_FLOAT_BITS _mm512_castps_si512
#define V_ZERO _mm512_setzero_si512()
#define V_LANES(x) _mm512_broadcast_i32x4(x)
#define V_LANE(v, n) _mm512_extracti32x4_epi32(v, n)
#define V_HALF(p) _mm256_loadu_si256((const __m256i *) (p))
#define V_BLEND16(a, b, mask) _mm512_mask_blend_epi16((__mmask32) (0x01010101U * (mask)), a, b)
#endif
#define X86_BYTES (X86_BITS / 8)

// Sum of the products of pairs of 16-bit values, added to s
#if defined(__AVX512VNNI__) && defined(__AVX512VL__)
#define V_DOT(s, a, b) V(dpwssd_epi32)(s, a, b)
#else
#define V_DOT(s, a, b) V(add_epi32)(s, V(madd_epi16)(a, b))
#endif

//
// Upsampler
//

// Coefficients with the mirror symmetry (see demod2400x_coeffs.h), as pairs of 16-bit values
typedef struct { VEC p[3][2], m[2][2]; } X(up_coeffs);

// Bits of the float of P + 1 from doubled filter outputs with the rounding (2 * UPSAMPLE_ROUND) added: bits 20..27
// + 8 are demod_log8(). Rounded, I and Q fit in 16 bits, so one madd gives the power
X86_INLINE VEC X(up_log)(VEC i, VEC q)
{
    const VEC iq = V_BLEND16(V(srli_epi32)(i, UPSAMPLE_SHIFT + 1), V(slli_epi32)(q, 16 - UPSAMPLE_SHIFT - 1), 0xaa);
    return V_FLOAT_BITS(V(cvtepi32_ps)(V(add_epi32)(V(madd_epi16)(iq, iq), V(set1_epi32)(1))));
}

// The 5 outputs of X86_BITS / 32 windows, the first one at in[0..15], in order. Stores up to 6 bytes more
X86_INLINE void X(up_windows)(const int16_t * restrict in, const X(up_coeffs) * restrict k, uint8_t * restrict out)
{
    // Each 32-bit lane has the I and Q of a window
    VEC u[4], v[4];
    for (int t = 0; t < 4; ++t) {
        const VEC a = V_LOAD(in + 2 * t), b = V_LOAD(in + 2 * (7 - t));
        u[t] = V(add_epi16)(a, b);
        v[t] = V(sub_epi16)(a, b);
    }
    // .. and now two taps of I, or of Q
    VEC ui[2], uq[2], vi[2], vq[2];
    for (int t = 0; t < 2; ++t) {
        ui[t] = V_BLEND16(u[2 * t], V(slli_epi32)(u[2 * t + 1], 16), 0xaa);
        uq[t] = V_BLEND16(V(srli_epi32)(u[2 * t], 16), u[2 * t + 1], 0xaa);
        vi[t] = V_BLEND16(v[2 * t], V(slli_epi32)(v[2 * t + 1], 16), 0xaa);
        vq[t] = V_BLEND16(V(srli_epi32)(v[2 * t], 16), v[2 * t + 1], 0xaa);
    }

    const VEC round = V(set1_epi32)(2 * UPSAMPLE_ROUND);
    VEC l[5];
    for (int c = 0; c < 2; ++c) {
        const VEC pi = V_DOT(V_DOT(round, ui[0], k->p[c][0]), ui[1], k->p[c][1]);
        const VEC pq = V_DOT(V_DOT(round, uq[0], k->p[c][0]), uq[1], k->p[c][1]);
        const VEC mi = V_DOT(V(madd_epi16)(vi[0], k->m[c][0]), vi[1], k->m[c][1]);
        const VEC mq = V_DOT(V(madd_epi16)(vq[0], k->m[c][0]), vq[1], k->m[c][1]);
        l[c] = X(up_log)(V(add_epi32)(pi, mi), V(add_epi32)(pq, mq));
        l[4 - c] = X(up_log)(V(sub_epi32)(pi, mi), V(sub_epi32)(pq, mq));
    }
    l[2] = X(up_log)(V_DOT(V_DOT(round, ui[0], k->p[2][0]), ui[1], k->p[2][1]),
                     V_DOT(V_DOT(round, uq[0], k->p[2][0]), uq[1], k->p[2][1]));

    // The first 4 of each window in a 32-bit lane, then the 5th
    const VEC even = V_BLEND16(V(srli_epi32)(l[0], 20), V(srli_epi32)(l[2], 4), 0xaa);
    const VEC odd = V_BLEND16(V(srli_epi32)(l[1], 12), V(slli_epi32)(l[3], 4), 0xaa);
    const VEC mask = V(set1_epi32)(0x00ff00ff), eight = V(set1_epi8)(8);
    const VEC first = V(add_epi8)(V_OR(V_AND(mask, even), V_ANDNOT(mask, odd)), eight);
    const VEC fifth = V(add_epi8)(V(srli_epi32)(l[4], 20), eight);
#if X86_BITS == 512
    static const uint8_t order[80] __attribute__((aligned(64))) = {
#define W(n) 4 * (n), 4 * (n) + 1, 4 * (n) + 2, 4 * (n) + 3, 64 + 4 * (n)
        W(0), W(1), W(2), W(3), W(4), W(5), W(6), W(7), W(8), W(9), W(10), W(11), W(12), W(13), W(14), W(15)
#undef W
    };
    V_STORE(out, _mm512_permutex2var_epi8(first, _mm512_load_si512(order), fifth));
    const __m512i last = _mm512_castsi128_si512(_mm_load_si128((const __m128i *) (order + 64)));
    _mm_storeu_si128((__m128i *) (out + 64), _mm512_castsi512_si128(_mm512_permutex2var_epi8(first, last, fifth)));
#else
    const VEC pack = V_LANES(_mm_setr_epi8(0, 1, 2, 3, 4, 8, 9, 10, 11, 12, -1, -1, -1, -1, -1, -1));
    const VEC a = V(shuffle_epi8)(V(unpacklo_epi32)(first, fifth), pack);
    const VEC b = V(shuffle_epi8)(V(unpackhi_epi32)(first, fifth), pack);
    _mm_storeu_si128((__m128i *) out, V_LANE(a, 0));
    _mm_storeu_si128((__m128i *) (out + 10), V_LANE(b, 0));
#if X86_BITS == 256
    _mm_storeu_si128((__m128i *) (out + 20), V_LANE(a, 1));
    _mm_storeu_si128((__m128i *) (out + 30), V_LANE(b, 1));
#endif
#endif
}

X86_INLINE void X(up_window)(const int16_t * restrict in, uint8_t * restrict out)
{
    for (int c = 0; c < 5; ++c) {
        int32_t i = UPSAMPLE_ROUND, q = UPSAMPLE_ROUND;
        for (int t = 0; t < 8; ++t) {
            i += upsample_coeffs[c][t] * in[2 * t];
            q += upsample_coeffs[c][t] * in[2 * t + 1];
        }
        i >>= UPSAMPLE_SHIFT;
        q >>= UPSAMPLE_SHIFT;
        out[c] = demod_log8((uint32_t) (i * i) + (uint32_t) (q * q));
    }
}

// Words 0, 3, 6 .. of 24 (3 vectors) are in different places of their vectors, so blends can collect
// them, and so are 1, 4, 7 .. and 2, 5, 8 ..; these are their places
#define X86_ORDER0(w) w(0), w(3), w(6), w(1), w(4), w(7), w(2), w(5)
#define X86_ORDER1(w) w(1), w(4), w(7), w(2), w(5), w(0), w(3), w(6)
#define X86_ORDER2(w) w(2), w(5), w(0), w(3), w(6), w(1), w(4), w(7)
#define X86_EVEN(n) 2 * (n)
#define X86_ODD(n) 2 * (n) + 1
#define X86_SPLIT(order) _mm_setr_epi8(order(X86_EVEN), order(X86_ODD))

// 48 bytes: t[6 * k + r] -> o[r * stride + k]
X86_INLINE void X(up_split48)(const uint8_t * restrict t, uint8_t * restrict o, int stride)
{
    const __m128i x = _mm_loadu_si128((const __m128i *) t), y = _mm_loadu_si128((const __m128i *) (t + 16));
    const __m128i z = _mm_loadu_si128((const __m128i *) (t + 32));
    const __m128i a = _mm_shuffle_epi8(_mm_blend_epi16(_mm_blend_epi16(x, y, 0x92), z, 0x24), X86_SPLIT(X86_ORDER0));
    const __m128i b = _mm_shuffle_epi8(_mm_blend_epi16(_mm_blend_epi16(x, y, 0x24), z, 0x49), X86_SPLIT(X86_ORDER1));
    const __m128i c = _mm_shuffle_epi8(_mm_blend_epi16(_mm_blend_epi16(x, y, 0x49), z, 0x92), X86_SPLIT(X86_ORDER2));
    _mm_storel_epi64((__m128i *) o, a);
    _mm_storel_epi64((__m128i *) (o + 2 * stride), b);
    _mm_storel_epi64((__m128i *) (o + 4 * stride), c);
    _mm_storeh_pd((double *) (void *) (o + stride), _mm_castsi128_pd(a));
    _mm_storeh_pd((double *) (void *) (o + 3 * stride), _mm_castsi128_pd(b));
    _mm_storeh_pd((double *) (void *) (o + 5 * stride), _mm_castsi128_pd(c));
}

// The same for n bytes
X86_INLINE void X(up_split)(const uint8_t * restrict t, int n, uint8_t * restrict o, int stride)
{
    int k = 0;
#if X86_BITS == 256
    for (; k + 96 <= n; k += 96, o += 16) {
#define L(at) _mm256_inserti128_si256(_mm256_castsi128_si256(_mm_loadu_si128((const __m128i *) (t + k + (at)))), \
                                      _mm_loadu_si128((const __m128i *) (t + k + 48 + (at))), 1)
        const __m256i x = L(0), y = L(16), z = L(32);
#undef L
        const __m256i r[3] = {
            _mm256_shuffle_epi8(V_BLEND16(V_BLEND16(x, y, 0x92), z, 0x24), V_LANES(X86_SPLIT(X86_ORDER0))),
            _mm256_shuffle_epi8(V_BLEND16(V_BLEND16(x, y, 0x24), z, 0x49), V_LANES(X86_SPLIT(X86_ORDER1))),
            _mm256_shuffle_epi8(V_BLEND16(V_BLEND16(x, y, 0x49), z, 0x92), V_LANES(X86_SPLIT(X86_ORDER2)))
        };
        for (int j = 0; j < 3; ++j) {
            const __m256i s = _mm256_permute4x64_epi64(r[j], 0xd8);
            _mm_storeu_si128((__m128i *) (o + 2 * j * stride), _mm256_castsi256_si128(s));
            _mm_storeu_si128((__m128i *) (o + (2 * j + 1) * stride), _mm256_extracti128_si256(s, 1));
        }
    }
#elif X86_BITS == 512
    if (n >= 192) {
        // Byte m of row r (32 each) is t[6 * m + r]: from the first two vectors, or from the third
        uint8_t idx[3][64] __attribute__((aligned(64)));
        for (int j = 0; j < 3; ++j)
            for (int m = 0; m < 64; ++m)
                idx[j][m] = (uint8_t) (6 * (m & 31) + 2 * j + (m >> 5));
        const __m512i i0 = _mm512_load_si512(idx[0]), i1 = _mm512_load_si512(idx[1]), i2 = _mm512_load_si512(idx[2]);
        const __mmask64 m0 = _mm512_movepi8_mask(i0), m1 = _mm512_movepi8_mask(i1), m2 = _mm512_movepi8_mask(i2);
        for (; k + 192 <= n; k += 192, o += 32) {
            const __m512i x = V_LOAD(t + k), y = V_LOAD(t + k + 64), z = V_LOAD(t + k + 128);
#define ROWS(j, i, m) do { \
                const __m512i s = _mm512_mask_permutexvar_epi8(_mm512_permutex2var_epi8(x, i, y), m, i, z); \
                _mm256_storeu_si256((__m256i *) (o + 2 * (j) * stride), _mm512_castsi512_si256(s)); \
                _mm256_storeu_si256((__m256i *) (o + (2 * (j) + 1) * stride), _mm512_extracti64x4_epi64(s, 1)); \
            } while (0)
            ROWS(0, i0, m0);
            ROWS(1, i1, m1);
            ROWS(2, i2, m2);
#undef ROWS
        }
    }
#endif
    for (; k + 48 <= n; k += 48, o += 8)
        X(up_split48)(t + k, o, stride);
    for (int j = 0; k < n; ++k)
        o[(j % 6) * stride + j / 6] = t[k], ++j;
}

// Windows per block: a multiple of 6, and enough that a block's first stores have reached the cache when it
// is read again, as they are of another size
#define X86_UP_BLOCK 192

X86_INLINE int X(up_run)(const int16_t * restrict in, int len, uint8_t * restrict oo)
{
    if (len < 8)
        return 0;

    enum { N = X86_BITS / 32 };
    const int nt = NU_SAMP(len), stride = NU_STRIDE(nt), windows = len - 7;
    const int mirrored = upsample_coeffs_mirrored();        // else only the plain C version is right
    int16_t pc[3][4], mc[3][4];
    upsample_mirror_coeffs(pc, mc);
    X(up_coeffs) k;
#define PAIR(c) V(set1_epi32)((int32_t) ((uint16_t) (c)[0] | (uint32_t) (uint16_t) (c)[1] << 16))
    for (int c = 0; c < 3; ++c)
        for (int j = 0; j < 2; ++j) {
            k.p[c][j] = PAIR(pc[c] + 2 * j);
            if (c < 2)
                k.m[c][j] = PAIR(mc[c] + 2 * j);
        }
#undef PAIR

    for (int n = 0; n < windows; n += X86_UP_BLOCK) {
        uint8_t t[5 * X86_UP_BLOCK + 16] __attribute__((aligned(64)));
        const int count = MIN(windows - n, X86_UP_BLOCK);
        const int16_t * restrict p = in + 2 * n;
        int w = 0;
        if (mirrored && count >= N) {
            for (; w + N <= count; w += N)
                X(up_windows)(p + 2 * w, &k, t + 5 * w);
            if (w < count)                                  // the last ones, some of them again
                X(up_windows)(p + 2 * (count - N), &k, t + 5 * (count - N));
            w = count;
        }
        for (; w < count; ++w)
            X(up_window)(p + 2 * w, t + 5 * w);
        X(up_split)(t, 5 * count, oo + 5 * n / 6, stride);
    }
    return nt;
}

//
// Preamble search
//

X86_INLINE uint8_t X(preamble_metric1)(const uint8_t * restrict p, unsigned thres)
{
    const unsigned minp = MIN(MIN(p[0], p[2]), MIN(p[7], p[9]));
    const unsigned gap = p[1] + p[3] + p[4] + p[5] + p[6] + p[8] +
                         p[10] + p[11] + p[12] + p[13] + p[14] + p[15];
    const unsigned v = 12 * minp > gap ? MIN((12 * minp - gap) >> 1, 255u) : 0;
    return v < thres ? 0 : (uint8_t) v;
}

// X86_BYTES positions from p on. P G P G, G G G P, G P G G, G G G G: pulses 0, 2, 7 and 9; gaps 1, 8,
// 3..6 and 10..15. maddubs adds neighbours, so the even positions and the odd ones are separate sums
X86_INLINE VEC X(preamble_metrics)(const uint8_t * restrict p, VEC thres)
{
    const VEC both = V(set1_epi8)(1), even = V(set1_epi16)(1), odd = V(set1_epi16)(0x100);
    const VEC g1 = V_LOAD(p + 1), g8 = V_LOAD(p + 8);
#define PAIRS(n) V(maddubs_epi16)(V_LOAD(p + (n)), both)
#define ADD V(add_epi16)
#define GAPS(o, which) ADD(ADD(ADD(PAIRS(3 + (o)), PAIRS(5 + (o))), ADD(PAIRS(10 + (o)), PAIRS(12 + (o)))), \
                           ADD(PAIRS(14 + (o)), ADD(V(maddubs_epi16)(g1, which), V(maddubs_epi16)(g8, which))))
    const VEC gap0 = GAPS(0, even), gap1 = GAPS(1, odd);
#undef GAPS
#undef ADD
#undef PAIRS
    const VEC pulse = V(min_epu8)(V(min_epu8)(V_LOAD(p), V_LOAD(p + 2)), V(min_epu8)(V_LOAD(p + 7), V_LOAD(p + 9)));
    // (12 * pulse - gap) >> 1, 0 if negative, up to 255
    const VEC most = V(set1_epi16)(255);
    const VEC m0 = V(srli_epi16)(V(subs_epu16)(V(maddubs_epi16)(pulse, V(set1_epi16)(12)), gap0), 1);
    const VEC m1 = V(srli_epi16)(V(subs_epu16)(V(maddubs_epi16)(pulse, V(set1_epi16)(12 << 8)), gap1), 1);
    const VEC m = V_OR(V(min_epu16)(m0, most), V(slli_epi16)(V(min_epu16)(m1, most), 8));
#if X86_BITS == 512
    return _mm512_maskz_mov_epi8(_mm512_cmpge_epu8_mask(m, thres), m);
#else
    return V_AND(m, V(cmpeq_epi8)(V(max_epu8)(m, thres), m));
#endif
}

X86_INLINE int X(preamble_run)(const uint8_t * restrict pp, int nt, unsigned thres, uint8_t * restrict mm)
{
    const int stride = NU_STRIDE(nt);
    int count[6], least = 0x7fffffff;                       // positions of each phase
    for (int j = 0; j < 6; ++j) {
        count[j] = (nt + 5 - j) / 6 - 2 * LONG_FRAME - 15;  // no point in searching at the end
        least = MIN(least, count[j]);
    }

    // The inverse of X86_ORDER..: where each word goes
#define TWO(n) 2 * (n), 2 * (n) + 1
    const VEC sa = V_LANES(_mm_setr_epi8(TWO(0), TWO(3), TWO(6), TWO(1), TWO(4), TWO(7), TWO(2), TWO(5)));
    const VEC sb = V_LANES(_mm_setr_epi8(TWO(5), TWO(0), TWO(3), TWO(6), TWO(1), TWO(4), TWO(7), TWO(2)));
    const VEC sc = V_LANES(_mm_setr_epi8(TWO(2), TWO(5), TWO(0), TWO(3), TWO(6), TWO(1), TWO(4), TWO(7)));
#undef TWO
    const VEC vthres = V(set1_epi8)((char) thres);

    int i = 0;
    for (; i + X86_BYTES <= least; i += X86_BYTES) {
        VEC t[6];
        for (int j = 0; j < 6; ++j)
            t[j] = X(preamble_metrics)(pp + j * stride + i, vthres);
        // mm[6 * (i + n) + j] = t[j][n]: pairs of phases as words, then those 3 by 3
        uint8_t * restrict o = mm + 6 * i;
        for (int h = 0; h < 2; ++h) {
#define PAIR(j) (h ? V(unpackhi_epi8)(t[j], t[(j) + 1]) : V(unpacklo_epi8)(t[j], t[(j) + 1]))
            const VEC a = V(shuffle_epi8)(PAIR(0), sa), b = V(shuffle_epi8)(PAIR(2), sb), c = V(shuffle_epi8)(PAIR(4), sc);
#undef PAIR
            const VEC x = V_BLEND16(V_BLEND16(a, b, 0x92), c, 0x24);
            const VEC y = V_BLEND16(V_BLEND16(a, b, 0x24), c, 0x49);
            const VEC z = V_BLEND16(V_BLEND16(a, b, 0x49), c, 0x92);
#define OUT(l) do { \
                _mm_storeu_si128((__m128i *) (o + 96 * (l) + 48 * h), V_LANE(x, l)); \
                _mm_storeu_si128((__m128i *) (o + 96 * (l) + 48 * h + 16), V_LANE(y, l)); \
                _mm_storeu_si128((__m128i *) (o + 96 * (l) + 48 * h + 32), V_LANE(z, l)); \
            } while (0)
            OUT(0);
#if X86_BITS >= 256
            OUT(1);
#endif
#if X86_BITS == 512
            OUT(2);
            OUT(3);
#endif
#undef OUT
        }
    }

    for (int j = 0; j < 6; ++j)
        for (int n = i; n < count[j]; ++n)
            mm[6 * n + j] = X(preamble_metric1)(pp + j * stride + n, thres);
    return METRIC_SIZE(nt);
}

//
// Input conversion, as the generic iqdata_conv_* (dsp/helpers/demod2400x_iqconv.h)
//

X86_INLINE VEC X(iq_clamp)(VEC v)
{
    return V(max_epi16)(V(min_epi16)(v, V(set1_epi16)(2047)), V(set1_epi16)(-2048));
}

// Exact floor(sqrt(x)) for x <= 2^29, so that its square is one madd
X86_INLINE VEC X(iq_sqrt)(VEC x)
{
    // -ffast-math lets the compiler use an estimate, so this is within one either way
    const VEC one = V(set1_epi32)(1);
    VEC q = V(cvttps_epi32)(V(add_ps)(V(sqrt_ps)(V(cvtepi32_ps)(x)), V(set1_ps)(1.0f / 64)));
#if X86_BITS == 512
    q = _mm512_mask_sub_epi32(q, _mm512_cmpgt_epi32_mask(_mm512_madd_epi16(q, q), x), q, one);
    const VEC next = _mm512_add_epi32(q, one);
    return _mm512_mask_mov_epi32(next, _mm512_cmpgt_epi32_mask(_mm512_madd_epi16(next, next), x), q);
#else
    q = V(add_epi32)(q, V(cmpgt_epi32)(V(madd_epi16)(q, q), x));
    const VEC next = V(add_epi32)(q, one);
    return V(add_epi32)(next, V(cmpgt_epi32)(V(madd_epi16)(next, next), x));
#endif
}

// Sum of unsigned 32-bit lanes
X86_INLINE uint64_t X(iq_sum)(VEC v)
{
    uint32_t a[X86_BYTES / 4];
    uint64_t s = 0;
    V_STORE(a, v);
    for (int n = 0; n < X86_BYTES / 4; ++n)
        s += a[n];
    return s;
}

// Sum of the 128-bit lanes
X86_INLINE __m128i X(iq_fold)(VEC v)
{
#if X86_BITS == 512
    const __m256i h = _mm256_add_epi16(_mm512_castsi512_si256(v), _mm512_extracti64x4_epi64(v, 1));
    return _mm_add_epi16(_mm256_castsi256_si128(h), _mm256_extracti128_si256(h, 1));
#elif X86_BITS == 256
    return _mm_add_epi16(_mm256_castsi256_si128(v), _mm256_extracti128_si256(v, 1));
#else
    return v;
#endif
}

// Raw samples as 12-bit I and Q
#define X86_RAW_uc8(p) V(sub_epi16)(V(slli_epi16)(V(cvtepu8_epi16)(V_HALF(p)), 4), V(set1_epi16)(2040))
#define X86_RAW_sc16(p) V(srai_epi16)(V_LOAD(p), 4)
#define X86_RAW_sc16q11(p) X(iq_clamp)(V_LOAD(p))

// IQ_DC_BLOCK samples at a time. A lane adds up to 16 * 2^23 / (X86_BITS / 32) per block
#define X86_IQ_SUMS 64

#define X86_IQ_RUN(fmt, type) \
X86_INLINE void X(iq_run_ ## fmt)(const type * restrict in, uint16_t * restrict out_u, unsigned len, \
                                  const int32_t *dc_in, int32_t *dc_out, double *out_level, double *out_power) \
{ \
    enum { N = X86_BITS / 32, PARTS = IQ_DC_BLOCK / N }; \
    int16_t * restrict out = (int16_t *) out_u; \
    int32_t off_i = dc_in[0], off_q = dc_in[1]; \
    uint64_t sum_level = 0, sum_power = 0; \
    unsigned n = 0; \
    while (n + IQ_DC_BLOCK <= len) { \
        VEC level = V_ZERO, power = V_ZERO; \
        for (int b = 0; b < X86_IQ_SUMS && n + IQ_DC_BLOCK <= len; ++b, n += IQ_DC_BLOCK) { \
            VEC r[PARTS], s = V_ZERO; \
            for (int k = 0; k < PARTS; ++k) { \
                r[k] = X86_RAW_ ## fmt(in + n + k * N); \
                s = V(add_epi16)(s, r[k]); \
            } \
            /* I and Q sums; 16 samples of 12 bits fit in 16 bits */ \
            __m128i t = X(iq_fold)(s); \
            t = _mm_add_epi16(t, _mm_shuffle_epi32(t, 0x4e)); \
            t = _mm_add_epi16(t, _mm_shuffle_epi32(t, 0xb1)); \
            const int32_t sums = _mm_cvtsi128_si32(t); \
            const int32_t corr_i = (off_i + (1 << (IQ_DC_SHIFT - 1))) >> IQ_DC_SHIFT; \
            const int32_t corr_q = (off_q + (1 << (IQ_DC_SHIFT - 1))) >> IQ_DC_SHIFT; \
            off_i += (int16_t) sums - IQ_DC_BLOCK * corr_i; \
            off_q += (sums >> 16) - IQ_DC_BLOCK * corr_q; \
            const VEC corr = V(set1_epi32)((int32_t) ((uint32_t) corr_q << 16 | (uint16_t) corr_i)); \
            for (int k = 0; k < PARTS; ++k) { \
                const VEC x = X(iq_clamp)(V(sub_epi16)(r[k], corr)); \
                V_STORE(out + 2 * (n + k * N), x); \
                const VEC m = V(madd_epi16)(x, x); \
                power = V(add_epi32)(power, m); \
                level = V(add_epi32)(level, X(iq_sqrt)(V(slli_epi32)(m, IQ_LEVEL_SHIFT))); \
            } \
        } \
        sum_level += X(iq_sum)(level); \
        sum_power += X(iq_sum)(power); \
    } \
    dc_out[0] = off_i; \
    dc_out[1] = off_q; \
    if (n < len) { \
        int16_t raw[2 * IQ_DC_BLOCK]; \
        iqconv_raw_ ## fmt(in + n, raw, len - n); \
        iqconv_dc_block(raw, out + 2 * n, len - n, dc_out, &sum_level, &sum_power); \
    } \
    iqconv_stats(sum_level, sum_power, len, out_level, out_power); \
}

X86_IQ_RUN(uc8, uc8_t)
X86_IQ_RUN(sc16, sc16_t)
X86_IQ_RUN(sc16q11, sc16_t)
