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
#if defined(__GNUC__) && defined(__x86_64__)
#define AIRSPY_X86
#include <immintrin.h>
#include "cpu.h"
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

#ifdef __ARM_NEON
// Multiply (and add) the high halves of two vectors. With vget_high_s16(), gcc moves them to another
// register first
static inline __attribute__((always_inline)) int32x4_t mullHigh(int16x8_t a, int16x8_t b)
{
#ifdef __aarch64__
    return vmull_high_s16(a, b);
#else
    return vmull_s16(vget_high_s16(a), vget_high_s16(b));
#endif
}

static inline __attribute__((always_inline)) int32x4_t mlalHigh(int32x4_t s, int16x8_t a, int16x8_t b)
{
#ifdef __aarch64__
    return vmlal_high_s16(s, a, b);
#else
    return vmlal_s16(s, vget_high_s16(a), vget_high_s16(b));
#endif
}

// As filterOne(), without the last steps: lanes [I, Q, I, Q], where I and Q are each split over two
static inline __attribute__((always_inline))
int32x4_t filterSums(const uint16_t * restrict x, const int16x8_t * restrict c, unsigned taps)
{
    const int16x8_t v0 = vld1q_s16((const int16_t *) x);
    int32x4_t a = vmull_s16(vget_low_s16(v0), vget_low_s16(c[0])), b = mullHigh(v0, c[0]);
    for (unsigned k = 8; k < taps; k += 8) {
        const int16x8_t v = vld1q_s16((const int16_t *) x + k);
        a = vmlal_s16(a, vget_low_s16(v), vget_low_s16(c[k / 8]));
        b = mlalHigh(b, v, c[k / 8]);
    }
    return vaddq_s32(a, b);
}

// Outputs [I0 Q0 I1 Q1] from their sums, rounded
static inline __attribute__((always_inline))
int16x4_t filterPair(int32x4_t p, int32x4_t q)
{
    const int32x4_t s = vaddq_s32(vcombine_s32(vget_low_s32(p), vget_low_s32(q)),
                                  vcombine_s32(vget_high_s32(p), vget_high_s32(q)));
    return vmovn_s32(vrshrq_n_s32(s, AIRSPY_SHIFT));
}

// filterRun() for 4 outputs at a time, as long as possible. For one phase, and a step that turns
// the mixer by 90 degrees each time, so 4 outputs go round once. Nothing leaves the NEON registers,
// which takes longer than the filter itself
static inline __attribute__((always_inline))
unsigned filterRun4(const int16_t * restrict coeffs, const uint16_t * restrict x, unsigned pos, unsigned end, unsigned n,
                    int16_t ** restrict outp, const unsigned *turn, unsigned taps, unsigned step)
{
    // For each turn: swap I and Q?, then negate? (turn 0: re, im; 1: im, -re; 2: -re, -im; 3: -im, re)
    static const int16_t swaps[8 + 6] = { 0, 0, -1, -1, 0, 0, -1, -1,  0, 0, -1, -1, 0, 0 };
    static const int16_t negates[8 + 6] = { 0, 0, 0, -1, -1, -1, -1, 0,  0, 0, 0, -1, -1, -1 };
    const uint16x8_t swap = vreinterpretq_u16_s16(vld1q_s16(swaps + 2 * *turn));
    const int16x8_t negate = vld1q_s16(negates + 2 * *turn);
    const int16x8_t high = vdupq_n_s16(2047), low = vdupq_n_s16(-2048);
    int16_t *out = *outp;

    int16x8_t c[AIRSPY_MAX_TAPS / 8];
    for (unsigned k = 0; k < taps / 8; k++)
        c[k] = vld1q_s16(coeffs + 8 * k);

    while (pos + 3 * step < end && pos + 3 * step + taps <= n) {
        const int16x4_t o01 = filterPair(filterSums(x + pos, c, taps), filterSums(x + pos + step, c, taps));
        const int16x4_t o23 = filterPair(filterSums(x + pos + 2 * step, c, taps), filterSums(x + pos + 3 * step, c, taps));
        int16x8_t v = vcombine_s16(o01, o23);
        v = vbslq_s16(swap, vrev32q_s16(v), v);
        v = vsubq_s16(veorq_s16(v, negate), negate);
        vst1q_s16(out, vmaxq_s16(vminq_s16(v, high), low));
        out += 8;
        pos += 4 * step;
    }
    *outp = out;
    return pos;
}
#endif

#ifdef AIRSPY_X86
// The phases, steps and mixer all start again after 12 outputs, for each of the sample rates. Negating
// comes after rounding, as in filterRun()
#define X86_PERIOD 12
struct x86_plan {
    int16_t c[X86_PERIOD][2][AIRSPY_MAX_TAPS] __attribute__((aligned(32)));     // for each of the 2 values of an output
    int32_t negate[X86_PERIOD][2] __attribute__((aligned(16)));                 // 0 or -1
    unsigned at[X86_PERIOD + 1];                                                // first tap
};

static void planX86(const struct airspy_state *s, struct x86_plan *p)
{
    unsigned phase = s->phase, turn = s->turn, at = 0;
    for (unsigned o = 0; o < X86_PERIOD; o++) {
        const int16_t *c = s->coeffs + phase * s->taps;
        // Turn 0: re, im; 1: im, -re; 2: -re, -im; 3: -im, re. Even taps give re, odd ones im
        for (unsigned v = 0; v < 2; v++) {
            for (unsigned k = 0; k < s->taps; k++)
                p->c[o][v][k] = (k & 1) == ((v + turn) & 1) ? c[k] : 0;
            p->negate[o][v] = -(int32_t) (((turn + v) & 3) >= 2);
        }
        p->at[o] = at;
        at += s->step[phase];
        turn = (turn + s->step[phase]) & 3;
        if (++phase == s->phases)
            phase = 0;
    }
    p->at[X86_PERIOD] = at;
}

// The sums of outputs o and o + 1
__attribute__((target("avx2"), always_inline))
static inline __m128i sumsAvx2(const uint16_t * restrict x, const struct x86_plan * restrict p, unsigned o, unsigned taps)
{
    __m256i s[4];
    for (unsigned j = 0; j < 4; j++) {
        const uint16_t *in = x + p->at[o + j / 2];
        const int16_t *c = p->c[o + j / 2][j & 1];
        s[j] = _mm256_madd_epi16(_mm256_loadu_si256((const __m256i *) in), _mm256_load_si256((const __m256i *) c));
        for (unsigned k = 16; k < taps; k += 16)
            s[j] = _mm256_add_epi32(s[j], _mm256_madd_epi16(_mm256_loadu_si256((const __m256i *) (in + k)), _mm256_load_si256((const __m256i *) (c + k))));
    }
    const __m256i h = _mm256_hadd_epi32(_mm256_hadd_epi32(s[0], s[1]), _mm256_hadd_epi32(s[2], s[3]));
    return _mm_add_epi32(_mm256_castsi256_si128(h), _mm256_extracti128_si256(h, 1));
}

__attribute__((target("sse4.2"), always_inline))
static inline __m128i sumsSse42(const uint16_t * restrict x, const struct x86_plan * restrict p, unsigned o, unsigned taps)
{
    __m128i s[4];
    for (unsigned j = 0; j < 4; j++) {
        const uint16_t *in = x + p->at[o + j / 2];
        const int16_t *c = p->c[o + j / 2][j & 1];
        s[j] = _mm_madd_epi16(_mm_loadu_si128((const __m128i *) in), _mm_load_si128((const __m128i *) c));
        for (unsigned k = 8; k < taps; k += 8)
            s[j] = _mm_add_epi32(s[j], _mm_madd_epi16(_mm_loadu_si128((const __m128i *) (in + k)), _mm_load_si128((const __m128i *) (c + k))));
    }
    return _mm_hadd_epi32(_mm_hadd_epi32(s[0], s[1]), _mm_hadd_epi32(s[2], s[3]));
}

// filterRun() for whole periods, as long as possible: 4 outputs at a time
#define X86_RUN(name, isa, sums) \
__attribute__((target(isa), always_inline)) \
static inline unsigned name ## Taps(const struct x86_plan * restrict p, const uint16_t * restrict x, unsigned pos, unsigned end, \
                                    unsigned n, int16_t ** restrict outp, unsigned taps) \
{ \
    const __m128i round = _mm_set1_epi32(1 << (AIRSPY_SHIFT - 1)); \
    const __m128i high = _mm_set1_epi16(2047), low = _mm_set1_epi16(-2048); \
    const unsigned last = p->at[X86_PERIOD - 1]; \
    int16_t *out = *outp; \
    while (pos + last < end && pos + last + taps <= n) { \
        for (unsigned o = 0; o < X86_PERIOD; o += 4, out += 8) { \
            __m128i v[2]; \
            for (unsigned j = 0; j < 2; j++) { \
                const __m128i negate = _mm_load_si128((const __m128i *) p->negate[o + 2 * j]); \
                v[j] = _mm_srai_epi32(_mm_add_epi32(sums(x + pos, p, o + 2 * j, taps), round), AIRSPY_SHIFT); \
                v[j] = _mm_sub_epi32(_mm_xor_si128(v[j], negate), negate); \
            } \
            _mm_storeu_si128((__m128i *) out, _mm_max_epi16(_mm_min_epi16(_mm_packs_epi32(v[0], v[1]), high), low)); \
        } \
        pos += p->at[X86_PERIOD]; \
    } \
    *outp = out; \
    return pos; \
} \
__attribute__((target(isa))) \
static unsigned name(const struct airspy_state *s, const uint16_t *x, unsigned pos, unsigned end, unsigned n, int16_t **outp) \
{ \
    struct x86_plan p; \
    planX86(s, &p); \
    /* Constant sizes let the compiler unroll the filter */ \
    switch (s->taps) { \
    case 48: return name ## Taps(&p, x, pos, end, n, outp, 48); \
    case 80: return name ## Taps(&p, x, pos, end, n, outp, 80); \
    default: return name ## Taps(&p, x, pos, end, n, outp, 96); \
    } \
}
X86_RUN(filterAvx2, "avx2", sumsAvx2)
X86_RUN(filterSse42, "sse4.2", sumsSse42)
#endif

// All outputs whose first tap is before 'end' and that fit in the n samples at x. Returns the
// position of the next output's first tap (can be more than n)
static inline __attribute__((always_inline))
unsigned filterRun(struct airspy_state *s, const uint16_t * restrict x, unsigned pos, unsigned end, unsigned n,
                   int16_t ** restrict outp, unsigned taps, unsigned phases)
{
    int16_t *out = *outp;
    unsigned phase = s->phase, turn = s->turn;

#ifdef __ARM_NEON
    if (phases == 1 && (s->step[0] & 3) == 1)
        pos = filterRun4(s->coeffs, x, pos, end, n, &out, &turn, taps, s->step[0]);
#endif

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
#ifdef AIRSPY_X86
    static int simd = -1;
    if (simd < 0)
        simd = cpu_supports_avx2() ? 2 : cpu_supports_sse42() ? 1 : 0;
    if (simd && end - pos >= 1024 && pos < end)         // not for the few that start in the last call's samples
        pos = (simd == 2 ? filterAvx2 : filterSse42)(s, x, pos, end, n, out);
#endif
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
