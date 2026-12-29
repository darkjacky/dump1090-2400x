// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// demod_2400x.c: 2.4MHz Mode S demodulator working on I/Q samples
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.
//
// This file is distributed in the hope that it will be useful, but
// WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.

#include "dump1090.h"

#ifdef DEMOD_2400X

#include <assert.h>
#include <time.h>

// Stage profile, printed at exit: build with CPPFLAGS=-DDEMOD_PROFILE (x86 cycles, elsewhere ns)
#ifdef DEMOD_PROFILE
enum { PF_UPSAMPLE, PF_LOCATE, PF_SEARCH, PF_PHASE, PF_SECOND, PF_SCORE, PF_COHERENT, PF_COHSCORE, PF_ACCEPT, PF_USE, PF_SUBTRACT, PF_REMOVE, PF_REFRESH, PF_AGAIN, PF_N };
static struct { uint64_t t, n; } prof[PF_N];
static inline uint64_t profNow(void)
{
#if defined(__x86_64__)
    return __builtin_ia32_rdtsc();
#else
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t) t.tv_sec * 1000000000U + (uint64_t) t.tv_nsec;
#endif
}
static void profReport(void)
{
    static const char *name[PF_N] = { "upsample12", "locate_preamble", "search (all below)", " best phase", " second half", " score", " coherent kernel", " coherent score", " accepted: decode, timing", " accepted: useModesMessage", "subtract, search again", " remove", " refresh", " search again" };
    const double all = prof[PF_UPSAMPLE].t + prof[PF_LOCATE].t + prof[PF_SEARCH].t;
    for (int i = 0; i < PF_N; i++)
        fprintf(stderr, "prof %-28s %5.1f%% %9llu calls %9.0f each\n", name[i], 100.0 * prof[i].t / all,
                (unsigned long long) prof[i].n, prof[i].n ? (double) prof[i].t / prof[i].n : 0);
}
#define PROF(s, ...) do { const uint64_t t0_ = profNow(); __VA_ARGS__; prof[s].t += profNow() - t0_; prof[s].n++; } while (0)
#else
#define PROF(s, ...) do { __VA_ARGS__; } while (0)
#endif

#ifdef __ARM_NEON
#include <arm_neon.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif
#include "dsp/helpers/demod2400x_dsp.h"
#include "dsp/helpers/demod2400x_coeffs.h"
#ifdef DEMOD_2400X_COHERENT
// Coherent second pass (demod_2400x_coherent.c): frames whose magnitude bits fail
// the CRC are decoded again coherently. Statistics are printed at exit with COHERENT_STATS
// (settings in demod_2400x_coherent.h).
#include "demod_2400x_coherent.h"

#include <time.h>

// Coherent second pass statistics (experiment)
static struct {
    unsigned long attempts, coherent, rescued, rescued_known, rescued_unknown;
    unsigned long mixed[2];                 // rescued with one half from the magnitude bits
    unsigned long rescued_long;             // rescued 112-bit frames
    unsigned long diag_frames, diag_mag_err[4], diag_coh_err[4], diag_coh_worse, diag_coh_better;
    double seconds;
    unsigned long q_attempts[17], q_coherent[17], q_rescued[17];    // by magnitude quality / 16
} coh_stats;

static double cohNow(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + 1e-9 * t.tv_nsec;
}

static void cohReport(void)
{
    fprintf(stderr, "coherent: quality gate %u, rho2 gate %.2f\n", COHERENT_GATE, COHERENT_RHO2 / 1024.0);
    fprintf(stderr, "coherent: %lu attempts, %lu coherent (rho2), %lu rescued (%lu known aircraft, %lu unknown), %.0f ms\n",
            coh_stats.attempts, coh_stats.coherent, coh_stats.rescued, coh_stats.rescued_known, coh_stats.rescued_unknown,
            coh_stats.seconds * 1e3);
    fprintf(stderr, "coherent: rescued %lu long frames; %lu with the magnitude second half, %lu with the magnitude first half\n",
            coh_stats.rescued_long, coh_stats.mixed[0], coh_stats.mixed[1]);
    fprintf(stderr, "coherent by magnitude quality: quality attempts coherent rescued\n");
    for (int b = 0; b < 17; b++)
        if (coh_stats.q_attempts[b])
            fprintf(stderr, "  %3d-%3d %8lu %7lu %6lu\n", 16 * b, 16 * b + 15,
                    coh_stats.q_attempts[b], coh_stats.q_coherent[b], coh_stats.q_rescued[b]);
    if (coh_stats.diag_frames)
        fprintf(stderr, "coherent diag: %lu accepted frames; bit errors 0/1/2/3+: magnitude %lu/%lu/%lu/%lu, "
                "coherent %lu/%lu/%lu/%lu; coherent better %lu, worse %lu\n",
                coh_stats.diag_frames,
                coh_stats.diag_mag_err[0], coh_stats.diag_mag_err[1], coh_stats.diag_mag_err[2], coh_stats.diag_mag_err[3],
                coh_stats.diag_coh_err[0], coh_stats.diag_coh_err[1], coh_stats.diag_coh_err[2], coh_stats.diag_coh_err[3],
                coh_stats.diag_coh_better, coh_stats.diag_coh_worse);
}

static int scoreIsKnown(int score)
{
    switch (score) {
    case SR_UNRELIABLE_KNOWN: case SR_DF18_2ERROR_KNOWN: case SR_DF17_2ERROR_KNOWN:
    case SR_DF11_IID_1ERROR_KNOWN: case SR_DF11_ACQ_1ERROR_KNOWN: case SR_DF11_IID_KNOWN:
    case SR_DF18_1ERROR_KNOWN: case SR_DF17_1ERROR_KNOWN: case SR_DF11_ACQ_KNOWN:
    case SR_DF18_KNOWN: case SR_DF17_KNOWN:
        return 1;
    default:
        return 0;
    }
}

static unsigned bitErrors(const uint8_t *a, const uint8_t *b, int bits)
{
    unsigned n = 0;
    for (int i = 0; i < bits / 8; i++)
        n += (unsigned) __builtin_popcount(a[i] ^ b[i]);
    return n;
}
#endif /* DEMOD_2400X_COHERENT */

// New samples per pass. Each FIFO buffer (about 131k samples) is demodulated in
// pieces this size, so the 12 MHz data (5 bytes per input sample) stays in the
// L2 cache between the upsample, the preamble search and the decodes (on a Pi 4 all cores
// share it, and 8192 is 6% faster than 32768 next to another SDR decoder). Only this
// demodulator: the FIFO, the SDR drivers and the stock demodulator are unchanged.
#ifndef DEMOD_BLOCK
#define DEMOD_BLOCK 8192
#endif

// The metric index is this many 12 MHz samples (3 input samples, the FIR delay)
// before the true start of the preamble
#define UPSAMPLE_DELAY 15

// The 12 MHz samples are 8-bit log powers (demod_log8()), whatever USE_MAGNITUDE says
#ifndef PEAMBLE_THRES
#define PEAMBLE_THRES 86      // (12 L(minp) - sum L(gaps)) / 2, see demod2400x_dsp.h
#endif
#ifndef DATA_THRES
#define DATA_THRES    65      // decode_bits() quality, see demod2400x_dsp.h
#endif
#define DATA2_THRES   ((4*DATA_THRES)/5)

// In use: the defaults, or those in Modes
static unsigned preamble_thres = PEAMBLE_THRES, data_thres = DATA_THRES;


// Static data
struct staticdata_t {

    int usize;
    uint8_t *udata;

    int msize;
    uint8_t *metric;

    unsigned prev_mlen;     // new samples in the previous buffer (0 = no previous buffer)
    int inside_end, inside_level;   // with Modes.decoder.search_inside: end and level of the last decoded frame
    int next_start;         // first peak position to search in this buffer (skips the rest of a
                            // frame decoded at the end of the previous buffer)

    // Adaptive gain input, as demod_2400.c: 2.4 MHz magnitudes (0..65535) of this piece
    // (from getMagnitude(), shared with the stock demodulators) and the first sample not
    // yet passed to adaptive_update()
    uint16_t *amag;         // NULL when adaptive gain is off
    unsigned adaptive_end;
};

// One preamble candidate
struct candidate {
    int pos;                            // metric index = 12 MHz sample index from mag->data[0]
    unsigned quality;                   // data quality of the first 56 bits (0..176, decode_bits())
    unsigned metric;                    // preamble metric at the peak
    unsigned quality2;                  // the same for the second 56 bits (0..256 if from the coherent pass)
    uint8_t msg[MODES_LONG_MSG_BYTES];  // demodulated frame
};

// --subtract: frames decoded in this piece, and those of the previous one that run into it
#define REMOVE_MAX 256
struct removed {
    int pos;                            // metric index
    int start, bits, cut;               // data bits (12 MHz), those before the piece already dropped
    uint8_t msg[MODES_LONG_MSG_BYTES];
    float level;
    float under;                        // power where the frame has no pulse, in the worst part
};
static struct removed removed_all[SDR_MAX_RADIOS][REMOVE_MAX], *removed = removed_all[0];      // per radio
static int removed_counts[SDR_MAX_RADIOS], removed_n;
static float floors[SDR_MAX_RADIOS];     // quiet level between the pulses of frames
#ifndef SUBTRACT_OFFSET
#define SUBTRACT_OFFSET 110             // from fineTiming() to the start of the data bits, for the RTL-SDR and the Airspy
#endif
static int second_pass;                 // searching what is left after subtracting
static int search_to;                   // .. until here
#define LATER_MAX 1024
static struct candidate later[LATER_MAX];       // candidates whose expensive attempts wait until it's known if anything can be subtracted
static int later_n, retry;                      // retry: making those attempts

// Subtract frames with this many times the quiet level in their empty chips. All of them (0): 0.5% more messages, for a quarter more CPU
#define SUBTRACT_UNDER 3
// Added in the second search, to the data threshold (this skips nothing that the coherent decoder could
// still use) and to the thresholds of coherentGate()
#define SUBTRACT_DATA_THRES 20
#define SUBTRACT_GATE 75

struct span { int from, to; };          // 'to' isn't included
static const struct span *spans;        // the changed samples
static int spans_n, span_at;
static struct { unsigned long removed, failed, found, spans, samples, searched, total; } sub_stats;



#ifdef DEMOD_2400X_COHERENT
// Sample dump for offline algorithm development (COHERENT_SAMPLES). One record per
// frame, little-endian:
//   int32 accepted (1: CRC-checked frame, 0: candidate that failed)
//   int32 pos (12 MHz position chosen by the magnitude decoder)
//   uint32 quality, quality2 (magnitude, first and second 56 bits)
//   int32 score; uint32 addr (0 if not accepted)
//   uint8 mag_msg[14] (magnitude bits), uint8 good_msg[14] (corrected bits if accepted)
//   int32 chips[240][2]: complex filter outputs (I, Q) at pos + 6k, before rounding;
//   k = 0..15 preamble, 16 + 2i and 17 + 2i the two chips of bit i
// Each chip is checked against the log power the decoder used (same rounding and log).
static struct { FILE *f; unsigned gate; unsigned long written, accepted, rejected, checked, mismatches; } dump;

static void dumpReport(void)
{
    fprintf(stderr, "samples: %lu records (%lu accepted, %lu failed candidates); "
            "%lu chips checked against udata, %lu mismatches\n",
            dump.written, dump.accepted, dump.rejected, dump.checked, dump.mismatches);
    if (dump.f)
        fclose(dump.f);
}

static void dumpFrame(const int16_t *iq, unsigned iq_len, const struct candidate *c, int accepted,
                      int score, uint32_t addr, const uint8_t *good_msg, const uint8_t *udata, int nt)
{
    static int init;
    if (!init) {
        const char *s = COHERENT_SAMPLES;
        init = 1;
        if (s && (dump.f = fopen(s, "wb")) == NULL)
            perror(s);
        dump.gate = COHERENT_SAMPLES_GATE;
        if (dump.f)
            atexit(dumpReport);
    }
    if (!dump.f || (!accepted && c->quality < dump.gate))
        return;

    int32_t chips[COHERENT_CHIPS][2];
    if (coherentChips(iq, iq_len, c->pos, chips, COHERENT_CHIPS) < 0)
        return;

    // Same rounding and log as upsample12: must equal what the magnitude decoder saw
    const int stride = NU_STRIDE(nt);
    for (int k = 0; k < COHERENT_CHIPS; k++) {
        const int t = c->pos + 6 * k;
        const int32_t si = (chips[k][0] + UPSAMPLE_ROUND) >> UPSAMPLE_SHIFT;
        const int32_t sq = (chips[k][1] + UPSAMPLE_ROUND) >> UPSAMPLE_SHIFT;
        const unsigned m = demod_log8((uint32_t) (si * si) + (uint32_t) (sq * sq));
        dump.checked++;
        if (t < nt && m != udata[(t % 6) * stride + t / 6])
            dump.mismatches++;
    }

    const int32_t hdr[6] = { accepted, c->pos, (int32_t) c->quality, (int32_t) c->quality2, score, (int32_t) addr };
    static const uint8_t zeros[14];
    fwrite(hdr, sizeof(hdr), 1, dump.f);
    fwrite(c->msg, 1, 14, dump.f);
    fwrite(good_msg ? good_msg : zeros, 1, 14, dump.f);
    fwrite(chips, sizeof(chips), 1, dump.f);
    dump.written++;
    if (accepted) dump.accepted++; else dump.rejected++;
}
#endif /* DEMOD_2400X_COHERENT */

// Allocate holding buffers
static int allocBuffer(int nsize, int *osize, void **bptr) {

   void *nptr;
   if (nsize > *osize) {

       if ((nptr = realloc(*bptr, nsize)) == NULL) {

          free(*bptr);
          *bptr = NULL;
          *osize = 0;
          return -1;
       }

       *bptr = nptr;
       *osize = nsize;
   }

   return 0;
}


// Allocate buffers
static int allocateBuffers(struct staticdata_t *stdata, int totalLength) {

   int nt = NU_SAMP(totalLength);
   int stride = NU_STRIDE(nt);
   int mt = METRIC_SIZE(nt);

   if (allocBuffer(6*stride*sizeof(uint8_t), &stdata->usize, (void **)&stdata->udata) < 0) return -1;
   if (allocBuffer(mt*sizeof(uint8_t), &stdata->msize, (void **)&stdata->metric) < 0) return -1;

   return 0;
}


//#define CHECK_METRIC
#ifdef CHECK_METRIC
static void checkMetric(const uint8_t *metric, int mlen) {

    unsigned max_noise = 0;
    unsigned sum_noise = 0;
    for (int i = 0; i < mlen>>1; i++) {

        if (metric[i] > max_noise)
            max_noise = metric[i];

        sum_noise += metric[i];
    }
    unsigned peak1 = 0, peak2 = 0;
    int pos1 = 0, pos2 = 0;

    /* Find largest peak */
    for (int i = mlen >> 1; i < mlen; i++) {
        if (metric[i] > peak1) {
            peak1 = metric[i];
            pos1 = i;
        }
    }

    /* Find largest peak sufficiently far away */
    #define SEP 6
    for (int i = mlen >> 1; i < mlen; i++) {
        if ((i > pos1 ? i - pos1 : pos1 - i) < SEP)
            continue;
        if (metric[i] > peak2) {
            peak2 = metric[i];
            pos2 = i;
        }
    }

    fprintf(stderr, "noise=%u avg=%u p1=%u@%d p2=%u@%d\n"
            "nr=%.2f fr=%.2f\n",
            max_noise,
            sum_noise/(unsigned)(mlen>>1),
            peak1, pos1,
            peak2, pos2,
            (double)peak1/max_noise,
            (double)peak1/peak2);
}
#endif


// Decode 56 bits starting at metric position 'pos'; returns a quality score (0..176)
static inline __attribute__((always_inline))
unsigned decodeShortAdbsData(int pos, const uint8_t * restrict udata, int nt, uint8_t * restrict msg)
{
    unsigned quality;
    starch_decode_bits(&udata[(pos % 6) * NU_STRIDE(nt) + pos / 6 + 16], SHORT_FRAME / 8, msg, &quality);
    return quality;
}


// Is metric position 'p' a preamble peak?
static inline __attribute__((always_inline)) int isPeak(const uint8_t *metric, int p)
{
    unsigned m0 = metric[p - 1], m1 = metric[p], m2 = metric[p + 1];

    return m1 >= preamble_thres && m1 >= m0 && m1 > m2;
}


// First peak from position p up to and including 'last', or last + 1 (p if that's already more). The
// metric is 0 below the threshold, so a value above the next one isn't
static inline __attribute__((always_inline)) int nextPeak(const uint8_t *metric, int p, int last)
{
#if defined(__ARM_NEON) || defined(__SSE2__)
    for (; p + 15 <= last; p += 16) {
        const uint8_t *m = metric + p;
#ifdef __ARM_NEON
        const uint8x16_t v = vld1q_u8(m);
        const uint8x16_t peak = vandq_u8(vcgeq_u8(v, vld1q_u8(m - 1)), vcgtq_u8(v, vld1q_u8(m + 1)));
        const uint64_t bits = vget_lane_u64(vreinterpret_u64_u8(vshrn_n_u16(vreinterpretq_u16_u8(peak), 4)), 0);
        if (bits)
            return p + __builtin_ctzll(bits) / 4;
#else
        const __m128i v = _mm_loadu_si128((const __m128i *) m);
        const __m128i before = _mm_loadu_si128((const __m128i *) (m - 1)), after = _mm_loadu_si128((const __m128i *) (m + 1));
        const __m128i ge = _mm_cmpeq_epi8(_mm_max_epu8(v, before), v), le = _mm_cmpeq_epi8(_mm_max_epu8(v, after), after);
        const unsigned bits = (unsigned) _mm_movemask_epi8(_mm_andnot_si128(le, ge));
        if (bits)
            return p + __builtin_ctz(bits);
#endif
    }
#endif
    while (p <= last && !isPeak(metric, p))
        ++p;
    return p;
}


// Try the peak and its two neighbours, keep the one whose first 56 bits look best
static void bestPhase(int peak, const uint8_t *udata, int nt, struct candidate *c)
{
    // Which one is best can't be predicted, so no branches
    uint8_t msg[3][8];
    unsigned q[3];
    for (int k = 0; k < 3; k++)
        q[k] = decodeShortAdbsData(peak - 1 + k, udata, nt, msg[k]);
    const int first = q[1] > q[0], best = q[2] > MAX(q[0], q[1]) ? 2 : first;
    c->pos = peak - 1 + best;
    c->quality = q[best];
    memcpy(c->msg, msg[best], MODES_SHORT_MSG_BYTES);
}


// scoreModesMessage() can correct the DF field, including the bit that selects 56 or 112
// bits, so the frame length is only known after scoring. But many received DFs can't become
// a long frame, or any frame, with the error correction in use: those need no second half,
// or no scoring (see modesUsableDFs(); the options don't change while running)
static uint32_t usable_dfs, long_dfs;

static inline int dfIn(uint32_t set, const uint8_t *msg)
{
    return (set >> (msg[0] >> 3)) & 1;
}

// scoreModesMessage(), without the work for DFs it always rejects
static inline int scoreFrame(const uint8_t *msg)
{
    return dfIn(usable_dfs, msg) ? (int) scoreModesMessage(msg) : (int) SR_UNKNOWN_DF;
}


#ifdef DEMOD_2400X_COHERENT
// The latest candidates (positions relative to the current piece), to see which ones overlap
#define RECENT_N 16
static struct recent { int pos; int strength; } recent_all[SDR_MAX_RADIOS][RECENT_N], *recent = recent_all[0];     // per radio
static unsigned recent_n;
static int gate_crc = COHERENT_GATE_SCORE, gate_parity = COHERENT_GATE_SCORE;

static inline int candidateStrength(const struct candidate *c)
{
    return (int) (c->quality + MIN(c->metric, COHERENT_METRIC_CAP) / 3);
}

static inline void recentAdd(const struct candidate *c)
{
    recent[recent_n % RECENT_N].pos = c->pos;
    recent[recent_n % RECENT_N].strength = candidateStrength(c);
    recent_n++;
}

// Is a candidate the magnitude bits didn't decode (the last one added) worth a coherent attempt?
static inline int coherentGate(const struct candidate *c)
{
    if (c->quality < COHERENT_GATE)
        return 0;
    if (!COHERENT_GATE_SCORE)
        return 1;

    const uint32_t common = (1U << 0) | (1U << 4) | (1U << 5) | (1U << 11) | (1U << 17) | (1U << 20) | (1U << 21);
    const uint32_t rare = (1U << 16) | (1U << 18);
    const uint32_t parity = (1U << 0) | (1U << 4) | (1U << 5) | (1U << 16) | (1U << 20) | (1U << 21);
    const int need = (dfIn(parity, c->msg) ? gate_parity : gate_crc) + (dfIn(common, c->msg) ? 0 : dfIn(rare, c->msg) ? COHERENT_GATE_RARE :
                                            dfIn(usable_dfs, c->msg) ? COHERENT_GATE_FIXABLE : COHERENT_GATE_OTHER);
    const int own = (int) (4 * c->quality + 3 * MIN(c->metric, COHERENT_METRIC_CAP));
    if (own + 2 * 80 < need)
        return 0;

    int best = 0;
    for (unsigned k = 2; k <= RECENT_N && k <= recent_n; k++) {
        const unsigned r = (recent_n - k) % RECENT_N;
        if (c->pos - recent[r].pos >= COHERENT_OVERLAP)
            break;
        best = MAX(best, recent[r].strength);
    }
    return own - 2 * MIN(MAX(best - candidateStrength(c), -80), 40) >= need;
}
#endif


// Demodulate the second 56 bits
static void demodFrame(struct candidate *c, const uint8_t *udata, int nt)
{
    c->quality2 = decodeShortAdbsData(c->pos + 12 * SHORT_FRAME, udata, nt, c->msg + MODES_SHORT_MSG_BYTES);
}


// Signal power over the frame's data bits, as a fraction of full scale
// (same scale as mag->mean_power). *energy gets the total, for the noise estimate.
static double signalPower(const int16_t *iq, int pos, int bits, double *energy)
{
    int start = (pos + UPSAMPLE_DELAY) / 5 + 19;    // skip the 8 us preamble (19.2 samples)
    int len = bits * 12 / 5;                        // 2.4 samples per bit
    uint64_t sum = 0;

    for (int k = start; k < start + len; k++) {
        int32_t I = iq[2 * k], Q = iq[2 * k + 1];
        uint32_t p = (uint32_t) (I * I + Q * Q);
        sum += p < 2048 * 2048 ? p : 2048 * 2048;    // full scale, as the stock magnitude clamps
    }

    *energy = sum / 2048.0 / 2048.0;
    Modes.stats_current.signal_power_sum += *energy;
    Modes.stats_current.signal_power_count += len;

    return *energy / len;
}


// Arrival time: the 12 MHz sample within +-2 of 'pos' where the frame's data chips
// (from the corrected message) correlate best with the upsampled signal, i.e. the
// chip centres. bestPhase() picks 'pos' by bit quality, which is flat across about
// 3 samples on a clean pulse, so 'pos' alone is a poor time estimate for MLAT.
// The correlation is on magnitudes, 2^(L/16), so weak noisy chips don't count as much as
// strong ones (once per accepted frame, so a table is fine)
static int fineTiming(int pos, const uint8_t *msg, int bits, const uint8_t *udata, int nt)
{
    static const int order[5] = { 0, -1, 1, -2, 2 };   // ties go to the nearest to 'pos'
    int stride = NU_STRIDE(nt);
    int best = pos;
    int32_t best_corr = INT32_MIN;

    for (int k = 0; k < 5; k++) {
        int t = pos + order[k];
        if (t < 0 || t + 6 * (16 + 2 * bits) > nt)
            continue;       // outside this piece
        const int32_t corr = starch_timing_corr(&udata[(t % 6) * stride + t / 6 + 16], msg, bits);
        if (corr > best_corr) {
            best_corr = corr;
            best = t;
        }
    }
    return best;
}


#ifdef DEMOD_2400X_COHERENT
// Last resort for a frame whose coherent bits don't decode either: flip one or two of its
// WEAK_BITS least certain bits, if that gives a message from an aircraft already known.
// This also works for the address/parity messages (DF0/4/5/16/20/21), which have no other
// error correction. A bit's cost is the log power ratio of its two chips, or a quarter of it
// if the magnitude and coherent decoders disagree. The cheapest solution wins. Only one flip in
// address/parity messages: with two, about 2% had a wrong altitude or squawk, whatever the
// cost (one: 0.7%). Returns the number of bits flipped in msg, 0 if there's no solution.
#ifndef WEAK_BITS
#define WEAK_BITS 8
#endif

static int repairWeakBits(int pos, uint8_t *msg, const uint8_t *udata, int nt)
{
    const uint32_t parity = (1U << 0) | (1U << 4) | (1U << 5) | (1U << 16) | (1U << 20) | (1U << 21);
    const unsigned df = msg[0] >> 3;
    const int is_parity = (parity >> df) & 1;
    if (!is_parity && df != 11 && df != 17)
        return 0;

    const int bits = df & 16 ? MODES_LONG_MSG_BITS : MODES_SHORT_MSG_BITS;
    const uint8_t *u = &udata[(pos % 6) * NU_STRIDE(nt) + pos / 6 + 16];

    int bit[WEAK_BITS], c[WEAK_BITS];
    starch_weakest_bits(u, msg, bits, WEAK_BITS, bit, c);

    // What has to become 0 (DF11: but for the interrogator ID; DF17), or a known address
    const uint32_t syndrome = modesChecksum(msg, bits);
    const uint32_t mask = df == 11 ? 0xffff80 : 0xffffff;
    const uint32_t aa = ((uint32_t) msg[1] << 16) | ((uint32_t) msg[2] << 8) | msg[3];
    uint32_t syn[WEAK_BITS], addr[WEAK_BITS];
    for (int k = 0; k < WEAK_BITS; k++) {
        syn[k] = modesBitSyndrome(bit[k], bits);
        addr[k] = (bit[k] >= 8 && bit[k] < 32) ? 1U << (31 - bit[k]) : 0;
    }

#define SOLVES(s, a) (is_parity ? icaoFilterTest(s) : (((s) & mask) == 0 && icaoFilterTest(a)))
    int b1 = -1, b2 = -1, best = 256;
    for (int k = 0; k < WEAK_BITS; k++) {
        if (SOLVES(syndrome ^ syn[k], aa ^ addr[k])) {
            b1 = k;
            best = c[k];
            break;                              // in order of cost
        }
    }
    // Two flips have to be at least 8 cheaper than one
    int max2 = is_parity ? 0 : best - 8;
    for (int k = 1; k < WEAK_BITS; k++) {
        for (int l = 0; l < k && c[k] + c[l] < max2; l++) {
            if (SOLVES(syndrome ^ syn[k] ^ syn[l], aa ^ addr[k] ^ addr[l])) {
                b1 = k;
                b2 = l;
                max2 = c[k] + c[l];
            }
        }
    }
#undef SOLVES

    if (b1 < 0)
        return 0;
    msg[bit[b1] >> 3] ^= (uint8_t) (1 << (7 - (bit[b1] & 7)));
    if (b2 >= 0)
        msg[bit[b2] >> 3] ^= (uint8_t) (1 << (7 - (bit[b2] & 7)));
    return b2 >= 0 ? 2 : 1;
}


// Interrogator IDs seen lately in DF11 messages without errors. Few are in use at one place, so
// one that's never seen is a sign of a wrong repair
#ifndef IID_SHARE
#define IID_SHARE 1000          // an interrogator ID is common if at least 1 in this many has it
#endif
static struct { unsigned count[128], total; } iids;

static void iidAdd(unsigned iid)
{
    iids.count[iid & 127]++;
    if (++iids.total >= 20000) {
        iids.total = 0;
        for (int k = 0; k < 128; k++)
            iids.total += (iids.count[k] >>= 1);
    }
}

static inline int iidCommon(unsigned iid)
{
    return iids.total >= 100 && iids.count[iid & 127] * IID_SHARE > iids.total;
}

// The same idea for a receiver with CPU time to spare (Modes.decoder.deep_repair).
//
// DF11 and DF17: up to 4 flips among the DEEP_BITS least certain bits, about 2500 combinations.
// The CRC has 24 bits and the address must be known, so a damaged DF17 has a chance of about
// 1 in 7000 to end up as another message. DF11 has only 17 bits left to check besides the
// interrogator ID, so that has to be one that's in use, and fewer bits are tried.
// Every set of up to 4 flips is two sets of up to 2, whose syndromes add up to the frame's:
// a small hash table finds them without trying all combinations.
//
// Address/parity messages: up to DEEP_PARITY flips, but anything more than the most likely single
// one must agree with the aircraft's altitude or squawk.
#ifndef DEEP_BITS
#define DEEP_BITS 16
#endif
#ifndef DEEP_PARITY
#define DEEP_PARITY 2
#endif
#define DEEP_PARITY_BITS 10
#ifndef DF11_BITS
#define DF11_BITS 10            // DF11: among how many bits
#endif
#ifndef DF11_FLIPS
#define DF11_FLIPS 3            // .. and up to how many flips
#endif
_Static_assert(WEAK_BITS <= 16 && DEEP_BITS <= 16 && DEEP_PARITY_BITS <= DEEP_BITS && DF11_BITS <= DEEP_BITS,
               "starch_weakest_bits() finds up to 16");
#define DEEP_SETS (1 + DEEP_BITS + DEEP_BITS * (DEEP_BITS - 1) / 2)
#define DEEP_HASH 512

// Can flipping some of these n bits (up to 'flips') give an address that is known? This rules out most
// noise before the work that takes time. 1 if there are too many possibilities to try
static int addressPossible(const uint8_t *msg, const int *bit, int n, int flips)
{
    enum { MANY = 6 };
    uint32_t aa[1 << MANY];
    int k = 1;
    aa[0] = ((uint32_t) msg[1] << 16) | ((uint32_t) msg[2] << 8) | msg[3];
    if (icaoFilterTest(aa[0]))
        return 1;
    for (int i = 0; i < n; i++) {
        if (bit[i] < 8 || bit[i] >= 32)
            continue;
        if (k == 1 << MANY)
            return 1;
        for (int j = 0; j < k; j++) {
            aa[k + j] = aa[j] ^ 1U << (31 - bit[i]);
            if (__builtin_popcount((unsigned) (k + j)) <= flips && icaoFilterTest(aa[k + j]))
                return 1;
        }
        k *= 2;
    }
    return 0;
}

static int repairDeep(int pos, uint8_t *msg, const uint8_t *udata, int nt)
{
    const uint32_t parity = (1U << 0) | (1U << 4) | (1U << 5) | (1U << 16) | (1U << 20) | (1U << 21);
    const unsigned df = msg[0] >> 3;
    const int is_parity = (parity >> df) & 1;
    if (!is_parity && df != 11 && df != 17)
        return 0;

    // At most 4 bits are flipped: is there an address that near? Much cheaper than the rest
    if (!is_parity && !icaoFilterNear(((uint32_t) msg[1] << 16) | ((uint32_t) msg[2] << 8) | msg[3]))
        return 0;

    const int bits = df & 16 ? MODES_LONG_MSG_BITS : MODES_SHORT_MSG_BITS;
    const uint8_t *u = &udata[(pos % 6) * NU_STRIDE(nt) + pos / 6 + 16];

    const int n = is_parity ? DEEP_PARITY_BITS : df == 11 ? DF11_BITS : DEEP_BITS;
    int bit[DEEP_BITS], c[DEEP_BITS];
    starch_weakest_bits(u, msg, bits, n, bit, c);
    if (!is_parity && !addressPossible(msg, bit, n, 4))
        return 0;

    const uint32_t syndrome = modesChecksum(msg, bits);
    uint32_t syn[DEEP_BITS];
    for (int k = 0; k < n; k++)
        syn[k] = modesBitSyndrome(bit[k], bits);

    uint32_t best = 0;                          // the bits to flip, as a mask of 'bit'
    int best_cost = 1000;

#define FLIP(m, set) do { \
        for (uint32_t s_ = (set); s_; s_ &= s_ - 1) { \
            const int b_ = bit[__builtin_ctz(s_)]; \
            (m)[b_ >> 3] ^= (uint8_t) (1 << (7 - (b_ & 7))); \
        } \
    } while (0)

    if (is_parity) {
        for (int i = 0; i < n; i++) {
            for (int j = -1; j < i; j++) {
                for (int k = -1; k < (DEEP_PARITY > 2 ? MAX(j, 0) : 0); k++) {
                    const int flips = 1 + (j >= 0) + (k >= 0);
                    const int cost = c[i] + (j >= 0 ? c[j] : 0) + (k >= 0 ? c[k] : 0) + 8 * (flips - 1);
                    if (flips > DEEP_PARITY || cost >= best_cost)
                        continue;
                    const uint32_t a = syndrome ^ syn[i] ^ (j >= 0 ? syn[j] : 0) ^ (k >= 0 ? syn[k] : 0);
                    if (!icaoFilterTest(a))
                        continue;
                    const uint32_t set = (1U << i) | (j >= 0 ? 1U << j : 0) | (k >= 0 ? 1U << k : 0);
                    uint8_t m[MODES_LONG_MSG_BYTES];
                    memcpy(m, msg, sizeof(m));
                    FLIP(m, set);
                    const int ok = Modes.plausible_hook ? Modes.plausible_hook(m, a) : -1;
                    if (ok > 0 || (ok < 0 && flips == 1 && i < WEAK_BITS)) {
                        best = set;
                        best_cost = cost;
                    }
                }
            }
        }
    } else {
        const uint32_t mask = df == 11 ? 0xffff80 : 0xffffff;
        const uint32_t aa = ((uint32_t) msg[1] << 16) | ((uint32_t) msg[2] << 8) | msg[3];
        struct { uint32_t syn, addr, set; int cost; } sets[DEEP_SETS];
        uint8_t table[DEEP_HASH];               // index in 'sets' + 1
        int nsets = 0;
        memset(table, 0, sizeof(table));
#define HASH(s) ((((s) >> 7) * 2654435761U) >> 23)
        for (int i = -1; i < n; i++) {
            for (int j = -1; j < MAX(i, 0); j++) {
                uint32_t s = 0, a = 0, set = 0;
                int cost = 0;
                if (i >= 0) {
                    s ^= syn[i]; set |= 1U << i; cost += c[i];
                    a ^= bit[i] >= 8 && bit[i] < 32 ? 1U << (31 - bit[i]) : 0;
                }
                if (j >= 0) {
                    s ^= syn[j]; set |= 1U << j; cost += c[j];
                    a ^= bit[j] >= 8 && bit[j] < 32 ? 1U << (31 - bit[j]) : 0;
                }
                sets[nsets].syn = s; sets[nsets].addr = a; sets[nsets].set = set; sets[nsets].cost = cost;
                nsets++;
                unsigned h = HASH(s);
                while (table[h])
                    h = (h + 1) % DEEP_HASH;
                table[h] = (uint8_t) nsets;
            }
        }
        for (int e = 1; e < nsets; e++) {
            const uint32_t need = syndrome ^ sets[e].syn;
            for (unsigned h = HASH(need); table[h]; h = (h + 1) % DEEP_HASH) {
                const int f = table[h] - 1;
                if (((sets[f].syn ^ need) & mask) || (sets[f].set & sets[e].set))
                    continue;
                const uint32_t set = sets[e].set | sets[f].set;
                int cost = sets[e].cost + sets[f].cost + 8 * (__builtin_popcount(set) - 1);
                if (df == 11 && !iidCommon((sets[f].syn ^ need) & 127)) {
                    if (__builtin_popcount(set) > 1)
                        continue;
                    cost += 16;
                }
                if (df == 11 && __builtin_popcount(set) > DF11_FLIPS)
                    continue;
                if (cost >= best_cost || !icaoFilterTest(aa ^ sets[e].addr ^ sets[f].addr))
                    continue;
                best = set;
                best_cost = cost;
            }
        }
#undef HASH
    }
    FLIP(msg, best);
#undef FLIP
    return __builtin_popcount(best);
}

// The last undamaged DF17 of each kind from an aircraft, from any radio, to check a filled in one against.
// A known address isn't enough: wrong bits elsewhere would give a real aircraft a wrong position
enum { SENT_EVEN, SENT_ODD, SENT_VELOCITY, SENT_IDENT, SENT_STATUS, SENT_TARGET, SENT_OPERATION, SENT_KINDS };
static struct sent { uint32_t addr; int listed; uint64_t seen, at[SENT_KINDS]; uint8_t ca; uint64_t me[SENT_KINDS]; } sent[4096];

// Bits first..last of the 56 bits of an ADS-B message, counted from 1 as in the standard
#define ME(me, first, last) ((unsigned) ((me) >> (56 - (last))) & ((1U << ((last) - (first) + 1)) - 1))

static uint64_t meOf(const uint8_t *msg)
{
    uint64_t me = 0;
    for (int i = 4; i < 11; i++)
        me = me << 8 | msg[i];
    return me;
}

static int sentKind(uint64_t me)
{
    const unsigned type = ME(me, 1, 5);
    return type >= 9 && type <= 18 ? (ME(me, 22, 22) ? SENT_ODD : SENT_EVEN) :
        type == 19 ? SENT_VELOCITY : type >= 1 && type <= 4 ? SENT_IDENT :
        type == 28 ? SENT_STATUS : type == 29 ? SENT_TARGET : type == 31 ? SENT_OPERATION : -1;
}

static struct sent *sentBy(uint32_t addr, int add)
{
    struct sent *oldest = NULL;
    for (unsigned n = 0, h = (addr * 2654435761U) >> 20; n < 16; n++, h++) {
        struct sent * const e = &sent[h & 4095];
        if (e->addr == addr && e->seen)
            return e;
        if (!oldest || e->seen < oldest->seen)
            oldest = e;
    }
    if (!add)
        return NULL;
    memset(oldest, 0, sizeof(*oldest));
    oldest->addr = addr;
    return oldest;
}

// The addresses that fitsAircraft() can accept: heard in the last minute, and some that are older
static struct { uint32_t addr[4096]; int n; uint64_t made; } heard;

static void heardUpdate(uint64_t now)
{
    if (heard.made && now >= heard.made && now < heard.made + 5000)
        return;
    heard.made = now;
    heard.n = 0;
    for (int i = 0; i < 4096; i++) {
        sent[i].listed = sent[i].seen && sent[i].seen + 70000 > now;
        if (sent[i].listed)
            heard.addr[heard.n++] = sent[i].addr;
    }
}

// Is there an aircraft in the list whose address differs only in these bits? Without branches, for SIMD
static int heardAddress(uint32_t aa, uint32_t unknown)
{
    uint32_t found = 0;
    for (int i = 0; i < heard.n; i++)
        found |= ((heard.addr[i] ^ aa) & ~unknown) == 0;
    return (int) found;
}

static void sentAdd(const uint8_t *msg, uint32_t addr, uint64_t now)
{
    const uint64_t me = meOf(msg);
    const int kind = sentKind(me);
    if (kind < 0)
        return;
    struct sent * const e = sentBy(addr, 1);
    e->ca = msg[0] & 7;
    e->seen = e->at[kind] = now;
    if (!e->listed) {
        if (heard.n < 4096) {
            e->listed = 1;
            heard.addr[heard.n++] = addr;
        } else {
            heard.made = 0;         // full of old ones: make it again
        }
    }
    e->me[kind] = me;
}

static int altitude12(unsigned ac)      // in feet; steps of 25 feet only
{
    return ac & 0x10 ? (int) (((ac & 0xfe0) >> 1) | (ac & 15)) * 25 - 1000 : -100000;
}

static int speedOf(uint64_t me, int sign)       // knots, of the sign bit and the 10 bits after it
{
    const int v = (int) ME(me, sign + 1, sign + 10) - 1;
    return ME(me, sign, sign) ? -v : v;
}

// Does this message fit what the aircraft sent just before? 0 if there is nothing to compare it with
static int fitsAircraft(const uint8_t *msg, uint32_t addr, uint64_t now)
{
    const uint64_t me = meOf(msg);
    const int kind = sentKind(me);
    const struct sent * const e = kind < 0 ? NULL : sentBy(addr, 0);
    if (!e || !e->at[kind] || e->ca != (msg[0] & 7))
        return 0;
    const uint64_t old = e->me[kind];
    const int ms = abs((int) (int64_t) (now - e->at[kind]));

    if (kind == SENT_EVEN || kind == SENT_ODD) {
        const uint64_t v = e->me[SENT_VELOCITY];
        if (ms > 10000 || !e->at[SENT_VELOCITY] || abs((int) (int64_t) (now - e->at[SENT_VELOCITY])) > 10000 ||
            ME(v, 6, 8) != 1 || !ME(v, 15, 24) || !ME(v, 26, 35))
            return 0;
        if (ME(me, 1, 8) != ME(old, 1, 8) || ME(me, 21, 21) != ME(old, 21, 21))
            return 0;           // type (its accuracy), alert, antenna, time
        const int alt = altitude12(ME(me, 9, 20)), old_alt = altitude12(ME(old, 9, 20));
        if (alt == -100000 || old_alt == -100000)
            return 0;
        // The altitude moves on with the vertical rate, the position with the speed. Both position
        // values are in steps of about 5 m (360 degrees / 60 or fewer zones / 2^17)
        const double t = (double) (int64_t) (now - e->at[kind]) / 1000;
        const int rate = ((int) ME(v, 38, 46) - 1) * (ME(v, 37, 37) ? -64 : 64);        // feet per minute
        if (!ME(v, 38, 46) || fabs(alt - old_alt - rate * t / 60) > 50 + 15 * fabs(t))
            return 0;
        const double step = 0.5144 / 5.1, room = 20 + 8 * fabs(t);
        const double lat = (int) ((ME(me, 23, 39) - ME(old, 23, 39) + 65536) & 131071) - 65536 - speedOf(v, 25) * t * step;
        const double lon = (int) ((ME(me, 40, 56) - ME(old, 40, 56) + 65536) & 131071) - 65536 - speedOf(v, 14) * t * step;
        return fabs(lat) <= room && fabs(lon) <= room;
    }
    if (kind == SENT_VELOCITY) {
        if (ms > 10000 || ME(me, 1, 13) != ME(old, 1, 13) || ME(me, 6, 8) != 1 || ME(me, 36, 36) != ME(old, 36, 36) ||
            ME(me, 47, 49) != ME(old, 47, 49))
            return 0;
        if (!ME(me, 15, 24) || !ME(me, 26, 35) || !ME(me, 38, 46) || !ME(me, 50, 56) ||
            !ME(old, 15, 24) || !ME(old, 26, 35) || !ME(old, 38, 46) || !ME(old, 50, 56))
            return 0;           // no information
        const int room = 4 + ms / 250;                                  // knots
        const int up = ME(me, 37, 37) ? -(int) ME(me, 38, 46) : (int) ME(me, 38, 46);
        const int old_up = ME(old, 37, 37) ? -(int) ME(old, 38, 46) : (int) ME(old, 38, 46);
        return abs(speedOf(me, 14) - speedOf(old, 14)) <= room && abs(speedOf(me, 25) - speedOf(old, 25)) <= room &&
            abs(up - old_up) <= 4 + ms / 500 && abs((int) ME(me, 50, 56) - (int) ME(old, 50, 56)) <= 2;
    }
    return ms <= 60000 && me == old;    // callsign, status: the same
}

// The last attempt at a DF17: bits that another signal hit are unknown rather than wrong, and the CRC
// can tell what they were. Each bit gives a linear equation, solved by Gaussian elimination, so all
// 2^FILL_BITS combinations are covered at once. As in GRAND-EDGE: F. Ercan et al., "GRAND-EDGE: A Universal,
// Jamming-resilient Algorithm with Error-and-Erasure Decoding", 2023, https://arxiv.org/abs/2301.09778
//
// Taken as unknown: bits with power in both chips, the most in the emptier one first, then the least
// certain ones. One more bit may be wrong, among the next FILL_FLIPS. Every unknown bit costs one bit
// of error detection, so the address must be known, and the rest has to fit what that aircraft sent
// just before. Returns the number of bits changed, 0 if there's no solution.
#ifndef FILL_BITS
#define FILL_BITS 14
#endif
#ifndef FILL_FLIPS
#define FILL_FLIPS 8
#endif
#define FILL_HIT 24             // hit: the emptier chip is less than 9 dB below the average pulse
#ifndef FILL_CONTROL
#define FILL_CONTROL 0          // to test: another CRC than the right one finds only accidents
#endif
static struct { unsigned long tried, solved, found, kinds[SENT_KINDS]; } fill_stats;

static int fillBits(int pos, uint8_t *msg, const uint8_t *udata, int nt, uint64_t now)
{
    enum { BITS = MODES_LONG_MSG_BITS, WANT = FILL_BITS + FILL_FLIPS };
    if (msg[0] >> 3 != 17)
        return 0;
    ++fill_stats.tried;

    const uint8_t *u = &udata[(pos % 6) * NU_STRIDE(nt) + pos / 6 + 16];
    int hit = -FILL_HIT * BITS;
    for (int b = 0; b < BITS; b++)
        hit += MAX(u[2 * b], u[2 * b + 1]);
    hit /= BITS;

    // The first WANT in order. Not the DF. Sorted as one value of 16 bits: key and bit. These loops have
    // no branches, so that the compiler can use SIMD
    enum { KEY0 = 256 };
    uint8_t costs[BITS];
    uint16_t all[BITS], top[WANT + 1];
    const int hit_level = MAX(hit, 0);
    for (int b = 0; b < BITS; b += 8) {
        const uint8_t m = msg[b >> 3];
        for (int k = 0; k < 8; k++) {
            const uint8_t x = u[2 * (b + k)], y = u[2 * (b + k) + 1];
            const uint8_t low = MIN(x, y), d = (uint8_t) (MAX(x, y) - low);
            const uint8_t c = ((x > y) != ((m & (128 >> k)) != 0)) ? d >> 2 : d;
            costs[b + k] = c;
            all[b + k] = (uint16_t) ((low > hit_level ? KEY0 - low : KEY0 + c) << 7 | (b + k));
        }
    }
    top[0] = 0;                                 // then the sorted list
    for (int k = 1; k <= WANT; k++)
        top[k] = 0xffff;
    for (int b = 5; b < BITS; b++) {
        // Entries below v stay, the others move up by one
        const uint16_t v = all[b];
        if (v >= top[WANT])
            continue;
        uint16_t old[WANT];
        memcpy(old, top, sizeof(old));
        for (int k = 0; k < WANT; k++) {
            const uint16_t m = MAX(old[k], v);
            top[k + 1] = MIN(top[k + 1], m);
        }
    }
    int key[WANT], bit[WANT], cost[WANT];
    for (int i = 0; i < WANT; i++) {
        key[i] = (top[i + 1] >> 7) - KEY0;
        bit[i] = top[i + 1] & 127;
        cost[i] = costs[bit[i]];
    }
    // Without an aircraft that it can be from there is nothing to solve
    uint32_t unknown = 0;
    for (int i = 0; i < WANT; i++)
        unknown |= bit[i] >= 8 && bit[i] < 32 ? 1U << (31 - bit[i]) : 0;
    heardUpdate(now);
    if (!heardAddress(((uint32_t) msg[1] << 16) | ((uint32_t) msg[2] << 8) | msg[3], unknown))
        return 0;

    // Gaussian elimination: row[k] is a sum of syndromes with its highest bit at k, with[k] says of which bits
    uint32_t row[24] = { 0 }, with[24] = { 0 };
    uint32_t pivots = 0;
#define REDUCE(s, w) do { \
        for (uint32_t t_; (t_ = (s) & pivots) != 0; ) { \
            const int k_ = 31 - __builtin_clz(t_); \
            (s) ^= row[k_]; \
            (w) ^= with[k_]; \
        } \
    } while (0)
    for (int i = 0; i < FILL_BITS; i++) {
        uint32_t s = modesBitSyndrome(bit[i], BITS), w = 1U << i;
        REDUCE(s, w);
        if (s) {
            const int k = 31 - __builtin_clz(s);
            row[k] = s;
            with[k] = w;
            pivots |= 1U << k;
        }
    }

    // The solution with the least evidence against it; bits that were hit don't count
    const uint32_t syndrome = modesChecksum(msg, BITS) ^ (FILL_CONTROL ? 0x5a3c96 : 0);
    uint32_t best = 0;                          // the bits to change, as a mask of 'bit'
    int best_cost = 0;
    uint8_t filled[MODES_LONG_MSG_BYTES];
    for (int x = FILL_BITS - 1; x < WANT; x++) {        // the first one: no flip
        uint32_t s = syndrome, set = 0;
        if (x >= FILL_BITS) {
            s ^= modesBitSyndrome(bit[x], BITS);
            set = 1U << x;
        }
        REDUCE(s, set);
        if (s)
            continue;
        int c = x >= FILL_BITS ? 8 : 0;
        uint32_t aa = ((uint32_t) msg[1] << 16) | ((uint32_t) msg[2] << 8) | msg[3];
        for (uint32_t t = set; t; t &= t - 1) {
            const int i = __builtin_ctz(t);
            c += i >= FILL_BITS || key[i] >= 0 ? cost[i] : 0;
            if (bit[i] >= 8 && bit[i] < 32)
                aa ^= 1U << (31 - bit[i]);
        }
        if ((best && c >= best_cost) || !icaoFilterTest(aa))
            continue;
        ++fill_stats.solved;
        uint8_t m[MODES_LONG_MSG_BYTES];
        memcpy(m, msg, sizeof(m));
        for (uint32_t t = set; t; t &= t - 1) {
            const int b = bit[__builtin_ctz(t)];
            m[b >> 3] ^= (uint8_t) (1 << (7 - (b & 7)));
        }
        if (!fitsAircraft(m, aa, now))
            continue;
        best = set;
        best_cost = c;
        memcpy(filled, m, sizeof(m));
    }
#undef REDUCE
    if (!best)
        return 0;
    ++fill_stats.found;
    ++fill_stats.kinds[sentKind(meOf(filled))];
    if (FILL_CONTROL)
        return 0;
    memcpy(msg, filled, sizeof(filled));
    return __builtin_popcount(best);
}
#endif


// Mean power in the empty chips of a frame, in the worst 16 bits of it
static float powerUnder(int pos, const uint8_t *msg, int bits, const uint8_t *udata, int nt)
{
    static float power[256];
    if (!power[255])
        for (int l = 0; l < 256; l++)
            power[l] = (float) exp2(l / 8.0);
    const uint8_t *u = &udata[(pos % 6) * NU_STRIDE(nt) + pos / 6 + 16];
    float worst = 0;
    for (int b = 0; b + 16 <= bits; b += 16, u += 32) {
        const unsigned m = (unsigned) msg[b >> 3] << 8 | msg[(b >> 3) + 1];
        float sum = 0;
        for (int i = 0; i < 16; i++)
            sum += power[u[2 * i + ((m >> (15 - i)) & 1)]];
        worst = MAX(worst, sum);
    }
    return worst / 16;
}

// Score, decode and pass one frame on to the rest of dump1090.
// Returns its length in bits if it was accepted, else 0; *energy gets its signal energy.
static int emitFrame(const struct mag_buf *mag, const struct candidate *c,
                     const int16_t *iq, struct staticdata_t *st, int nt, double *energy)
{
    static const struct modesMessage zeroMessage;
    struct modesMessage mm;

    int score;
    PROF(PF_SCORE, score = scoreFrame(c->msg));

#ifdef DEMOD_2400X_COHERENT
    const struct candidate *mag_c = c;      // the magnitude decoder's candidate
    struct candidate cc;                    // its coherent version, if that decodes
    uint8_t received[MODES_LONG_MSG_BYTES]; // .. before any repair
    int repaired = 0;                       // bits changed by a repair
    uint8_t coherent[MODES_LONG_MSG_BYTES]; // the coherent bits
    // Milliseconds. The radios share the system's clock, but a file is read faster than that
    const uint64_t now = Modes.sdr_type == SDR_IFILE ? (mag->sampleTimestamp + c->pos) / 12000 + 1 :
        mag->sysTimestamp + c->pos / 12000;

    // Coherent second pass for frames the magnitude bits don't decode. Only worth
    // trying for candidates whose bits already look fairly clean (coherentGate());
    // the kernel itself stops early when the carrier isn't coherent (rho2 gate).
    int expensive = Modes.coherent && score < SR_ACCEPT_THRESHOLD && (retry || coherentGate(c));
    if (expensive && Modes.subtract && !second_pass && !retry && later_n < LATER_MAX) {
        later[later_n++] = *c;
        return 0;
    }
    if (expensive) {
        static int registered;
        if (!registered) {
            registered = 1;
            if (COHERENT_STATS)
                atexit(cohReport);
        }
        const double t0 = COHERENT_STATS ? cohNow() : 0;    // two clock reads per attempt add up
        unsigned q1, rho2, rho2b;
        cc = *c;
        const int qb = c->quality / 16 < 16 ? c->quality / 16 : 16;
        Modes.stats_current.demod_coherent_tried++;
        int cr;
        PROF(PF_COHERENT, cr = coherentDecode(iq, mag->validLength, c->pos, long_dfs, cc.msg, &q1, &cc.quality2, &rho2, &rho2b));
        if (cr == 0) {
            coh_stats.attempts++;
            coh_stats.q_attempts[qb]++;
        }
        else
            rho2 = 0;
        if (rho2 >= COHERENT_RHO2) {
            Modes.stats_current.demod_coherent_coherent++;
            coh_stats.coherent++;
            coh_stats.q_coherent[qb]++;
            memcpy(coherent, cc.msg, sizeof(coherent));
            int s2;
            PROF(PF_COHSCORE, s2 = scoreFrame(cc.msg));
            if (COHERENT_MIX && s2 < SR_ACCEPT_THRESHOLD) {
                // Each half from the other decoder in turn: the coherent first half with the
                // magnitude second, then the magnitude first with the coherent second
                for (int h = 0; h < 2 && s2 < SR_ACCEPT_THRESHOLD; h++) {
                    struct candidate mix = cc;
                    const int off = h ? 0 : MODES_SHORT_MSG_BYTES;
                    memcpy(mix.msg + off, c->msg + off, MODES_SHORT_MSG_BYTES);
                    if (!h)
                        mix.quality2 = c->quality2;
                    const int sm = scoreModesMessage(mix.msg);
                    if (sm >= SR_ACCEPT_THRESHOLD) {
                        cc = mix;
                        s2 = sm;
                        coh_stats.mixed[h]++;
                    }
                }
            }
            if (s2 < SR_ACCEPT_THRESHOLD && Modes.weak_bits && Modes.decoder.nfix_crc && !Modes.decoder.deep_repair) {
                memcpy(received, cc.msg, sizeof(received));
                if ((repaired = repairWeakBits(c->pos, cc.msg, st->udata, nt)) != 0) {
                    s2 = scoreFrame(cc.msg);
                    if (s2 >= SR_ACCEPT_THRESHOLD)
                        Modes.stats_current.demod_weak_bits++;
                }
            }
            if (s2 >= SR_ACCEPT_THRESHOLD) {
                Modes.stats_current.demod_coherent_rescued++;
                coh_stats.rescued++;
                if (cc.msg[0] & 0x80)
                    coh_stats.rescued_long++;
                coh_stats.q_rescued[qb]++;
                if (scoreIsKnown(s2))
                    coh_stats.rescued_known++;
                else
                    coh_stats.rescued_unknown++;
                c = &cc;
                score = s2;
            }
        }
        // Trying the same bits again gives the same result
#define SAME_BITS (rho2 >= COHERENT_RHO2 && !memcmp(coherent, mag_c->msg, dfIn(1U << 11, coherent) ? MODES_SHORT_MSG_BYTES : MODES_LONG_MSG_BYTES))
        // The coherent bits first, then the magnitude ones, which are all there is if the
        // carrier wasn't coherent
        for (int k = rho2 >= COHERENT_RHO2 ? 0 : 1; Modes.decoder.deep_repair && score < SR_ACCEPT_THRESHOLD && k < 2; k++) {
            if (k && SAME_BITS)
                break;
            if (k)
                cc = *c;
            memcpy(received, cc.msg, sizeof(received));
            if ((repaired = repairDeep(c->pos, cc.msg, st->udata, nt)) != 0 && (score = scoreFrame(cc.msg)) >= SR_ACCEPT_THRESHOLD) {
                Modes.stats_current.demod_weak_bits++;
                c = &cc;
            }
        }
        // Then fill in what something else hit, in the same order
        for (int k = rho2 >= COHERENT_RHO2 ? 0 : 1; Modes.subtract && Modes.decoder.nfix_crc && score < SR_ACCEPT_THRESHOLD && k < 2; k++) {
            if (k && SAME_BITS)
                break;
            memcpy(received, k ? c->msg : coherent, sizeof(received));
            if (k)
                cc = *c;
            else
                memcpy(cc.msg, coherent, sizeof(coherent));
            if ((repaired = fillBits(c->pos, cc.msg, st->udata, nt, now)) != 0 && (score = scoreFrame(cc.msg)) >= SR_ACCEPT_THRESHOLD) {
                Modes.stats_current.demod_weak_bits++;
                c = &cc;
            }
        }
        if (COHERENT_STATS)
            coh_stats.seconds += cohNow() - t0;
    }
#endif /* DEMOD_2400X_COHERENT */

    if (score < SR_ACCEPT_THRESHOLD) {
#ifdef DEMOD_2400X_COHERENT
        if (COHERENT_SAMPLES)
            dumpFrame(iq, mag->validLength, c, 0, score, 0, NULL, st->udata, nt);
#endif
        if (score >= SR_UNKNOWN_THRESHOLD)
            Modes.stats_current.demod_rejected_unknown_icao++;
        else
            Modes.stats_current.demod_rejected_bad++;
        return 0;
    }

    mm = zeroMessage;
    mm.score = score;
#ifdef DEMOD_2400X_COHERENT
    mm.repairedbits = repaired;
#endif

    int dr;
    PROF(PF_ACCEPT, dr = decodeModesMessage(&mm, c->msg));
#ifdef DEMOD_2400X_COHERENT
    if (repaired)
        memcpy(mm.verbatim, received, sizeof(received));    // verbatim: as received
#endif
    if (dr < 0) {
        Modes.stats_current.demod_rejected_bad++;
        return 0;
    }

    // A long frame without a CRC to check (DF16/20/21/24: address/parity only)
    // also needs a clean second half
    if (mm.msgbits == MODES_LONG_MSG_BITS && mm.msgtype != 17 && mm.msgtype != 18 &&
        c->quality2 < DATA2_THRES) {
        Modes.stats_current.demod_rejected_bad++;
        return 0;
    }
    Modes.stats_current.demod_accepted[MIN(mm.correctedbits, MODES_MAX_BITERRORS)]++;

#ifdef DEMOD_2400X_COHERENT
    if (Modes.subtract && mm.msgtype == 17 && !mm.correctedbits)
        sentAdd(mm.msg, mm.addr, now);
    // Outputs only forward a message with 2 or more corrected bits if this confirms it
    if (Modes.subtract && mm.msgtype == 17 && mm.correctedbits >= 2)
        mm.verified = fitsAircraft(mm.msg, mm.addr, now);
    if (Modes.decoder.deep_repair && mm.msgtype == 11 && !mm.correctedbits)
        iidAdd(mm.IID);

    if (COHERENT_SAMPLES && c == mag_c)
        dumpFrame(iq, mag->validLength, c, 1, score, mm.addr, mm.msg, st->udata, nt);

    // Diagnostic: bit errors of the magnitude and coherent decoders on frames whose
    // correct bits are known (accepted by the magnitude bits alone)
    if (COHERENT_DIAG && c == mag_c) {
        static int registered;
        if (!registered) {
            registered = 1;
            atexit(cohReport);
        }
        uint8_t cmsg[MODES_LONG_MSG_BYTES];
        unsigned q1, q2, rho2, rho2b;
        if (coherentDecode(iq, mag->validLength, c->pos, 0xffffffffU, cmsg, &q1, &q2, &rho2, &rho2b) == 0 && rho2 >= COHERENT_RHO2) {
            const unsigned em = bitErrors(c->msg, mm.msg, mm.msgbits), ec = bitErrors(cmsg, mm.msg, mm.msgbits);
            coh_stats.diag_frames++;
            coh_stats.diag_mag_err[em < 3 ? em : 3]++;
            coh_stats.diag_coh_err[ec < 3 ? ec : 3]++;
            if (COHERENT_DUMP) {
                extern float coh_last_freq_hz, coh_last_amp;
                fprintf(stderr, "D %.0f %.0f %u %u %u %d %06x\n", coh_last_freq_hz, coh_last_amp, em, ec,
                        c->quality, mm.msgtype, mm.addr);
            }
            if (ec < em) coh_stats.diag_coh_better++;
            if (ec > em) coh_stats.diag_coh_worse++;
        }
    }
#endif /* DEMOD_2400X_COHERENT */

    // Timestamp at the end of bit 56, even for 112-bit frames (Beast / Radarcape convention)
    int tpos = fineTiming(c->pos, mm.msg, mm.msgbits, st->udata, nt);
    if (Modes.subtract && removed_n < REMOVE_MAX) {
        struct removed * const r = &removed[removed_n++];
        r->pos = c->pos;
        r->start = tpos + SUBTRACT_OFFSET;
        r->bits = mm.msgbits;
        r->cut = 0;
        memcpy(r->msg, mm.msg, sizeof(r->msg));
        r->under = powerUnder(tpos, mm.msg, mm.msgbits, st->udata, nt);
    }
    mm.timestampMsg = mag->sampleTimestamp + tpos + UPSAMPLE_DELAY + (8 + 56) * 12;
    mm.sysTimestampMsg = mag->sysTimestamp + receiveclock_ms_elapsed(mag->sampleTimestamp, mm.timestampMsg);

    mm.signalLevel = signalPower(iq, c->pos, mm.msgbits, energy);
    if (mm.signalLevel > Modes.stats_current.peak_signal_power)
        Modes.stats_current.peak_signal_power = mm.signalLevel;
    if (mm.signalLevel > 0.50119)
        Modes.stats_current.strong_signal_count++;      // above -3 dBFS

    // Adaptive gain: the samples since the last frame, then this frame's (preamble included)
    if (st->amag) {
        unsigned j = (unsigned) (c->pos + UPSAMPLE_DELAY) / 5;
        if (j > st->adaptive_end)
            adaptive_update(&st->amag[st->adaptive_end], j - st->adaptive_end, NULL);
        st->adaptive_end = j + (mm.msgbits + 8) * 12 / 5;
        adaptive_update(&st->amag[j], st->adaptive_end - j, &mm);
    }

    PROF(PF_USE, useModesMessage(&mm));
    return mm.msgbits;
}


// Average level (log power) of the pulses in the first half of a frame
static int frameLevel(int pos, const uint8_t *msg, const uint8_t *udata, int nt)
{
    const uint8_t *u = &udata[(pos % 6) * NU_STRIDE(nt) + pos / 6 + 16];
    int sum = 0;
    for (int i = 0; i < SHORT_FRAME; i++)
        sum += u[2 * i + (((msg[i >> 3] >> (7 - (i & 7))) & 1) ^ 1)];
    return sum / SHORT_FRAME;
}

// Lowest level of the preamble's four pulses
static int preambleLevel(int pos, const uint8_t *udata, int nt)
{
    const uint8_t *u = &udata[(pos % 6) * NU_STRIDE(nt) + pos / 6];
    return MIN(MIN(u[0], u[2]), MIN(u[7], u[9]));
}

#ifndef INSIDE_LEVEL
#define INSIDE_LEVEL 8          // 3 dB
#endif

// Search the metric for preambles and decode them. Only peaks at positions
// 1..limit belong to this buffer; later ones are in the next buffer's overlap
// and are searched there, so nothing is decoded twice.
// Returns the total signal energy of the accepted frames.
static double searchFrames(const struct mag_buf *mag, struct staticdata_t *st, int mlen, int nt)
{
    int limit = 5 * (int) (mag->validLength - mag->overlap);
    int last = MIN(limit, mlen - 2);
    double energy_sum = 0;
    int p;
    if (second_pass)
        last = MIN(last, search_to);

    for (p = MAX(1, st->next_start); p <= last; p++) {

        p = nextPeak(st->metric, p, last);
        if (p > last)
            break;
        if (second_pass) {
            int k = 0;
            while (k < removed_n && abs(removed[k].pos - p) > 30)
                ++k;
            if (k < removed_n)
                continue;               // what is left of a frame that was subtracted
        }
        if (p <= st->inside_end && preambleLevel(p, st->udata, nt) < st->inside_level + INSIDE_LEVEL)
            continue;
        Modes.stats_current.demod_preambles++;

        struct candidate c;
        PROF(PF_PHASE, bestPhase(p, st->udata, nt, &c));
        if (c.quality < data_thres)
            continue;
        c.metric = st->metric[p];
#ifdef DEMOD_2400X_COHERENT
        recentAdd(&c);
#endif

        if (second_pass) {
            // Does any change reach it?
            const int to = c.pos + 12 * (8 + (dfIn(long_dfs, c.msg) ? MODES_LONG_MSG_BITS : MODES_SHORT_MSG_BITS));
            while (span_at < spans_n && 5 * spans[span_at].to <= p)
                ++span_at;
            if (span_at == spans_n)
                break;
            if (5 * spans[span_at].from >= to)
                continue;
        }
        if (dfIn(long_dfs, c.msg)) {
            PROF(PF_SECOND, demodFrame(&c, st->udata, nt));
        } else {
            c.quality2 = 0;
            memset(c.msg + MODES_SHORT_MSG_BYTES, 0, MODES_LONG_MSG_BYTES - MODES_SHORT_MSG_BYTES);
        }

        double energy;
        int bits = emitFrame(mag, &c, (const int16_t *) mag->data, st, nt, &energy);
        if (bits) {
            energy_sum += energy;
            // Skip to 8 bits before the end of the frame, as demod_2400.c does
            const int end = c.pos + bits * 12 - 1;
            if (Modes.decoder.search_inside) {
                st->inside_end = end;
                st->inside_level = frameLevel(c.pos, c.msg, st->udata, nt);
                p = c.pos + 11;
            } else {
                p = end;
            }
        }
    }
    st->inside_end -= limit;

    // A skip that runs past 'limit' carries on into the next buffer,
    // whose position 0 is this buffer's 'limit'
    st->next_start = MAX(1, p - limit);
#ifdef DEMOD_2400X_COHERENT
    for (unsigned k = 0; k < RECENT_N; k++)
        recent[k].pos -= limit;
#endif
    return energy_sum;
}


// Subtract the frames decoded in this piece from a copy of it, and search again where that
// changed something. The upsampled data and the metric are updated in place: the first search is done
static int strongerFirst(const void *a, const void *b)
{
    const float x = ((const struct removed *) a)->level, y = ((const struct removed *) b)->level;
    return x < y ? 1 : x > y ? -1 : 0;
}

static int spanOrder(const void *a, const void *b)
{
    return ((const struct span *) a)->from - ((const struct span *) b)->from;
}

// Sort and join spans that overlap; returns how many are left
static int joinSpans(struct span *s, int n)
{
    int k = 0;
    qsort(s, n, sizeof(*s), spanOrder);
    for (int i = 1; i < n; ++i) {
        if (s[i].from <= s[k].to)
            s[k].to = MAX(s[k].to, s[i].to);
        else
            s[++k] = s[i];
    }
    return n ? k + 1 : 0;
}

#define METRIC_COLS 15                  // a metric needs this many more values of its phase

// The samples changed: update the upsampled data and the metric that depend on them
static void refresh(const int16_t *iq, int len, struct staticdata_t *st, int mlen, int nt, struct span s)
{
    static uint8_t up[6 * NU_STRIDE(NU_SAMP(DEMOD_BLOCK + 4096)) + 64], rows[6 * NU_STRIDE(6 * (NU_SAMP(DEMOD_BLOCK + 4096) / 6 + 300)) + 64],
        metric[NU_SAMP(DEMOD_BLOCK + 4096) + 64];
    // Whole groups of 6 samples, which are 30 values, 5 of each phase
    const int from = MAX(0, s.from - 7) / 6 * 6;
    // .. and the size for which upsample12 has the least left over after its blocks of 48
    int count = s.to + 14 - from;
    count = MIN(len - from, (count - 8 + 47) / 48 * 48 + 8);
    if (count < 14)
        return;
    const int stride = NU_STRIDE(nt), n = starch_upsample12(iq + 2 * from, count, up), cols = n / 6, at = from * 5 / 6;
    for (int j = 0; j < 6; ++j)
        memcpy(st->udata + j * stride + at, up + j * NU_STRIDE(n), cols);

    const int first = MAX(0, at - METRIC_COLS), want = MIN(at + cols, mlen / 6) - first;
    if (want <= 0)
        return;
    const int mt = 6 * (want + METRIC_COLS + 2 * LONG_FRAME), mstride = NU_STRIDE(mt);
    for (int j = 0; j < 6; ++j)
        memcpy(rows + j * mstride, st->udata + j * stride + first, want + METRIC_COLS);
    starch_locate_preamble(rows, mt, preamble_thres, metric);
    memcpy(st->metric + 6 * first, metric, 6 * want);
}

static void subtractAndSearch(struct mag_buf *mag, struct staticdata_t *st, int mlen, int nt)
{
    static int16_t iq[2 * (DEMOD_BLOCK + 4096)];
    const int len = (int) mag->validLength, limit = 5 * (int) (mag->validLength - mag->overlap);
    int n = removed_n;
    struct span changed[REMOVE_MAX], search[REMOVE_MAX];
    int changes = 0, searches = 0;

    sub_stats.total += limit;
    struct staticdata_t st2 = *st;
    st2.amag = NULL;
    if (later_n) {
        // First the postponed candidates that no frame overlaps
        const int m = removed_n;
        int kept = 0;
        retry = 1;
        for (int k = 0; k < later_n; ++k) {
            const int from = later[k].pos, to = from + 12 * (8 + (dfIn(long_dfs, later[k].msg) ? 112 : 56));
            int i = 0;
            while (i < m && !(removed[i].under > floors[sdrCurrentIndex()] * SUBTRACT_UNDER && removed[i].pos < to && removed[i].pos + 12 * (8 + removed[i].bits) > from))
                ++i;
            double energy;
            if (i < m)
                later[kept++] = later[k];
            else
                emitFrame(mag, &later[k], (const int16_t *) mag->data, &st2, nt, &energy);
        }
        retry = 0;
        later_n = 0;
        n = removed_n;
    }
    // Quiet level: tracks the 10% point
    float * const floor = &floors[sdrCurrentIndex()];
    for (int k = 0; k < n; ++k)
        *floor = *floor ? *floor * (removed[k].under < *floor ? 0.982f : 1.002f) : removed[k].under;
    if (n) {
        struct removed list[REMOVE_MAX];
        int m = 0;
        // Copy what is changed and what frames that overlap it need
        enum { PART = 256 };
        uint8_t copied[(DEMOD_BLOCK + 4096) / PART + 1] = { 0 };
        for (int k = 0; k < n; ++k) {
            if (removed[k].under <= *floor * SUBTRACT_UNDER)
                continue;
            list[m++] = removed[k];
            const int reach = 12 * (8 + MODES_LONG_MSG_BITS) / 5 + 48;
            const int to = MIN(len - 1, removed[k].start / 5 + removed[k].bits * 12 / 5 + reach);
            for (int i = MAX(0, removed[k].start / 5 - 24 - reach) / PART; i <= to / PART; ++i) {
                if (!copied[i])
                    memcpy(iq + 2 * PART * i, (const int16_t *) mag->data + 2 * PART * i, 4 * MIN(PART, len - PART * i));
                copied[i] = 1;
            }
        }
        for (int k = 0; k < m; ++k) {
            // The start of one from the previous piece is before this one
            struct removed * const r = &list[k];
            while (r->start < 5 * 14 && r->bits > 8) {
                memmove(r->msg, r->msg + 1, sizeof(r->msg) - 1);
                r->bits -= 8;
                r->start += 8 * 12;
                r->cut = 1;
            }
            float p = 0;
            const int from = MAX(0, r->start / 5), to = MIN(len, r->start / 5 + r->bits * 12 / 5);
            for (int i = from; i < to; i += 4)
                p += (float) (iq[2 * i] * iq[2 * i] + iq[2 * i + 1] * iq[2 * i + 1]);
            r->level = p / r->bits;
        }
        qsort(list, m, sizeof(list[0]), strongerFirst);
        for (int k = 0; k < m; ++k) {
            const struct removed * const r = &list[k];
            float left;
            int ok;
            PROF(PF_REMOVE, ok = starch_subtract_frame(iq, iq, len, r->start, r->msg, r->bits, !r->cut, &left));
            if (!ok) {
                ++sub_stats.failed;
                continue;
            }
            ++sub_stats.removed;
            changed[changes].from = r->start / 5 - 24;
            changed[changes++].to = r->start / 5 + r->bits * 12 / 5 + 6;
        }
        changes = joinSpans(changed, changes);
        for (int k = 0; k < changes; ++k) {
            PROF(PF_REFRESH, refresh(iq, len, st, mlen, nt, changed[k]));
            sub_stats.samples += changed[k].to - changed[k].from;
            // Every frame that has a part in it
            search[searches].from = MAX(1, 5 * changed[k].from - 12 * (8 + MODES_LONG_MSG_BITS));
            search[searches++].to = MIN(limit, 5 * changed[k].to);
        }
        sub_stats.spans += changes;
        searches = joinSpans(search, searches);

        struct mag_buf piece = *mag;
        piece.data = (void *) iq;
        struct recent saved[RECENT_N];
        const unsigned saved_n = recent_n;
        memcpy(saved, recent, sizeof(saved));
        second_pass = 1;
        spans = changed;
        spans_n = changes;
        span_at = 0;
        const unsigned dat = data_thres;
        const int gc = gate_crc, gp = gate_parity;
        data_thres += SUBTRACT_DATA_THRES;
        gate_crc += SUBTRACT_GATE;
        gate_parity += SUBTRACT_GATE;
        for (int k = 0; k < searches; ++k) {
            sub_stats.searched += search[k].to - search[k].from;
            recent_n = 0;
            st2.next_start = search[k].from;
            st2.inside_end = 0;
            search_to = search[k].to;
            PROF(PF_AGAIN, searchFrames(&piece, &st2, mlen, nt));
        }
        second_pass = 0;
        data_thres = dat;
        gate_crc = gc;
        gate_parity = gp;
        memcpy(recent, saved, sizeof(saved));
        recent_n = saved_n;
        sub_stats.found += removed_n - n;
    }

    // Keep those that run into the next piece
    int keep = 0;
    for (int k = 0; k < removed_n; ++k) {
        if (removed[k].pos + (removed[k].bits + 8) * 12 > limit) {
            removed[keep] = removed[k];
            removed[keep].pos -= limit;
            removed[keep++].start -= limit;
        }
    }
    removed_n = keep;
}

static void subtractReport(void)
{
    if (sub_stats.total)
        fprintf(stderr, "subtract: %lu removed, %lu failed, %lu found, %.1f%% of the samples changed, %.1f%% searched\n", sub_stats.removed,
                sub_stats.failed, sub_stats.found, 500.0 * sub_stats.samples / sub_stats.total, 100.0 * sub_stats.searched / sub_stats.total);
    fprintf(stderr, "fill: %lu tried, %lu solved, %lu found:", fill_stats.tried, fill_stats.solved, fill_stats.found);
    for (int k = 0; k < SENT_KINDS; k++)
        fprintf(stderr, " %lu", fill_stats.kinds[k]);
    fprintf(stderr, "\n");
}

// Demodulate 2400
//#define CHECK_USAMP
//#define CHECK_POW
// mag->data contains DC-removed signed 12-bit I/Q sample pairs (-2048..2047): [overlap | new samples]
static void demodulateBlock(struct mag_buf *mag, struct staticdata_t *st, uint16_t *amag)
{
   unsigned overlap = mag->overlap;
   unsigned dlen = mag->validLength;            // whole buffer, overlap included
   unsigned newlen = dlen - overlap;            // new samples in this buffer

   assert(overlap >= OVERLAP_WINDOW);

   // No usable skip from the previous buffer
   if (!st->prev_mlen || (mag->flags & MAGBUF_DISCONTINUOUS))
       st->next_start = st->inside_end = 0;
#ifdef DEMOD_2400X_COHERENT
   if (mag->flags & MAGBUF_DISCONTINUOUS)
       recent_n = 0;
#endif

   st->prev_mlen = newlen;

   // Upsample the whole buffer
   int ulen;
   PROF(PF_UPSAMPLE, ulen = starch_upsample12((const int16_t *) mag->data, (int) dlen, st->udata));

#ifdef CHECK_POW
   int max = 0;
   for (int i = 0; i < 6 * NU_STRIDE(ulen); i++) {
       int mm = st->udata[i];
       if (mm > max) max = mm;
   }
   fprintf(stderr, "Max log power = %d\n", max);
#endif
#ifdef CHECK_USAMP
   int stride = NU_STRIDE(ulen);
   for (int i = 0; i < ulen; i++) {
        int phase = i % 6;
        int pos   = i / 6;
        fprintf(stderr, "%4d %u\n", i, st->udata[phase * stride + pos]);
   }
#endif

   // Locate possible preambles
   int mlen;
   PROF(PF_LOCATE, mlen = starch_locate_preamble(st->udata, ulen, preamble_thres, st->metric));   // metric < preamble_thres is 0
#ifdef CHECK_METRIC
   checkMetric(st->metric, mlen);
#endif

   // Magnitudes for adaptive gain, on the stock scale
   st->amag = amag;
   if (amag) {
       if (st->adaptive_end > newlen || (mag->flags & MAGBUF_DISCONTINUOUS))
           st->adaptive_end = 0;
   }

   // Decode the frames this buffer owns
   double signal_energy;
   PROF(PF_SEARCH, signal_energy = searchFrames(mag, st, mlen, ulen));

   if (Modes.subtract)
       PROF(PF_SUBTRACT, subtractAndSearch(mag, st, mlen, ulen));

   // Adaptive gain: the rest of the new samples; a frame running into the overlap
   // carries on into the next buffer, as demod_2400.c
   if (st->amag) {
       if (st->adaptive_end < newlen) {
           adaptive_update(&st->amag[st->adaptive_end], newlen - st->adaptive_end, NULL);
           st->adaptive_end = 0;
       } else {
           st->adaptive_end -= newlen;
       }
   }

   // Noise power = everything in the new samples that wasn't a decoded frame
   Modes.stats_current.noise_power_sum += mag->mean_power * newlen - signal_energy;
   Modes.stats_current.noise_power_count += newlen;
}

void demodulate2400x(struct mag_buf *mag)
{
   // Each radio's signal carries on from its own previous buffer
   static struct staticdata_t radio_data[SDR_MAX_RADIOS];
   struct staticdata_t *const stdata = &radio_data[sdrCurrentIndex()];
#ifdef DEMOD_PROFILE
   static int registered;
   if (!registered++)
       atexit(profReport);
#endif

   const unsigned overlap = mag->overlap;
   const unsigned newlen = mag->validLength - overlap;
   if (allocateBuffers(stdata, MIN(mag->totalLength, overlap + DEMOD_BLOCK)) < 0)
       return;

   usable_dfs = modesUsableDFs(&long_dfs);
   preamble_thres = Modes.decoder.preamble_threshold ? Modes.decoder.preamble_threshold : PEAMBLE_THRES;
   data_thres = Modes.decoder.data_threshold ? Modes.decoder.data_threshold : DATA_THRES;
#ifdef DEMOD_2400X_COHERENT
   static unsigned recent_counts[SDR_MAX_RADIOS];
   recent = recent_all[sdrCurrentIndex()];
   removed = removed_all[sdrCurrentIndex()];
   removed_n = mag->flags & MAGBUF_DISCONTINUOUS ? 0 : removed_counts[sdrCurrentIndex()];
   static int report;
   if (Modes.subtract && !report++)
       atexit(subtractReport);
   recent_n = recent_counts[sdrCurrentIndex()];
   gate_crc = Modes.decoder.gate_crc ? Modes.decoder.gate_crc : COHERENT_GATE_SCORE;
   gate_parity = Modes.decoder.gate_parity ? Modes.decoder.gate_parity : COHERENT_GATE_SCORE;
   // These experiments use both halves of every candidate
   if (COHERENT_MIX || COHERENT_SAMPLES)
       long_dfs = 0xffffffffU;
#endif

   // Magnitudes of the whole buffer for adaptive gain (made once, see getMagnitude())
   uint16_t *amag = NULL;
   if (adaptive_enabled() && (amag = getMagnitude(mag)) == NULL)
       return;

   // Each piece: the previous piece's last 'overlap' samples, then up to
   // DEMOD_BLOCK new ones, just as if the FIFO buffers were that size
   for (unsigned start = 0; start < newlen; start += DEMOD_BLOCK) {
       struct mag_buf piece = *mag;
       piece.data = magbuf_sample(mag, start);
       piece.validLength = overlap + MIN(DEMOD_BLOCK, newlen - start);
       piece.totalLength = MIN(mag->totalLength - start, overlap + DEMOD_BLOCK);
       piece.sampleTimestamp = mag->sampleTimestamp + start * 12e6 / Modes.sample_rate;
       piece.sysTimestamp = mag->sysTimestamp + receiveclock_ms_elapsed(mag->sampleTimestamp, piece.sampleTimestamp);
       if (start)
           piece.flags &= ~MAGBUF_DISCONTINUOUS;
       demodulateBlock(&piece, stdata, amag ? amag + start : NULL);
   }
#ifdef DEMOD_2400X_COHERENT
   recent_counts[sdrCurrentIndex()] = recent_n;
   removed_counts[sdrCurrentIndex()] = removed_n;
#endif
}

#endif /* DEMOD_2400X */
