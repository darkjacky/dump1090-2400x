// Offline experiment: remove decoded Mode S messages from a recording, so that a second decoding
// pass can find messages that were under them.
//
//   subtract convert IN.airspy OUT.iq SKIP_SECONDS SECONDS      12 MS/s raw -> 2.4 MS/s SC16Q11
//   subtract remove IN.iq MESSAGES OUT.iq OFFSET SHIFT TRACK    MESSAGES: dump1090 --raw --mlat
//
// OFFSET: timestamp minus the start of the data bits, in 1/12 us. "find" searches for it.
// SHIFT: removes at the wrong time, by this many us (control: must not uncover anything).
// TRACK: 0: one amplitude and frequency per message; 1: also follow slow changes
#include "../../airspy.h"
#include "remove.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int byPower(const void *a, const void *b)
{
    const float x = ((const struct msg *) a)->power, y = ((const struct msg *) b)->power;
    return x < y ? 1 : x > y ? -1 : 0;
}
static int byValue(const void *a, const void *b) { const float x = *(const float *) a, y = *(const float *) b; return (x > y) - (x < y); }

int main(int argc, char **argv)
{
    if (argc == 6 && !strcmp(argv[1], "convert")) {
        FILE *in = fopen(argv[2], "rb"), *out = fopen(argv[3], "wb"); struct airspy_state *s = airspyInit(12);
        if (!in || !out || !s) return perror("open"), 1;
        fseeko(in, (off_t) (atof(argv[4]) * 24e6) & ~7LL, SEEK_SET);
        static uint16_t a[60000]; static int16_t b[30000];
        for (long left = atof(argv[5]) * 12e6; left > 0; left -= 60000) {
            const size_t n = fread(a, 2, 60000, in); if (!n) break;
            fwrite(b, 4, airspyConvert(s, a, n, b), out);
        }
        return fclose(out) != 0;
    }
    if (argc != 8 || strcmp(argv[1], "remove")) return fprintf(stderr, "see the top of subtract.c\n"), 2;
    makePulse();
    FILE *in = fopen(argv[2], "rb"), *ml = fopen(argv[3], "r"); if (!in || !ml) return perror("open"), 1;
    fseeko(in, 0, SEEK_END); const long total = ftello(in) / 4; rewind(in);
    int16_t *raw = malloc(total * 4); cf *x = malloc(total * sizeof(cf)); if (fread(raw, 4, total, in) != (size_t) total) return 1;
    for (long i = 0; i < total; ++i) x[i] = raw[2 * i] + _Complex_I * raw[2 * i + 1];
    struct msg *m = malloc(4000000 * sizeof(*m)); long count = 0; char line[256];
    const int find = !strcmp(argv[5], "find"); const long offset = find ? 0 : atol(argv[5]), shift = atof(argv[6]) * 12;
    while (fgets(line, sizeof(line), ml)) {
        unsigned long long ts; char hex[64];
        if (sscanf(line, "@%12llx%63[0-9a-fA-F]", &ts, hex) != 2) continue;
        const int len = strlen(hex) / 2; if (len != 7 && len != 14) continue;
        struct msg *q = &m[count++]; q->start = (long) ts - offset + shift; q->bits = len * 8; q->cut = 0;
        for (int i = 0; i < len; ++i) { unsigned v; sscanf(hex + 2 * i, "%2x", &v); q->b[i] = v; }
    }
    if (find) {
        double bv = 1e99; long bo = 0; cf *copy = malloc(total * sizeof(cf)); memcpy(copy, x, total * sizeof(cf));
        for (long o = 0; o < 3600; ++o) {
            double r = 0; int c = 0;
            for (long i = 1000; i < 1060 && i < count; ++i) {
                struct msg q = m[i]; q.start -= o;
                if (!removeMsg(&q, x, total, 0)) continue;
                r += after / before; ++c;
                memcpy(x + q.start / 5 - 40, copy + q.start / 5 - 40, 400 * sizeof(cf));
            }
            if (c && r / c < bv) bv = r / c, bo = o;
        }
        return printf("offset %ld, left %.3f\n", bo, bv), 0;
    }
    for (long i = 0; i < count; ++i) {
        const long f = m[i].start / 5; const int n = m[i].bits * 12 / 5; double p = 0;
        if (f > 0 && f + n < total) for (int k = 0; k < n; ++k) p += crealf(x[f + k] * conjf(x[f + k]));
        m[i].power = p / n;
    }
    qsort(m, count, sizeof(*m), byPower);
    long done = 0; static float left[12][400000]; long nl[12] = { 0 };
    for (long i = 0; i < count; ++i) {
        if (!removeMsg(&m[i], x, total, atoi(argv[7]))) continue;
        ++done; int bin = (int) (10 * log10(before + 1e-9) / 5) - 4; bin = bin < 0 ? 0 : bin > 11 ? 11 : bin;
        if (nl[bin] < 400000) left[bin][nl[bin]++] = after;
    }
    fprintf(stderr, "%ld of %ld messages removed\n", done, count);
    for (int k = 0; k < 12; ++k) if (nl[k] > 20) {
        qsort(left[k], nl[k], sizeof(float), byValue);
        fprintf(stderr, "  power %2d-%2d dB: %6ld messages, left: median %.1f dB, best quarter %.1f dB\n", k * 5 + 20, k * 5 + 25, nl[k], 10 * log10(left[k][nl[k] / 2]), 10 * log10(left[k][nl[k] / 4]));
    }
    for (long i = 0; i < total; ++i) {
        const float a = crealf(x[i]), b = cimagf(x[i]);
        raw[2 * i] = lrintf(a > 32767 ? 32767 : a < -32768 ? -32768 : a); raw[2 * i + 1] = lrintf(b > 32767 ? 32767 : b < -32768 ? -32768 : b);
    }
    FILE *out = fopen(argv[4], "wb"); if (!out || fwrite(raw, 4, total, out) != (size_t) total || fclose(out)) return perror("write"), 1;
    return 0;
}
