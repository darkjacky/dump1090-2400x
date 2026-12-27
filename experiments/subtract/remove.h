// Experiment: remove a decoded Mode S message from 2.4 MS/s I/Q. Used by subtract.c and demod_2400x.c
#ifndef EXPERIMENT_REMOVE_H
#define EXPERIMENT_REMOVE_H

#include "../../airspy_coeffs.h"
#include <complex.h>
#include <math.h>
#include <string.h>
#undef I

typedef float complex cf;
#define LAGS 5
#define MAXN 320
struct msg { long start; int bits; int cut; unsigned char b[14]; float power; };     // start: data bits, in 1/12 us
static float pulse[128];        // a 0.5 us pulse after the receive filter, 12 per us


static int pulse_first;         // index of pulse[0] relative to the start of the chip

static void makePulse(void)
{
    static const int sign[4] = { 1, -1, -1, 1 };
    float h[48], sum = 0;
    for (int k = 0; k < 48; ++k) sum += h[k] = airspy_taps_12[0][k] * sign[k & 3];
    for (int n = 0; n < 48 + 5; ++n)
        for (int k = 0; k < 6; ++k)
            if (n - k >= 0 && n - k < 48) pulse[n] += h[n - k] / sum;
    pulse_first = -24;          // the filter is symmetric: its delay is 23.5 samples
}

// The message as it would look at each of the 2.4 MS/s samples from first on, delayed by 'lag'
static void templ(const struct msg *m, int preamble, long first, int n, int lag, float *out)
{
    memset(out, 0, n * sizeof(*out));
    static const int pre[4] = { 0, 2, 7, 9 };
    const int count = preamble ? 4 : m->bits;
    for (int i = 0; i < count; ++i) {
        const int chip = preamble ? pre[i] - 16 : 2 * i + !((m->b[i >> 3] >> (7 - (i & 7))) & 1);
        const long p0 = m->start + chip * 6 + pulse_first + lag;            // position of pulse[0]
        long s = (p0 + 4) / 5;
        if (s < first) s = first;
        for (; s * 5 - p0 < 53 && s < first + n; ++s) out[s - first] += pulse[s * 5 - p0];
    }
}

// Least squares with LAGS (or fewer) complex unknowns
static void solve(int k, double a[LAGS][LAGS], double complex *r, double complex *x)
{
    for (int i = 0; i < k; ++i) {
        for (int j = i + 1; j < k; ++j) {
            const double f = a[j][i] / a[i][i];
            for (int l = i; l < k; ++l) a[j][l] -= f * a[i][l];
            r[j] -= f * r[i];
        }
    }
    for (int i = k - 1; i >= 0; --i) {
        x[i] = r[i];
        for (int l = i + 1; l < k; ++l) x[i] -= a[i][l] * x[l];
        x[i] /= a[i][i];
    }
}

// Fits sum(x[l] * templ(lag l)) to y; the fit is written to out. Returns its power
static double fit(const struct msg *m, int preamble, long first, int n, int lags, const cf *y, cf *out)
{
    static __thread float t[LAGS][MAXN];
    double a[LAGS][LAGS]; double complex r[LAGS], x[LAGS];
    for (int l = 0; l < lags; ++l) templ(m, preamble, first, n, (l - lags / 2) * 3, t[l]);
    for (int i = 0; i < lags; ++i) {
        for (int j = 0; j < lags; ++j) {
            a[i][j] = 0;
            for (int s = 0; s < n; ++s) a[i][j] += t[i][s] * t[j][s];
        }
        r[i] = 0;
        for (int s = 0; s < n; ++s) r[i] += t[i][s] * y[s];
    }
    for (int i = 0; i < lags; ++i) a[i][i] *= 1.001;
    solve(lags, a, r, x);
    double p = 0;
    for (int s = 0; s < n; ++s) {
        out[s] = 0;
        for (int i = 0; i < lags; ++i) out[s] += (cf) x[i] * t[i][s];
        p += crealf(out[s] * conjf(out[s]));
    }
    return p;
}

static double carrier(const cf *z, int n, double f)         // f: cycles per sample
{
    cf s = 0, w = 1, d = cexpf(-2 * (float) M_PI * _Complex_I * (float) f);
    for (int i = 0; i < n; ++i) { s += z[i] * w; w *= d; }
    return crealf(s * conjf(s));
}

static double before, after;            // power of the last message, per sample

// Removes m from x (n_total samples). Returns 0 if it isn't completely in x
static int removeMsg(const struct msg *m, cf *x, long total, int track)
{
    const long first = m->start / 5 - 4;
    const int n = m->bits * 12 / 5 + 10, np = 24;
    if (first - np < 0 || first + n > total) return 0;
    float t0[MAXN]; cf z[MAXN], y[MAXN], out[MAXN];
    templ(m, 0, first, n, 0, t0);
    for (int i = 0; i < n; ++i) z[i] = x[first + i] * t0[i];
    // frequency: +-300 kHz, in sums of 4 samples, first in steps of a third of its resolution
    const int nb = n / 4;
    for (int i = 0; i < nb; ++i) z[i] = z[4 * i] + z[4 * i + 1] + z[4 * i + 2] + z[4 * i + 3];
    double best = -1, bf = 0; const double step = 1.0 / nb / 3;
    for (double f = -0.5; f <= 0.5; f += step) { const double p = carrier(z, nb, f); if (p > best) best = p, bf = f; }
    for (double d = step / 2; d > step / 64; d /= 2) {
        const double u = carrier(z, nb, bf + d), v = carrier(z, nb, bf - d);
        if (u > best && u >= v) best = u, bf += d; else if (v > best) best = v, bf -= d;
    }
    bf /= 4;
    const cf d = cexpf(-2 * (float) M_PI * _Complex_I * (float) bf);
    cf w = 1; for (int i = 0; i < n; ++i) { y[i] = x[first + i] * w; w *= d; }
    fit(m, 0, first, n, LAGS, y, out);
    if (track) {
        // Amplitude and phase relative to the fit, in pieces of about 14 us, joined by straight lines
        const int k = m->bits / 14, len = n / k; cf g[9];
        for (int i = 0; i < k; ++i) {
            cf c = 0; float e = 1e-9f;
            for (int s = i * len; s < (i + 1) * len; ++s) { c += y[s] * conjf(out[s]); e += crealf(out[s] * conjf(out[s])); }
            g[i] = c / e;
        }
        for (int s = 0; s < n; ++s) {
            float p = (s + 0.5f) / len - 0.5f; p = p < 0 ? 0 : p > k - 1 ? k - 1 : p;
            const int i = p >= k - 1 ? k - 2 : (int) p;
            out[s] *= g[i] + (p - i) * (g[i + 1] - g[i]);
        }
    }
    before = after = 0;
    const cf e = conjf(d); w = 1;
    for (int i = 0; i < n; ++i) {
        before += crealf(x[first + i] * conjf(x[first + i]));
        x[first + i] -= out[i] * w; w *= e;
        after += crealf(x[first + i] * conjf(x[first + i]));
    }
    before /= n; after /= n;
    if (m->cut) return 1;
    // The preamble can have another phase, so on its own
    cf yp[32], op[32]; const long fp = first - np + 4; const cf w0 = cexpf(-2 * (float) M_PI * _Complex_I * (float) bf * (float) (fp - first));
    w = w0; for (int i = 0; i < np; ++i) { yp[i] = x[fp + i] * w; w *= d; }
    fit(m, 1, fp, np, 1, yp, op);
    w = conjf(w0); for (int i = 0; i < np; ++i) { x[fp + i] -= op[i] * w; w *= e; }
    return 1;
}

#endif
