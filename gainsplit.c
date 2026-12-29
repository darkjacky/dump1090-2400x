// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// gainsplit.c: adaptive gain for the VGA of an RTL-SDR's tuner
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
#include "gainsplit.h"

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif

// The tuner has an LNA, a mixer and a VGA, in that order. The usual gain is that of the LNA and mixer together.
// Two splits are compared in the order A B B A, a few seconds each, many times. The number of messages changes too much
// with the traffic for this, so what counts is how far the same aircraft are above the noise in both. A steady change,
// such as an aircraft that comes closer, is cancelled by that order.

#define SKIP_BLOCKS 2           // after a change: samples from before it are still in buffers
#define COUNT_BLOCKS 3
#define MIN_CYCLES 6
#define MAX_CYCLES 15           // 5 minutes
#define SURE 3.0                // standard errors
#define WORTH 0.05              // dB, to change for
#define REST 3600               // blocks between two searches

static const double vga_db[] = { -4.7, 0.5, 7.7, 13.6, 16.3, 23.1 };   // VGA gains to choose from
#define VGA_N ((int) (sizeof(vga_db) / sizeof(vga_db[0])))

struct split { int step, vga; };                        // gain step of LNA and mixer, index of the VGA's

// Signal of each aircraft in the 4 slots of a cycle
#define AIRCRAFT 2048
static struct { uint32_t addr; unsigned n[4]; float sum[4]; } aircraft[AIRCRAFT];

// Power of windows of 40 us in steps of 0.05 dB. Their 25% point is the noise: about 30% of the time has a signal
#define WINDOW 96
#define LEVELS 2000
static unsigned levels[LEVELS], levels_n;
static float window_sum;
static unsigned window_n;

static enum { WAITING, COMPARING } state;
static struct split now, other;
static int vga = -1;                                    // VGA index that's in use, -1 if not known yet
static int direction, tried;                            // which way 'other' is, how many ways didn't help
static unsigned rest = 60, slot, blocks, cycles;
static bool counting;
static double noise[4], sum, squares;

static bool isB(unsigned s) { return s == 1 || s == 2; }

void gainsplitMessage(const struct modesMessage *mm)
{
    if (!counting || mm->correctedbits || !mm->addr || mm->signalLevel <= 0)
        return;
    for (unsigned k = 0, h = (mm->addr * 2654435761U) >> 21; k < 8; k++, h = (h + 1) % AIRCRAFT) {
        if (aircraft[h].addr && aircraft[h].addr != mm->addr)
            continue;
        aircraft[h].addr = mm->addr;
        aircraft[h].n[slot]++;
        aircraft[h].sum[slot] += (float) (10 * log10(mm->signalLevel));
        return;
    }
}

void gainsplitSamples(const uint16_t *buf, unsigned length)
{
    if (!counting)
        return;
    for (unsigned i = 0; i < length; ) {
        const unsigned n = MIN(length - i, WINDOW - window_n);
        float s = 0;
        for (unsigned k = 0; k < n; k++)
            s += (float) buf[i + k] * (float) buf[i + k];
        window_sum += s;
        window_n += n;
        i += n;
        if (window_n == WINDOW) {
            const float db = 10 * log10f(window_sum / WINDOW / 4294836225.0f + 1e-10f);
            const int l = (int) ((db + 100) * 20);
            levels[l < 0 ? 0 : l >= LEVELS ? LEVELS - 1 : l]++;
            levels_n++;
            window_sum = 0;
            window_n = 0;
        }
    }
}

static double noiseLevel(void)
{
    double below = 0, want = levels_n * 0.25;
    for (int l = 0; l < LEVELS; l++) {
        if (below + levels[l] >= want && levels[l])
            return (l + (want - below) / levels[l]) / 20 - 100;
        below += levels[l];
    }
    return 0;
}

static void startSlot(unsigned s)
{
    const struct split *x = isB(s) ? &other : &now;
    sdrSetSplit(x->step, vga_db[x->vga]);
    slot = s;
    blocks = 0;
    counting = false;
}

static void startCycle(void)
{
    memset(aircraft, 0, sizeof(aircraft));
    startSlot(0);
}

// How much further aircraft are above the noise with 'other', in dB. False if there were too few
static bool cycleResult(double *result)
{
    double total = 0, weights = 0;
    int count = 0;
    for (int i = 0; i < AIRCRAFT; i++) {
        // Both halves on their own: A B and B A
        for (int half = 0; half < 2; half++) {
            const int a = half ? 3 : 0, b = half ? 2 : 1;
            const unsigned na = aircraft[i].n[a], nb = aircraft[i].n[b];
            if (!na || !nb)
                continue;
            const double sa = aircraft[i].sum[a] / na, sb = aircraft[i].sum[b] / nb;
            // Not the weakest ones, of which only the best messages are seen, nor those that are nearly too strong
            const double middle = (sa - noise[a] + sb - noise[b]) / 2;
            if (middle < 8 || MAX(sa, sb) > -7)
                continue;
            const double d = (sb - noise[b]) - (sa - noise[a]);
            if (fabs(d) > 6)
                continue;
            const double w = 1 / (1.0 / na + 1.0 / nb + 0.2);
            total += w * d;
            weights += w;
            count++;
        }
    }
    if (count < 10)
        return false;
    *result = total / weights;
    return true;
}

// The split next to the one in use, with about the same total. False if there's none
static bool findOther(int min_step, int max_step)
{
    other.vga = now.vga + direction;
    if (other.vga < 0 || other.vga >= VGA_N)
        return false;
    const double want = sdrGetGainDb(now.step) + vga_db[now.vga] - vga_db[other.vga];
    int best = -1;
    for (int s = min_step; s <= max_step; s++)
        if (best < 0 || fabs(sdrGetGainDb(s) - want) < fabs(sdrGetGainDb(best) - want))
            best = s;
    if (best < 0 || best == now.step || fabs(sdrGetGainDb(best) - want) > 1.6)
        return false;
    other.step = best;
    return true;
}

static bool startComparing(int min_step, int max_step)
{
    while (!findOther(min_step, max_step)) {
        if (++tried == 2)
            return false;
        direction = -direction;
    }
    cycles = 0;
    sum = squares = 0;
    state = COMPARING;
    fprintf(stderr, "adaptive: trying LNA+mixer %.1f dB, VGA %.1f dB against LNA+mixer %.1f dB, VGA %.1f dB (2 to 5 minutes)\n",
            sdrGetGainDb(other.step), vga_db[other.vga], sdrGetGainDb(now.step), vga_db[now.vga]);
    startCycle();
    return true;
}

static void stop(const struct split *x)
{
    sdrSetSplit(x->step, vga_db[x->vga]);
    counting = false;
    state = WAITING;
    rest = REST;
}

bool gainsplitBlock(bool idle, int min_step, int max_step, bool *moved)
{
    *moved = false;
    if (!sdrCanSplit())
        return false;
    max_step = MIN(max_step, sdrGetMaxGain() - 1);              // the highest one is the tuner's own automatic gain

    if (state == WAITING) {
        if (rest) {
            rest--;
            return false;
        }
        now.step = sdrGetGain();
        if (!idle || now.step < 0 || now.step > max_step)
            return false;
        if (vga < 0) {
            vga = 0;
            for (int i = 1; i < VGA_N; i++)
                if (fabs(vga_db[i] - sdrGetVgaGainDb()) < fabs(vga_db[vga] - sdrGetVgaGainDb()))
                    vga = i;
        }
        now.vga = vga;
        direction = -1;
        tried = 0;
        if (!startComparing(min_step, max_step)) {
            rest = REST;
            return false;
        }
        return true;
    }

    // Something else changed the gain, or the radio was away
    const struct split *x = isB(slot) ? &other : &now;
    if (sdrGetGain() != x->step) {
        stop(&now);
        rest = 60;
        return false;
    }

    blocks++;
    if (blocks == SKIP_BLOCKS) {
        memset(levels, 0, sizeof(levels));
        levels_n = window_n = 0;
        window_sum = 0;
        counting = true;
    }
    if (blocks < SKIP_BLOCKS + COUNT_BLOCKS)
        return true;
    noise[slot] = noiseLevel();
    if (slot < 3) {
        startSlot(slot + 1);
        return true;
    }

    double r;
    cycles++;
    static unsigned used;
    if (cycles == 1)
        used = 0;
    if (cycleResult(&r)) {
        used++;
        sum += r;
        squares += r * r;
    }
    const double mean = used ? sum / used : 0;
    const double error = used > 1 ? sqrt(MAX(squares / used - mean * mean, 0) / (used - 1)) : 99;
    const bool sure = used >= MIN_CYCLES && fabs(mean) > SURE * error;
    if (!sure && cycles < MAX_CYCLES) {
        startCycle();
        return true;
    }

    const bool better = sure && mean > WORTH;
    const struct split *use = better ? &other : &now;
    fprintf(stderr, "adaptive: that changes signal to noise by %+.2f dB (+-%.2f), %s LNA+mixer %.1f dB, VGA %.1f dB\n",
            mean, 2 * error, better ? "switching to" : "staying at", sdrGetGainDb(use->step), vga_db[use->vga]);
    if (better) {
        now = other;
        vga = now.vga;
        *moved = true;
        tried = 1;              // back is worse, so only further on
    } else {
        tried++;
        direction = -direction;
    }
    if (tried < 2 || better) {
        if (startComparing(min_step, max_step))
            return true;
    }
    stop(&now);
    return false;
}
