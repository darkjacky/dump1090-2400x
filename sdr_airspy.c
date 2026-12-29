// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// sdr_airspy.c: Airspy support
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
#include "airspy.h"
#include "sdr_airspy.h"

#ifdef __ARM_NEON
#include <arm_neon.h>
#endif
#include <dlfcn.h>

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif

// The Airspy sends real samples at 12 MS/s or more, which airspy.c turns into the I/Q at
// 2.4 MS/s of the DEMOD_2400X demodulator. libairspy's thread does that, in onTransfer().
// The main thread demodulates, and adjusts the gain.

//
// libairspy, loaded at run time so that building needs no headers and
// it needs to be installed only where an Airspy is used. Declarations as in airspy.h of libairspy 1.0.9 and later
//

struct airspy_device;
typedef struct {
    struct airspy_device *device;
    void *ctx;
    void *samples;
    int sample_count;
    uint64_t dropped_samples;           // lost before this transfer
    int sample_type;
} airspy_transfer;
#define AIRSPY_SAMPLE_RAW 5             // 12-bit ADC samples, still packed if packing is on

static struct {
    int (*list_devices)(uint64_t *, int);       // not in old versions
    int (*open)(struct airspy_device **);
    int (*open_sn)(struct airspy_device **, uint64_t);
    int (*close)(struct airspy_device *);
    int (*get_samplerates)(struct airspy_device *, uint32_t *, uint32_t);
    int (*set_samplerate)(struct airspy_device *, uint32_t);
    int (*set_sample_type)(struct airspy_device *, int);
    int (*set_packing)(struct airspy_device *, uint8_t);
    int (*set_linearity_gain)(struct airspy_device *, uint8_t);
    int (*set_rf_bias)(struct airspy_device *, uint8_t);
    int (*set_freq)(struct airspy_device *, uint32_t);
    int (*start_rx)(struct airspy_device *, int (*)(airspy_transfer *), void *);
    int (*stop_rx)(struct airspy_device *);
    int (*is_streaming)(struct airspy_device *);
    int (*board_partid_serialno_read)(struct airspy_device *, uint32_t[6]);
    const char *(*error_name)(int);
} lib;
static struct airspy_device *device;

#define MAX_GAIN 21
#define DEFAULT_GAIN 13
#define DEFAULT_RANGE 28                // dB

static struct {
    uint64_t serial;
    int gain;                           // fixed, or the first one if it's automatic
    bool adaptive_range;                // automatic gain: look at the noise ..
    bool adaptive_burst;                // .. and at loud messages. Neither: fixed gain
    int range;                          // the wanted dynamic range (noise below full scale), dB
    int gain_min, gain_max;             // for automatic gain
    int fix;
    int effort;
    int rate;
    bool bias, packing;
} opt;

static _Atomic int gain;
static _Atomic bool stop_requested;
static uint64_t last_transfer;          // monotonic ms (atomic)
static bool reopened;

static uint64_t monotonicMs(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t) t.tv_sec * 1000 + (uint64_t) t.tv_nsec / 1000000;
}

void airspyInitConfig()
{
    opt.gain = DEFAULT_GAIN;
    opt.adaptive_range = opt.adaptive_burst = true;
    opt.range = DEFAULT_RANGE;
    opt.gain_min = 0;
    opt.gain_max = MAX_GAIN;
    opt.fix = 2;
    opt.effort = 60;
    opt.rate = 12;
    gain = DEFAULT_GAIN;
}

void airspyShowHelp()
{
    printf("      airspy-specific options (use with --device-type airspy or, for example, rtlsdr,airspy)\n");
    printf("\n");
    printf("--airspy-serial <hex>    select device by serial number\n");
    printf("--airspy-gain <0..21>    set gain, or auto (default: auto); --gain and --adaptive-... are for other SDRs\n");
    printf("--airspy-adaptive <mode> automatic gain that starts at a preceding --airspy-gain: range (keep the noise low\n");
    printf("                         enough), burst (reduce it for loud messages), both, or none\n");
    printf("--airspy-range-target <dB>  how far the noise has to be below full scale (default: %d)\n", DEFAULT_RANGE);
    printf("--airspy-gain-range <min>:<max>  limits for automatic gain (default: 0:21)\n");
    printf("--airspy-fix <0|1|2>     correct no errors, single bits, or as many as is safe (default: 2)\n");
    printf("--airspy-effort <1..60>  how weak messages it tries to decode; lower uses less CPU (default: 60)\n");
    printf("--airspy-rate <12|20|24> ADC sample rate in MS/s; an Airspy Mini has only 12 officially (default: 12)\n");
    printf("--airspy-packing         use less USB bandwidth, for a little CPU time\n");
    printf("--airspy-bias-tee        supply power to an amplifier through the antenna cable\n");
    printf("\n");
}

static bool parseNumber(const char *name, const char *arg, int low, int high, int *value)
{
    char *end;
    const long v = strtol(arg, &end, 10);
    if (end == arg || *end || v < low || v > high) {
        fprintf(stderr, "%s takes a number from %d to %d, not '%s'. ", name, low, high, arg);
        return false;
    }
    *value = (int) v;
    return true;
}

bool airspyHandleOption(int argc, char **argv, int *jptr)
{
    const char *name = argv[*jptr];
    const char *arg = (*jptr + 1 < argc ? argv[*jptr + 1] : NULL);

    if (!strcmp(name, "--airspy-packing")) {
        opt.packing = true;
        return true;
    } else if (!strcmp(name, "--airspy-bias-tee")) {
        opt.bias = true;
        return true;
    } else if (!arg) {
        return false;
    } else if (!strcmp(name, "--airspy-serial")) {
        char *end;
        opt.serial = strtoull(arg, &end, 16);
        if (end == arg || *end || !opt.serial) {
            fprintf(stderr, "'%s' is not an Airspy serial number. ", arg);
            return false;
        }
    } else if (!strcmp(name, "--airspy-gain")) {
        const bool automatic = !strcasecmp(arg, "auto");
        if (automatic)
            opt.gain = DEFAULT_GAIN;
        else if (!parseNumber(name, arg, 0, MAX_GAIN, &opt.gain))
            return false;
        opt.adaptive_range = opt.adaptive_burst = automatic;
    } else if (!strcmp(name, "--airspy-adaptive")) {
        const bool both = !strcasecmp(arg, "both");
        opt.adaptive_range = both || !strcasecmp(arg, "range");
        opt.adaptive_burst = both || !strcasecmp(arg, "burst");
        if (!opt.adaptive_range && !opt.adaptive_burst && strcasecmp(arg, "none")) {
            fprintf(stderr, "%s takes range, burst, both or none, not '%s'. ", name, arg);
            return false;
        }
    } else if (!strcmp(name, "--airspy-range-target")) {
        if (!parseNumber(name, arg, 10, 80, &opt.range))
            return false;
    } else if (!strcmp(name, "--airspy-gain-range")) {
        if (sscanf(arg, "%d:%d", &opt.gain_min, &opt.gain_max) != 2 || opt.gain_min < 0 ||
            opt.gain_min > opt.gain_max || opt.gain_max > MAX_GAIN) {
            fprintf(stderr, "%s takes two gains from 0 to %d, such as 5:18. ", name, MAX_GAIN);
            return false;
        }
    } else if (!strcmp(name, "--airspy-fix")) {
        if (!parseNumber(name, arg, 0, 2, &opt.fix))
            return false;
    } else if (!strcmp(name, "--airspy-effort")) {
        if (!parseNumber(name, arg, 1, 60, &opt.effort))
            return false;
    } else if (!strcmp(name, "--airspy-rate")) {
        if (!parseNumber(name, arg, 12, 24, &opt.rate) || (opt.rate != 12 && opt.rate != 20 && opt.rate != 24)) {
            fprintf(stderr, "%s takes 12, 20 or 24. ", name);
            return false;
        }
    } else {
        return false;
    }

    ++*jptr;
    return true;
}

//
// Decoder settings
//

static int plausible(const uint8_t *msg, uint32_t addr);

// 'effort' sets how promising a frame has to look, first to be decoded at all and then for the
// coherent second pass and repairs
void airspyDecoder(struct decoder_settings *d)
{
    d->nfix_crc = MIN(opt.fix, MODES_MAX_BITERRORS);
    d->deep_repair = opt.fix == 2;
    d->search_inside = 1;
    d->preamble_threshold = (unsigned) (86 - 18 * opt.effort / 60);     // of the preamble search
    d->data_threshold = (unsigned) (65 - 15 * opt.effort / 60);         // and the first 56 bits
    d->gate_crc = d->gate_parity = 860 - 4 * opt.effort;
    Modes.plausible_hook = plausible;
}

//
// Whitelist: aircraft that sent enough messages with a good CRC lately, to any radio. As the
// Airspy decodes weaker messages and repairs more, it needs a stricter check than usual
//

#define WHITELIST_SIZE 8192             // power of 2
#define WHITELIST_TTL 60000             // ms
#define WHITELIST_POINTS 5              // that an aircraft needs before its messages are used
static struct { uint32_t addr; unsigned points; uint64_t seen; } whitelist[WHITELIST_SIZE];

// Add points for an address and return its total
static unsigned whitelistPoints(uint32_t addr, unsigned points, uint64_t now)
{
    int free_slot = -1;
    for (unsigned n = 0, h = (addr * 2654435761U) >> 19; n < 32; n++, h++) {
        const unsigned k = h & (WHITELIST_SIZE - 1);
        const bool expired = !whitelist[k].points || now - whitelist[k].seen > WHITELIST_TTL;
        if (whitelist[k].addr == addr && !expired) {
            if (points) {
                whitelist[k].points = MIN(whitelist[k].points + points, 1000000U);
                whitelist[k].seen = now;
            }
            return whitelist[k].points;
        }
        if (expired && free_slot < 0)
            free_slot = (int) k;
    }
    if (points && free_slot >= 0) {
        whitelist[free_slot].addr = addr;
        whitelist[free_slot].points = points;
        whitelist[free_slot].seen = now;
    }
    return points;
}

//
// What aircraft sent before, to check repaired address/parity messages
//

static struct track { uint32_t addr; int alt; unsigned squawk; uint64_t alt_seen, squawk_seen; } tracks[4096];

static struct track *trackFor(uint32_t addr, bool add)
{
    struct track *t = NULL;
    for (unsigned n = 0, h = (addr * 2654435761U) >> 20; n < 16; n++, h++) {
        struct track *s = &tracks[h & 4095];
        if (s->addr == addr)
            return s;
        if (!t || MAX(s->alt_seen, s->squawk_seen) < MAX(t->alt_seen, t->squawk_seen))
            t = s;
    }
    if (!add)
        return NULL;
    memset(t, 0, sizeof(*t));           // the one not heard for longest
    t->addr = addr;
    return t;
}

#define NO_ALTITUDE (-100000)
static int altitude13(const uint8_t *msg)       // DF0, 4, 16, 20, in steps of 25 feet only
{
    const unsigned ac = ((unsigned) (msg[2] & 31) << 8) | msg[3];
    if ((ac & 0x50) != 0x10)
        return NO_ALTITUDE;
    return (int) (((ac & 0x1f80) >> 2) | ((ac & 0x20) >> 1) | (ac & 15)) * 25 - 1000;
}

static void trackAdd(const struct modesMessage *mm, uint64_t now)
{
    const uint8_t *m = mm->msg;
    const int df = mm->msgtype;
    int alt = NO_ALTITUDE;
    if (df == 0 || df == 4 || df == 16 || df == 20) {
        alt = altitude13(m);
    } else if (df == 17 && m[4] >> 3 >= 9 && m[4] >> 3 <= 18) {
        const unsigned ac = ((unsigned) m[5] << 4) | (m[6] >> 4);
        if (ac & 0x10)
            alt = (int) (((ac & 0xfe0) >> 1) | (ac & 15)) * 25 - 1000;
    }
    if (alt != NO_ALTITUDE) {
        struct track *t = trackFor(mm->addr, true);
        t->alt = alt;
        t->alt_seen = now + 1;
    } else if (df == 5 || df == 21) {
        struct track *t = trackFor(mm->addr, true);
        t->squawk = ((unsigned) (m[2] & 31) << 8) | m[3];
        t->squawk_seen = now + 1;
    }
}

static int plausible(const uint8_t *msg, uint32_t addr)
{
    const uint64_t now = monotonicMs();
    const struct track *t = trackFor(addr, false);
    const int df = msg[0] >> 3;
    if (!t)
        return -1;
    if (df == 5 || df == 21) {
        if (!t->squawk_seen)
            return -1;
        return t->squawk == (((unsigned) (msg[2] & 31) << 8) | msg[3]);
    }
    const int alt = altitude13(msg);
    if (alt == NO_ALTITUDE || !t->alt_seen || now + 1 - t->alt_seen > 30000)
        return -1;
    // At most 9000 feet per minute
    return abs(alt - t->alt) <= 200 + (int) (now + 1 - t->alt_seen) * 150 / 1000;
}

//
// Messages
//

static double buffer_noise = 1e-6;      // noise power of the current buffer, 1 = full scale
static struct { unsigned messages, loud, near_loud; } agc;

bool airspyCheckMessage(const struct modesMessage *mm, bool own)
{
    const int df = mm->msgtype;
    if (!Modes.plausible_hook || df < 0 || df > 31)
        return true;            // no Airspy in use, or Mode A/C

    // Only clean messages with a CRC of their own make an aircraft known
    const bool good_crc = (df == 11 || df == 17 || df == 18) && mm->correctedbits == 0;
    const uint64_t now = monotonicMs();
    if (mm->correctedbits == 0)
        trackAdd(mm, now);
    if (!good_crc && !own)
        return true;
    const unsigned points = whitelistPoints(mm->addr, good_crc ? (df == 11 ? 2 : 4) : 0, now);
    if (!own)
        return true;

    // Peak level: pulses are on half of the time
    agc.messages++;
    agc.loud += mm->signalLevel > 0.25;         // -3 dBFS
    agc.near_loud += mm->signalLevel > 0.08;    // -8 dBFS

    return points >= WHITELIST_POINTS;
}

// Noise power: the 30th percentile of short blocks, so messages don't count
static double noisePower(const int16_t *iq, unsigned n)
{
    enum { BLOCK = 32, EVERY = 256 };
    static double p[AIRSPY_BUF_SAMPLES / EVERY + 1];
    unsigned count = 0;
    for (unsigned k = 0; k + BLOCK <= n && count < sizeof(p) / sizeof(p[0]); k += EVERY) {
        int64_t sum = 0;
        for (unsigned i = 2 * k; i < 2 * (k + BLOCK); i++)
            sum += iq[i] * iq[i];
        double v = (double) sum;
        unsigned j = count++;
        for (; j > 0 && p[j - 1] > v; j--)
            p[j] = p[j - 1];
        p[j] = v;
    }
    return count ? MAX(p[count * 3 / 10] / BLOCK / 2048 / 2048, 1e-8) : 1e-6;
}

// The highest gain at which few messages come near full scale (adaptive_burst), and where noise
// alone doesn't use up the range (adaptive_range). Without the latter nothing says what is too
// high if there are no loud messages, so then the gain doesn't go above the one it started with
static void autoGain(void)
{
    static uint64_t next, no_increase_until;
    static uint64_t hold = 5 * 60000;
    const uint64_t now = monotonicMs();
    if (!next)
        next = now + 10000;
    if (now < next)
        return;
    next = now + 10000;

    const double noise_db = 10 * log10(buffer_noise);
    const unsigned n = agc.messages;
    const bool loud = opt.adaptive_burst && n >= 50 && agc.loud * 50 > n;
    const bool noisy = opt.adaptive_range && noise_db > -opt.range;
    // With few messages, a low noise level has to show that there is room
    const bool not_loud = !opt.adaptive_burst || (n >= 50 ? agc.near_loud * 100 < n : !opt.adaptive_range || noise_db < -opt.range - 17);
    const bool not_noisy = !opt.adaptive_range || noise_db < -opt.range - 5;
    const int max = opt.adaptive_range ? opt.gain_max : MIN(opt.gain, opt.gain_max);
    int change = 0;
    if (loud || noisy)
        change = -1;
    else if (not_loud && not_noisy && now >= no_increase_until)
        change = 1;
    if ((change < 0 && gain > opt.gain_min) || (change > 0 && gain < max)) {
        if (change < 0) {
            // Too high: don't come back soon, and wait longer each time
            no_increase_until = now + hold;
            hold = MIN(2 * hold, 60 * 60000);
        }
        sdrSetGain(gain + change);      // checks that the device is open
        log_with_timestamp("airspy: gain %d (noise %.1f dBFS, %.1f%% of %u messages above -3 dBFS)", gain, noise_db,
                           n ? 100.0 * agc.loud / n : 0.0, n);
    }
    memset(&agc, 0, sizeof(agc));
}

// Level and power as other radios' converters provide them
static void measureLevels(struct mag_buf *buf)
{
    const uint16_t *m = getMagnitude(buf);
    if (!m || buf->validLength <= buf->overlap)
        return;
    uint64_t level = 0, power = 0;
    unsigned k = buf->overlap;
#ifdef __ARM_NEON
    uint64x2_t levels = vdupq_n_u64(0), powers = vdupq_n_u64(0);
    for (; k + 8 <= buf->validLength; k += 8) {
        const uint16x8_t v = vld1q_u16(m + k);
        levels = vpadalq_u32(levels, vpaddlq_u16(v));
        powers = vpadalq_u32(powers, vmull_u16(vget_low_u16(v), vget_low_u16(v)));
        powers = vpadalq_u32(powers, vmull_u16(vget_high_u16(v), vget_high_u16(v)));
    }
    level = vgetq_lane_u64(levels, 0) + vgetq_lane_u64(levels, 1);
    power = vgetq_lane_u64(powers, 0) + vgetq_lane_u64(powers, 1);
#endif
    for (; k < buf->validLength; k++) {
        level += m[k];
        power += (uint32_t) m[k] * m[k];
    }
    const double n = buf->validLength - buf->overlap;
    buf->mean_level = (double) level / 65535.0 / n;
    buf->mean_power = (double) power / 65535.0 / 65535.0 / n;
}

void airspyBeginBuffer(struct mag_buf *buf)
{
    buffer_noise = noisePower((const int16_t *) magbuf_sample(buf, 0), buf->validLength);
    if (sdrCurrentIndex() == 0 || Modes.mode_ac)
        measureLevels(buf);     // for Mode A/C, and the main radio's noise statistics
    if (opt.adaptive_range || opt.adaptive_burst)
        autoGain();
}

double airspyNoise()
{
    return 10 * log10(buffer_noise);
}

//
// Samples
//

static struct airspy_state *converter;
static struct mag_buf *filling;         // FIFO buffer being filled
static unsigned filled;                 // I/Q pairs in it so far
static uint64_t sample_clock;           // 12 MHz time of the next I/Q pair
static bool gap = true;                 // the next buffer doesn't follow the previous one
static uint64_t lost;                   // I/Q pairs lost before the next buffer
static struct sdr_radio *radio;

static void lostSamples(uint64_t adc_samples)
{
    // Give up the buffer in progress' position in time: what follows starts a new one
    if (filling && filled) {
        filling->validLength = filling->overlap + filled;
        fifo_enqueue(filling);
        filling = NULL;
    }
    sample_clock += adc_samples * 12 / (uint64_t) opt.rate;
    lost += adc_samples * 12 / (uint64_t) opt.rate / 5;
    gap = true;
    if (filling) {
        // Still empty
        filling->sampleTimestamp = sample_clock;
        filling->flags = MAGBUF_DISCONTINUOUS;
        filling->dropped = (unsigned) lost;
        lost = 0;
        gap = false;
    }
}

// Convert ADC samples and pass full buffers to the main thread
static void samplesIn(const uint16_t *in, unsigned n)
{
    while (n) {
        if (!filling) {
            filling = fifo_acquire(0 /* don't wait */);
            if (!filling) {
                // The demodulator can't keep up
                lostSamples(n);
                return;
            }
            filled = 0;
            filling->sampleTimestamp = sample_clock;
            filling->sysTimestamp = mstime();
            filling->flags = gap ? MAGBUF_DISCONTINUOUS : 0;
            filling->dropped = (unsigned) lost;
            lost = 0;
            filling->mean_level = filling->mean_power = 0;
            gap = false;
        }
        // Whole outputs only, never more than the buffer has room for
        const unsigned room = filling->totalLength - filling->overlap - filled;
        const unsigned take = MIN(n, airspyInputFor(converter, room));
        const unsigned got = airspyConvert(converter, in, take, (int16_t *) magbuf_sample(filling, filling->overlap + filled));
        in += take;
        n -= take;
        filled += got;
        sample_clock += 5 * got;
        if (filling->totalLength - filling->overlap - filled < 16) {
            filling->validLength = filling->overlap + filled;
            fifo_enqueue(filling);
            filling = NULL;
        }
    }
}

static int onTransfer(airspy_transfer *t)
{
    static uint16_t unpacked[1 << 17];
    sdrSetThread(radio);        // this is libairspy's thread
    sdrMonitor();
    if (Modes.exit || stop_requested)
        return 0;
    __atomic_store_n(&last_transfer, monotonicMs(), __ATOMIC_RELAXED);
    if (t->dropped_samples)
        lostSamples(t->dropped_samples);
    const uint16_t *s = t->samples;
    unsigned n = (unsigned) t->sample_count;
    if (opt.packing) {
        n = MIN(n, sizeof(unpacked) / sizeof(unpacked[0]));
        airspyUnpack(t->samples, unpacked, n);
        s = unpacked;
    }
    samplesIn(s, n);
    return 0;
}

//
// Device
//

static bool check(const char *what, int result)
{
    if (result == 0 || result == 1)
        return true;
    fprintf(stderr, "airspy: %s failed: %s\n", what, lib.error_name(result));
    return false;
}

static bool loadLibrary(void)
{
    static bool loaded, warned;
    if (loaded)
        return true;
    void *h = dlopen("libairspy.so.0", RTLD_NOW);
    if (!h && !(h = dlopen("libairspy.so", RTLD_NOW))) {
        if (!warned)
            fprintf(stderr, "airspy: can't load libairspy: %s\nOn Debian: apt install libairspy0\n", dlerror());
        warned = true;
        return false;
    }
    *(void **) &lib.list_devices = dlsym(h, "airspy_list_devices");
#define LOAD(name) do { \
        *(void **) &lib.name = dlsym(h, "airspy_" #name); \
        if (!lib.name) { fprintf(stderr, "airspy: libairspy has no airspy_" #name "\n"); return false; } \
    } while (0)
    LOAD(open); LOAD(open_sn); LOAD(close); LOAD(get_samplerates); LOAD(set_samplerate); LOAD(set_sample_type);
    LOAD(set_packing); LOAD(set_linearity_gain); LOAD(set_rf_bias); LOAD(set_freq); LOAD(start_rx); LOAD(stop_rx);
    LOAD(is_streaming); LOAD(board_partid_serialno_read); LOAD(error_name);
#undef LOAD
    return loaded = true;
}

bool airspyPresent()
{
    if (!loadLibrary())
        return false;
    if (!lib.list_devices)
        return true;            // can't tell
    uint64_t serials[16];
    const int n = lib.list_devices(serials, 16);
    for (int k = 0; k < n && k < 16; k++) {
        if (!opt.serial || serials[k] == opt.serial)
            return true;
    }
    return false;
}

int airspyGetGain()
{
    return gain;
}

double airspyGetGainDb(int step)
{
    return step;
}

int airspySetGain(int step)
{
    step = MAX(0, MIN(step, MAX_GAIN));
    if (check("setting the gain", lib.set_linearity_gain(device, (uint8_t) step)))
        gain = step;
    return gain;
}

bool airspyOpen()
{
    if (!loadLibrary())
        return false;
    if (!converter && !(converter = airspyInit(opt.rate))) {
        fprintf(stderr, "airspy: out of memory\n");
        return false;
    }
    const bool automatic = opt.adaptive_range || opt.adaptive_burst;
    if (!reopened)
        gain = automatic ? MAX(opt.gain_min, MIN(opt.gain, opt.gain_max)) : opt.gain;
    if (!check("opening the device", opt.serial ? lib.open_sn(&device, opt.serial) : lib.open(&device))) {
        device = NULL;
        return false;
    }
    uint32_t id[6] = { 0 };
    if (check("reading the serial number", lib.board_partid_serialno_read(device, id)))
        log_with_timestamp("airspy: using device with serial %08X%08X", id[4], id[5]);
    if (automatic)
        log_with_timestamp("airspy: gain %d, automatic from %d to %d%s%s", gain, opt.gain_min,
                           opt.adaptive_range ? opt.gain_max : MIN(opt.gain, opt.gain_max),
                           opt.adaptive_range ? ", for the dynamic range" : "", opt.adaptive_burst ? ", for loud messages" : "");
    else
        log_with_timestamp("airspy: gain %d, fixed", gain);

    if (!check("setting the sample type", lib.set_sample_type(device, AIRSPY_SAMPLE_RAW)) ||
        !check("setting bit packing", lib.set_packing(device, opt.packing)))
        return false;

    // The library lists rates in I/Q or in real samples, depending on its version. The list's
    // index works with both; a rate that isn't listed is given in I/Q samples per second
    uint32_t n = 0, rates[32], setting = 0;
    const uint32_t iq = (uint32_t) opt.rate * 500000;
    bool listed = false;
    if (check("listing the sample rates", lib.get_samplerates(device, &n, 0)) && n && n <= 32 &&
        check("listing the sample rates", lib.get_samplerates(device, rates, n))) {
        uint32_t top = 0;
        for (uint32_t k = 0; k < n; k++)
            top = MAX(top, rates[k]);
        for (uint32_t k = 0; k < n && !listed; k++) {
            // 6, 10 or 12 MS/s I/Q; a list in real samples has 12, 20 or 24
            if (rates[k] == iq * 2 || (rates[k] == iq && !(opt.rate == 24 && top > iq))) {
                setting = k;
                listed = true;
            }
        }
    }
    if (!listed) {
        log_with_timestamp("airspy: %d MS/s isn't officially supported by this device, trying it anyway", opt.rate);
        setting = iq * 2;       // for this sample type the library sends the value as it is, in kHz
    }
    if (reopened) {
        // Timestamps jump by an hour, so that MLAT clients can't fail to notice that the
        // clock started anew
        sample_clock += 3600ULL * 12000000;
        gap = true;
    }
    reopened = true;
    return check("setting the sample rate", lib.set_samplerate(device, setting)) &&
           check("setting the gain", lib.set_linearity_gain(device, (uint8_t) gain)) &&
           check("setting the bias tee", lib.set_rf_bias(device, opt.bias)) &&
           check("setting the frequency", lib.set_freq(device, (uint32_t) Modes.freq));
}

void airspyRun()
{
    if (!device)
        return;

    radio = sdrCurrent();
    stop_requested = false;
    __atomic_store_n(&last_transfer, monotonicMs(), __ATOMIC_RELAXED);
    if (!check("starting", lib.start_rx(device, onTransfer, NULL)))
        return;

    while (!Modes.exit && !stop_requested) {
        struct timespec slp = { 0, 100 * 1000 * 1000 };
        nanosleep(&slp, NULL);
        // Unplugged: libairspy sees that itself. Else something is stuck
        if (!lib.is_streaming(device)) {
            fprintf(stderr, "airspy: the device stopped, probably lost the USB connection\n");
            break;
        }
        if (monotonicMs() - __atomic_load_n(&last_transfer, __ATOMIC_RELAXED) > 5000) {
            fprintf(stderr, "airspy: no samples for 5 seconds\n");
            break;
        }
    }

    lib.stop_rx(device);        // there are no more callbacks after this
    lostSamples(0);             // pass on what's left
}

void airspyStop()
{
    stop_requested = true;
}

void airspyClose()
{
    if (device) {
        if (opt.bias)
            lib.set_rf_bias(device, 0);
        lib.close(device);
        device = NULL;
    }
    airspyFree(converter);
    converter = NULL;
}
