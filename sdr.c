// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// sdr.c: generic SDR infrastructure
//
// Copyright (c) 2016-2017 Oliver Jowett <oliver@mutability.co.uk>
// Copyright (c) 2017 FlightAware LLC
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

#include <stddef.h>
#include <limits.h>

#include "sdr_ifile.h"
#ifdef ENABLE_AIRSPY
#  include "sdr_airspy.h"
#endif
#ifdef ENABLE_RTLSDR
#  include "sdr_rtlsdr.h"
#endif
#ifdef ENABLE_BLADERF
#  include "sdr_bladerf.h"
#endif
#ifdef ENABLE_HACKRF
#  include "sdr_hackrf.h"
#endif
#ifdef ENABLE_LIMESDR
#  include "sdr_limesdr.h"
#endif
#ifdef ENABLE_SOAPYSDR
#  include "sdr_soapy.h"
#endif

typedef struct {
    const char *name;
    sdr_type_t sdr_type;
    void (*initConfig)();
    void (*showHelp)();
    bool (*handleOption)(int, char**, int*);
    bool (*open)();
    void (*run)();
    void (*stop)();
    void (*close)();
    int (*getgain)();
    int (*getmaxgain)();
    double (*getgaindb)(int);
    int (*setgain)(int);
} sdr_handler;

static void noInitConfig()
{
}

static void noShowHelp()
{
}

static bool noHandleOption(int argc, char **argv, int *jptr)
{
    MODES_NOTUSED(argc);
    MODES_NOTUSED(argv);
    MODES_NOTUSED(jptr);

    return false;
}

static bool noOpen()
{
    fprintf(stderr, "Net-only mode, no SDR device or file open.\n");
    return true;
}

static void noRun()
{
}

static void noStop()
{
}

static void noClose()
{
}

static int noGetGain()
{
    return -1;
}

static int noGetMaxGain()
{
    return -1;
}

static double noGetGainDb(int step)
{
    MODES_NOTUSED(step);
    return 0.0;
}

static int noSetGain(int step)
{
    MODES_NOTUSED(step);
    return 0;
}

static bool unsupportedOpen()
{
    fprintf(stderr, "Support for this SDR type was not enabled in this build.\n");
    return false;
}

static sdr_handler sdr_handlers[] = {
#ifdef ENABLE_RTLSDR
    { "rtlsdr", SDR_RTLSDR, rtlsdrInitConfig, rtlsdrShowHelp, rtlsdrHandleOption, rtlsdrOpen, rtlsdrRun, rtlsdrStop, rtlsdrClose, rtlsdrGetGain, rtlsdrGetMaxGain, rtlsdrGetGainDb, rtlsdrSetGain },
#endif

#ifdef ENABLE_AIRSPY
    { "airspy", SDR_AIRSPY, airspyInitConfig, airspyShowHelp, airspyHandleOption, airspyOpen, airspyRun, airspyStop, airspyClose, airspyGetGain, noGetMaxGain, airspyGetGainDb, airspySetGain },
#endif

#ifdef ENABLE_BLADERF
    { "bladerf", SDR_BLADERF, bladeRFInitConfig, bladeRFShowHelp, bladeRFHandleOption, bladeRFOpen, bladeRFRun, noStop, bladeRFClose, noGetGain, noGetMaxGain, noGetGainDb, noSetGain },
#endif

#ifdef ENABLE_HACKRF
    { "hackrf", SDR_HACKRF, hackRFInitConfig, hackRFShowHelp, hackRFHandleOption, hackRFOpen, hackRFRun, noStop, hackRFClose, noGetGain, noGetMaxGain, noGetGainDb, noSetGain },
#endif
#ifdef ENABLE_LIMESDR
    { "limesdr", SDR_LIMESDR, limesdrInitConfig, limesdrShowHelp, limesdrHandleOption, limesdrOpen, limesdrRun, noStop, limesdrClose, noGetGain, noGetMaxGain, noGetGainDb, noSetGain },
#endif
#ifdef ENABLE_SOAPYSDR
    { "soapy", SDR_SOAPYSDR, soapyInitConfig, soapyShowHelp, soapyHandleOption, soapyOpen, soapyRun, noStop, soapyClose, soapyGetGain, soapyGetMaxGain, soapyGetGainDb, soapySetGain },
#endif

    { "none", SDR_NONE, noInitConfig, noShowHelp, noHandleOption, noOpen, noRun, noStop, noClose, noGetGain, noGetMaxGain, noGetGainDb, noSetGain },
    { "ifile", SDR_IFILE, ifileInitConfig, ifileShowHelp, ifileHandleOption, ifileOpen, ifileRun, noStop, ifileClose, noGetGain, noGetMaxGain, noGetGainDb, noSetGain },

    { NULL, SDR_NONE, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL } /* must come last */
};

//
// Radios in use
//

enum radio_state { RADIO_STARTING, RADIO_RUNNING, RADIO_FAILED };

struct sdr_radio {
    const sdr_handler *handler;
    unsigned index;
    struct fifo *fifo;
    unsigned buffers;                   // in the queue

    pthread_t thread;
    bool thread_started;

    // Between threads (atomic)
    int state;                          // enum radio_state
    const char *error;                  // why it's not running
    uint64_t opened;                    // when it was last opened (monotonic ms)

    pthread_mutex_t open_mutex;         // while others than the radio's own thread use the device
    bool open;                          // .. which they may do only if this is set

    pthread_mutex_t cpu_mutex;
    struct timespec cpu;                // CPU time that isn't in the statistics yet

    // Main thread only
    struct decoder_settings decoder;
    uint64_t messages;
    uint64_t last_buffer;               // when it last delivered samples (monotonic ms)
    uint64_t gave_up;                   // when it was told to stop as there were no samples
    struct stats local;                 // totals, only for radios other than the main one
};

static struct sdr_radio radios[SDR_MAX_RADIOS];
static unsigned radio_count;
static __thread struct sdr_radio *current;

static struct decoder_settings base_decoder;    // from the command line: for the network and most radios
static uint64_t remote_messages, mlat_messages;

// --device-type, in order
static const sdr_handler *requested[SDR_MAX_RADIOS];
static unsigned requested_count;

// No samples for this long means that something is stuck (ms)
#define NO_SAMPLES_REOPEN 10000         // for radios that can be closed and opened again
#define NO_SAMPLES_GIVE_UP 30000        // for others, and for a driver to react

static uint64_t monotonicMs()
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t) t.tv_sec * 1000 + (uint64_t) t.tv_nsec / 1000000;
}

void sdrInitConfig()
{
    // Default SDR is the first type available in the handlers array.
    Modes.sdr_type = sdr_handlers[0].sdr_type;

    for (int i = 0; sdr_handlers[i].name; ++i) {
        sdr_handlers[i].initConfig();
    }
}

void sdrShowHelp()
{
    printf("--device-type <types>    Select SDR type (default: %s), or several separated by commas,\n", sdr_handlers[0].name);
    printf("                         such as rtlsdr,airspy, to use one of each at the same time.\n");
    printf("                         Only messages from the first one have timestamps (for MLAT)\n");
    printf("\n");

    for (int i = 0; sdr_handlers[i].name; ++i) {
        sdr_handlers[i].showHelp();
    }
}

static bool parseDeviceTypes(const char *arg)
{
    requested_count = 0;
    for (const char *p = arg; ; ) {
        const size_t len = strcspn(p, ",");
        const sdr_handler *found = NULL;
        for (int i = 0; sdr_handlers[i].name; ++i) {
            if (strlen(sdr_handlers[i].name) == len && !strncasecmp(sdr_handlers[i].name, p, len))
                found = &sdr_handlers[i];
        }
        if (!found) {
            fprintf(stderr, "SDR type '%.*s' not recognized. ", (int) len, p);
            return false;
        }
        for (unsigned i = 0; i < requested_count; ++i) {
            if (requested[i] == found) {
                fprintf(stderr, "Only one %s device can be used at a time. ", found->name);
                return false;
            }
        }
        if (requested_count == SDR_MAX_RADIOS) {
            fprintf(stderr, "Too many SDR types. ");
            return false;
        }
        requested[requested_count++] = found;

        p += len;
        if (!*p++)
            break;
    }

    if (requested_count > 1) {
        for (unsigned i = 0; i < requested_count; ++i) {
            if (requested[i]->sdr_type == SDR_NONE) {
                fprintf(stderr, "SDR type 'none' can't be combined with others. ");
                return false;
            }
        }
    }

    Modes.sdr_type = requested[0]->sdr_type;
    return true;
}

bool sdrHandleOption(int argc, char **argv, int *jptr)
{
    int j = *jptr;
    if (!strcmp(argv[j], "--device-type")) {
        if ((j+1) < argc && parseDeviceTypes(argv[j+1])) {
            *jptr = j + 1;
            return true;
        }

        fprintf(stderr, "Supported SDR types:\n");
        for (int i = 0; sdr_handlers[i].name; ++i) {
            fprintf(stderr, "  %s\n", sdr_handlers[i].name);
        }

        return false;
    }

    bool handled = false;
    for (int i = 0; sdr_handlers[i].name; ++i) {
        handled = sdr_handlers[i].handleOption(argc, argv, jptr) || handled;
    }

    return handled;
}

struct sdr_radio *sdrMain()
{
    return &radios[0];
}

struct sdr_radio *sdrCurrent()
{
    return current ? current : &radios[0];
}

unsigned sdrCurrentIndex()
{
    return sdrCurrent()->index;
}

const char *sdrCurrentName()
{
    return sdrCurrent()->handler->name;
}

unsigned sdrQueueLength()
{
    return sdrCurrent()->buffers;
}

bool sdrMainWasOpened()
{
    return radio_count == 0 || __atomic_load_n(&radios[0].opened, __ATOMIC_ACQUIRE) != 0;
}

bool sdrIsLive()
{
    return sdrCurrent()->handler->sdr_type != SDR_IFILE;
}

void sdrSetThread(struct sdr_radio *radio)
{
    current = radio;
    fifo_select(radio->fifo);
}

unsigned sdrCount()
{
    return radio_count;
}

static inline int getState(const struct sdr_radio *r)
{
    return __atomic_load_n(&r->state, __ATOMIC_ACQUIRE);
}

//
// Opening
//

// These drivers can close and reopen their device
static bool canReopen(const struct sdr_radio *r)
{
    return r->handler->sdr_type == SDR_RTLSDR || r->handler->sdr_type == SDR_AIRSPY;
}

// Is the device there? Quiet, unlike open()
static bool isPresent(const struct sdr_radio *r)
{
#ifdef ENABLE_RTLSDR
    if (r->handler->sdr_type == SDR_RTLSDR)
        return rtlsdrPresent();
#endif
#ifdef ENABLE_AIRSPY
    if (r->handler->sdr_type == SDR_AIRSPY)
        return airspyPresent();
#endif
    MODES_NOTUSED(r);
    return true;
}

static void setOpen(struct sdr_radio *r, bool open)
{
    pthread_mutex_lock(&r->open_mutex);
    r->open = open;
    pthread_mutex_unlock(&r->open_mutex);
}

static void setFailed(struct sdr_radio *r, const char *error)
{
    __atomic_store_n(&r->error, error, __ATOMIC_RELEASE);
    __atomic_store_n(&r->state, RADIO_FAILED, __ATOMIC_RELEASE);
}

static bool openRadio(struct sdr_radio *r)
{
    if (!r->handler->open()) {
        r->handler->close();        // whatever was opened
        return false;
    }

    setOpen(r, true);
    __atomic_store_n(&r->opened, monotonicMs(), __ATOMIC_RELEASE);
    __atomic_store_n(&r->state, RADIO_RUNNING, __ATOMIC_RELEASE);
    return true;
}

static void initRadio(unsigned index, const sdr_handler *handler)
{
    struct sdr_radio *r = &radios[index];
    r->handler = handler;
    r->index = index;
    r->state = RADIO_STARTING;
    pthread_mutex_init(&r->open_mutex, NULL);
    pthread_mutex_init(&r->cpu_mutex, NULL);
    reset_stats(&r->local);
}

static void selectDecoder(const struct decoder_settings *d)
{
    Modes.decoder = *d;
    modesChecksumSelect(d->nfix_crc);
}

bool sdrOpen()
{
    static const sdr_handler unsupported_handler = { "unsupported", SDR_NONE, noInitConfig, noShowHelp, noHandleOption, unsupportedOpen, noRun, noStop, noClose, noGetGain, noGetMaxGain, noGetGainDb, noSetGain };

    base_decoder = Modes.decoder;

    // Options such as --ifile and --net-only replace the radios, unless --device-type has them too
    bool listed = false;
    for (unsigned i = 0; i < requested_count; ++i)
        listed = listed || requested[i]->sdr_type == Modes.sdr_type;
    if (!listed) {
        requested[0] = &unsupported_handler;
        requested_count = 1;
        for (int i = 0; sdr_handlers[i].name; ++i) {
            if (Modes.sdr_type == sdr_handlers[i].sdr_type) {
                requested[0] = &sdr_handlers[i];
                break;
            }
        }
    }

    if (requested[0]->sdr_type == SDR_NONE) {
        // This is all there is to do without radios
        initRadio(0, requested[0]);
        return requested[0]->open();
    }

    radio_count = requested_count;
    for (unsigned i = 0; i < radio_count; ++i) {
        struct sdr_radio *r = &radios[i];
        initRadio(i, requested[i]);
        r->decoder = base_decoder;
        r->buffers = Modes.demod_2400x ? MODES_MAG_BUFFERS_2400X : MODES_MAG_BUFFERS;
        unsigned samples = MODES_MAG_BUF_SAMPLES;
#ifdef ENABLE_AIRSPY
        if (r->handler->sdr_type == SDR_IFILE && Modes.airspy_file)
            airspyDecoder(&r->decoder);
        if (r->handler->sdr_type == SDR_AIRSPY) {
            if (!Modes.demod_2400x) {
                fprintf(stderr, "airspy: this needs the DEMOD_2400X demodulator, so it can't be used with --no-demod2400x\n");
                return false;
            }
            airspyDecoder(&r->decoder);
            // Smaller buffers, for less delay, but room for the same time
            samples = AIRSPY_BUF_SAMPLES;
            r->buffers *= MODES_MAG_BUF_SAMPLES / AIRSPY_BUF_SAMPLES;
        }
#endif
        modesChecksumInit(r->decoder.nfix_crc);

        // The DEMOD_2400X demodulator takes I/Q samples, the stock one magnitudes
        if (!(r->fifo = fifo_create(r->buffers, samples + Modes.trailing_samples, Modes.demod_2400x ? 1 : 0, Modes.trailing_samples))) {
            fprintf(stderr, "Out of memory allocating FIFO\n");
            return false;
        }
    }
    selectDecoder(&base_decoder);

    for (unsigned i = 0; i < radio_count; ++i) {
        struct sdr_radio *r = &radios[i];
        current = r;
        const bool ok = openRadio(r);
        current = NULL;
        if (!ok) {
            if (!canReopen(r) && radio_count == 1)
                return false;
            setFailed(r, isPresent(r) ? "can't open the device" : "device not found");
            if (canReopen(r))
                log_with_timestamp("%s: not working (%s), will keep trying", r->handler->name, r->error);
            else
                log_with_timestamp("%s: not working (%s)", r->handler->name, r->error);
        }
        r->last_buffer = monotonicMs();
    }

    return true;
}

//
// Radio threads
//

// Sleep for a while; returns false if it's time to exit
static bool waitMs(unsigned ms)
{
    for (unsigned t = 0; t < ms && !Modes.exit; t += 100) {
        struct timespec slp = { 0, 100 * 1000 * 1000 };
        nanosleep(&slp, NULL);
    }
    return !Modes.exit;
}

static void *radioThread(void *arg)
{
    struct sdr_radio *r = arg;
    char name[16];
    snprintf(name, sizeof(name), "dump1090-%.6s", radio_count > 1 ? r->handler->name : "sdr");
    set_thread_name(name);
    sdrSetThread(r);

    bool open = getState(r) == RADIO_RUNNING;
    unsigned delay = 5000, failures = 0;
    while (!Modes.exit) {
        if (open) {
            sdrMonitor();
            const uint64_t start = monotonicMs();
            r->handler->run();
            sdrMonitor();
            if (Modes.exit)
                break;              // the device is closed at the end

            if (r->handler->sdr_type == SDR_IFILE || (!canReopen(r) && radio_count == 1)) {
                // End of the file, or a driver that can't start again
                Modes.exit = 2;
                fifo_halt();        // wakes the main thread, if it's still waiting
                break;
            }

            if (getState(r) == RADIO_RUNNING)       // else sdrWatch() has the reason
                setFailed(r, "stopped working");
            log_with_timestamp("%s: %s%s", r->handler->name, r->error,
                               canReopen(r) ? ", trying to get it working again" : "");
            setOpen(r, false);
            r->handler->close();
            open = false;
            // If it keeps failing soon after opening it, try less often
            failures = (monotonicMs() - start < 60000 ? failures + 1 : 0);
            delay = (failures < 4 ? 5000 : 30000);
        }

        if (!canReopen(r) || !waitMs(delay))
            break;

        if (!isPresent(r)) {
            __atomic_store_n(&r->error, "device not found", __ATOMIC_RELEASE);
            delay = 5000;
            continue;
        }

        open = openRadio(r);
        if (!open) {
            __atomic_store_n(&r->error, "can't open the device", __ATOMIC_RELEASE);
            delay = (delay < 30000 ? 2 * delay : 60000);
        }
    }

    return NULL;
}

void sdrStart()
{
    for (unsigned i = 0; i < radio_count; ++i) {
        radios[i].last_buffer = monotonicMs();
        const int err = pthread_create(&radios[i].thread, NULL, radioThread, &radios[i]);
        if (err) {
            log_with_timestamp("Can't start a thread for %s: %s", radios[i].handler->name, strerror(err));
            Modes.exit = 2;
            return;
        }
        radios[i].thread_started = true;
    }
}

// Tell the driver to stop. Its device can't be closed meanwhile
static void stopRadio(struct sdr_radio *r)
{
    pthread_mutex_lock(&r->open_mutex);
    if (r->open)
        r->handler->stop();
    pthread_mutex_unlock(&r->open_mutex);
}

void sdrStop()
{
    for (unsigned i = 0; i < radio_count; ++i)
        stopRadio(&radios[i]);      // wake up and exit

    fifo_halt();

    for (unsigned i = 0; i < radio_count; ++i) {
        if (radios[i].thread_started && join_thread(radios[i].thread, NULL, 30000) == ETIMEDOUT) {
            log_with_timestamp("Receive thread for %s did not shut down cleanly in 30 seconds, aborting.", radios[i].handler->name);
            abort(); // Can't complete cleanup while the receive thread is active; bail out.
        }
        radios[i].thread_started = false;
    }
}

void sdrClose()
{
    for (unsigned i = 0; i < radio_count; ++i) {
        setOpen(&radios[i], false);
        radios[i].handler->close();
    }
}

//
// Main thread
//

void sdrWatch()
{
    const uint64_t now = monotonicMs();
    bool any_working = false, any_wedged = false;

    for (unsigned i = 0; i < radio_count; ++i) {
        struct sdr_radio *r = &radios[i];
        if (getState(r) == RADIO_RUNNING) {
            r->gave_up = 0;
            const uint64_t opened = __atomic_load_n(&r->opened, __ATOMIC_ACQUIRE);
            const uint64_t since = (opened > r->last_buffer ? opened : r->last_buffer);
            if (now > since && now - since > (canReopen(r) ? NO_SAMPLES_REOPEN : NO_SAMPLES_GIVE_UP)) {
                if (!canReopen(r) && radio_count == 1) {
                    log_with_timestamp("No samples received from the SDR for a long time. Maybe the hardware is wedged? Giving up.");
                    Modes.exit = 2; // abnormal exit
                    return;
                }
                log_with_timestamp("%s: no samples received for a long time, maybe the hardware is wedged?", r->handler->name);
                setFailed(r, "sends no samples");
                r->gave_up = now;
                stopRadio(r);
            } else {
                any_working = true;
            }
        } else if (r->gave_up && now - r->gave_up > NO_SAMPLES_GIVE_UP) {
            // Did its thread leave the driver?
            pthread_mutex_lock(&r->open_mutex);
            if (r->open)
                any_wedged = true;
            else
                r->gave_up = 0;
            pthread_mutex_unlock(&r->open_mutex);
        }
    }

    if (any_wedged && !any_working) {
        // Only a new process can help
        log_with_timestamp("The SDR driver doesn't respond, and no other radio is working. Giving up.");
        Modes.exit = 2;
    }
}

// The part of the statistics that demodulators update. Those of the main radio stay in
// stats_current as ever, others have their own
#define SWAP(first, end) swapBytes((char *) &Modes.stats_current + offsetof(struct stats, first), \
                                   (char *) &r->local + offsetof(struct stats, first), \
                                   offsetof(struct stats, end) - offsetof(struct stats, first))

static void swapBytes(char *a, char *b, size_t n)
{
    char t[256];
    while (n) {
        const size_t k = (n < sizeof(t) ? n : sizeof(t));
        memcpy(t, a, k);
        memcpy(a, b, k);
        memcpy(b, t, k);
        a += k;
        b += k;
        n -= k;
    }
}

static void swapStats(struct sdr_radio *r)
{
    SWAP(demod_preambles, sdr_gain);
    SWAP(noise_power_sum, remote_received_modeac);
}

struct sdr_radio *sdrBeginBuffer(struct mag_buf *buf)
{
    struct sdr_radio *r = &radios[0];
    for (unsigned i = 0; i < radio_count; ++i) {
        if (radios[i].fifo == buf->fifo)
            r = &radios[i];
    }

    if (r->last_buffer < __atomic_load_n(&r->opened, __ATOMIC_ACQUIRE))
        log_with_timestamp("%s: working", r->handler->name);        // again, or at last
    r->last_buffer = monotonicMs();
    current = r;
    if (r != &radios[0])
        swapStats(r);
    selectDecoder(&r->decoder);
#ifdef ENABLE_AIRSPY
    if (r->handler->sdr_type == SDR_AIRSPY)
        airspyBeginBuffer(buf);
#endif
    return r;
}

void sdrEndBuffer()
{
    if (current && current != &radios[0])
        swapStats(current);
    current = NULL;
    selectDecoder(&base_decoder);
}

bool sdrCountMessage(struct modesMessage *mm)
{
    if (mm->remote) {
        if (mm->source == SOURCE_MLAT)
            ++mlat_messages;
        else
            ++remote_messages;
        return true;
    }

    struct sdr_radio *r = sdrCurrent();
    mm->receiver = r->index;
    if (r->index)
        mm->timestampMsg = 0;       // from a clock that the other timestamps don't use

#ifdef ENABLE_AIRSPY
    if (!airspyCheckMessage(mm, r->handler->sdr_type == SDR_AIRSPY || Modes.airspy_file))
        return false;
#endif

    ++r->messages;
    return true;
}

uint64_t sdrRemoteMessages()
{
    return remote_messages;
}

uint64_t sdrMlatMessages()
{
    return mlat_messages;
}

void sdrGetInfo(unsigned index, struct sdr_info *info)
{
    struct sdr_radio *r = &radios[index];
    const int state = getState(r);
    memset(info, 0, sizeof(*info));
    info->name = r->handler->name;
    // After a failure, it's only working when there are samples again
    info->ok = state == RADIO_RUNNING && r->last_buffer >= __atomic_load_n(&r->opened, __ATOMIC_ACQUIRE);
    if (!info->ok && !(info->error = __atomic_load_n(&r->error, __ATOMIC_ACQUIRE)))
        info->error = "not started";
    info->messages = r->messages;
    const int step = r->handler->getgain();
    info->gain = step < 0 ? -1 : r->handler->getgaindb(step);

    // The main radio's are in the usual place
    struct stats sum;
    const struct stats *st = &r->local;
    if (index == 0) {
        add_stats(&Modes.stats_current, &Modes.stats_alltime, &sum);
        st = &sum;
    }
    info->samples_processed = st->samples_processed;
    info->samples_dropped = st->samples_dropped;
    for (int k = 0; k <= MODES_MAX_BITERRORS && k < 3; ++k)
        info->accepted[k] = st->demod_accepted[k];
#ifdef ENABLE_AIRSPY
    if (r->handler->sdr_type == SDR_AIRSPY) {
        info->noise = airspyNoise();
        return;
    }
#endif
    if (st->noise_power_sum > 0 && st->noise_power_count > 0)
        info->noise = 10 * log10(st->noise_power_sum / st->noise_power_count);
}

//
// CPU time of the radios' threads
//

void sdrMonitor()
{
    static __thread bool started;
    static __thread struct timespec start;

    if (!started) {
        started = true;
        start_cpu_timing(&start);
        return;
    }

    struct sdr_radio *r = sdrCurrent();
    pthread_mutex_lock(&r->cpu_mutex);
    update_cpu_timing(&start, &r->cpu);
    pthread_mutex_unlock(&r->cpu_mutex);
}

void sdrUpdateCPUTime(struct timespec *addTo)
{
    for (unsigned i = 0; i < radio_count; ++i) {
        struct sdr_radio *r = &radios[i];
        pthread_mutex_lock(&r->cpu_mutex);
        add_timespecs(&r->cpu, addTo, addTo);
        r->cpu.tv_sec = 0;
        r->cpu.tv_nsec = 0;
        pthread_mutex_unlock(&r->cpu_mutex);
    }
}

//
// Gain
//

int sdrGetGain()
{
    return sdrCurrent()->handler->getgain();
}

int sdrGetMaxGain()
{
    return sdrCurrent()->handler->getmaxgain();
}

double sdrGetGainDb(int step)
{
    return sdrCurrent()->handler->getgaindb(step);
}

int sdrSetGain(int step)
{
    struct sdr_radio *r = sdrCurrent();
    pthread_mutex_lock(&r->open_mutex);
    const int result = (r->open ? r->handler->setgain(step) : r->handler->getgain());
    pthread_mutex_unlock(&r->open_mutex);
    return result;
}

bool sdrCanSplit()
{
#ifdef ENABLE_RTLSDR
    return radios[0].handler && radios[0].handler->setgain == rtlsdrSetGain && rtlsdrCanSplit();
#else
    return false;
#endif
}

double sdrGetVgaGainDb()
{
#ifdef ENABLE_RTLSDR
    return rtlsdrGetVgaGainDb();
#else
    return 0;
#endif
}

bool sdrSetSplit(int step, double vga_db)
{
    bool ok = false;
    pthread_mutex_lock(&radios[0].open_mutex);
#ifdef ENABLE_RTLSDR
    if (radios[0].open)
        ok = rtlsdrSetSplit(step, vga_db);
#else
    MODES_NOTUSED(step);
    MODES_NOTUSED(vga_db);
#endif
    pthread_mutex_unlock(&radios[0].open_mutex);
    return ok;
}
