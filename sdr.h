// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// sdr.h: generic SDR infrastructure (header)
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

#ifndef SDR_H
#define SDR_H

// Common interface to different SDR inputs.

//
// Several radios can work at the same time ("--device-type rtlsdr,airspy"). Each has a thread
// and a queue of its own, and the main thread demodulates the samples of all of them. If one
// fails the others carry on, while its thread tries to get it working again.
//
// Many functions are about "the current radio". For a radio's own thread that is always that
// radio. For the main thread it's the main radio, except between sdrBeginBuffer() and
// sdrEndBuffer().
//
// The main radio is the first one of --device-type, and the only one whose messages have
// timestamps: clocks of different radios have nothing to do with each other, and MLAT needs one
// clock. Adaptive gain and the "local" part of the statistics are also about it.

#define SDR_MAX_RADIOS 4

struct sdr_radio;
struct mag_buf;
struct modesMessage;

struct sdr_info {
    const char *name;
    bool ok;
    const char *error;              // what is wrong, if !ok
    uint64_t messages;              // since the start, including those that other receivers also got
    double gain;                    // dB, or for an Airspy its gain setting; -1 if not known
    double noise;                   // dBFS; 0 if not known
    uint64_t samples_processed, samples_dropped;
    unsigned accepted[3];           // messages by number of repaired bits
};

void sdrInitConfig();
void sdrShowHelp();
bool sdrHandleOption(int argc, char **argv, int *jptr);

// Open the radios and make their queues. A radio that can't be opened doesn't count as an error:
// it's tried again later. Returns false if there's no point in continuing
bool sdrOpen();
void sdrStart();                    // start the threads
void sdrStop();                     // stop them. Returns when they have
void sdrClose();

// Main thread: around the processing of a buffer
struct sdr_radio *sdrBeginBuffer(struct mag_buf *buf);
void sdrEndBuffer();
void sdrWatch();                    // call often: notices radios that stopped sending samples

// Main thread: count a message, from any source. Returns false if it's not to be used
bool sdrCountMessage(struct modesMessage *mm);
uint64_t sdrRemoteMessages();       // from receivers on the network
uint64_t sdrMlatMessages();         // MLAT results, also from the network

unsigned sdrCount();                // number of radios
void sdrGetInfo(unsigned index, struct sdr_info *info);

struct sdr_radio *sdrCurrent();
struct sdr_radio *sdrMain();
const char *sdrCurrentName();
unsigned sdrCurrentIndex();         // 0 .. SDR_MAX_RADIOS - 1; the main radio is 0
bool sdrMainWasOpened();            // has the main radio worked at all, so that its gains are known?
bool sdrIsLive();                   // samples from a radio, not a file
unsigned sdrQueueLength();          // buffers in the current radio's queue

// The main radio's VGA (RTL-SDR with R820T or R828D and our own driver), and setting both that and the usual gain
// without telling the user. sdrGetGain() and the like are about the usual gain, of the LNA and mixer
bool sdrCanSplit();
double sdrGetVgaGainDb();
bool sdrSetSplit(int step, double vga_db);

// Drivers whose samples arrive on another thread than run()'s: call this from there first
void sdrSetThread(struct sdr_radio *radio);

// Gain control of the current radio
int sdrGetGain();              // return current gain step 0..N, or -1 if gain control is not supported
int sdrGetMaxGain();           // return maximum gain step, or -1 if gain control is not supported
double sdrGetGainDb(int step); // return gain in dB for the given gain step, or 0.0 if gain control is not supported
int sdrSetGain(int step);      // set gain step; return actual gain step used, or -1 if gain control is not supported

// Call periodically from the SDR read thread to update reader thread CPU stats:
void sdrMonitor();
// Retrieve CPU stats and add new CPU time to *addTo
void sdrUpdateCPUTime(struct timespec *addTo);

#endif
