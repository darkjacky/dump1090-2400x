// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// dedup.c: recognise transmissions that several receivers heard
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

// Messages often come without usable timestamps (and if they have them, from unrelated
// clocks), so copies are recognised by content and time of arrival. Aircraft do send the
// same content repeatedly within the window, e.g. replies to several interrogations, so
// copies are paired up: each transmission here counts at most one message per receiver,
// and the n-th copy from one receiver goes with the n-th from another.

#define DEDUP_ENTRIES 16384      // power of 2; more than arrive within DEDUP_WINDOW
#define DEDUP_BUCKETS 4096       // power of 2
#define MODEAC_MARK 0xFF         // first byte; a Mode S message that starts like this is a long one

struct dedup_entry {
    uint64_t time;               // arrival of the first copy
    uint64_t receivers;          // bitmap of the receivers that delivered it
    uint32_t older;              // number of the previous entry in this bucket
    uint8_t  bytes;
    uint8_t  msg[MODES_LONG_MSG_BYTES];
};

// Entries are numbered from 1; entry n is in entries[n % DEDUP_ENTRIES] until it's overwritten
static struct dedup_entry entries[DEDUP_ENTRIES];
static uint32_t newest[DEDUP_BUCKETS];
static uint32_t last_entry;

static unsigned dedupHash(const uint8_t *msg, unsigned bytes)
{
    // The last 7 bytes include the CRC, which depends on all of the message
    uint64_t v = 0;
    memcpy(&v, msg + bytes - 7, 7);
    return (unsigned) ((v * 0x9E3779B97F4A7C15ULL) >> 32) & (DEDUP_BUCKETS - 1);
}

int dedupCheck(const uint8_t *msg, unsigned bytes, unsigned source, uint64_t now)
{
    // Mode A/C has 2 bytes. Extend it to something that is never a valid short Mode S message
    uint8_t modeac[MODES_SHORT_MSG_BYTES] = { MODEAC_MARK };
    if (bytes == MODEAC_MSG_BYTES) {
        memcpy(modeac + MODES_SHORT_MSG_BYTES - MODEAC_MSG_BYTES, msg, MODEAC_MSG_BYTES);
        msg = modeac;
        bytes = MODES_SHORT_MSG_BYTES;
    }
    if (bytes < MODES_SHORT_MSG_BYTES || bytes > MODES_LONG_MSG_BYTES)
        return 0;

    // Network connections share the bits that aren't for local radios
    const uint64_t receiver = 1ULL << (source < SDR_MAX_RADIOS ? source :
                                       SDR_MAX_RADIOS + (source - SDR_MAX_RADIOS) % (64 - SDR_MAX_RADIOS));
    uint32_t *bucket = &newest[dedupHash(msg, bytes)];

    // Find the oldest copy that this receiver hasn't delivered yet
    struct dedup_entry *match = NULL;
    for (uint32_t n = *bucket; n && last_entry - n < DEDUP_ENTRIES; ) {
        struct dedup_entry *e = &entries[n & (DEDUP_ENTRIES - 1)];
        if (now - e->time > DEDUP_WINDOW)       // also if the clock was set back
            break;
        if (!(e->receivers & receiver) && e->bytes == bytes && !memcmp(e->msg, msg, bytes))
            match = e;
        n = e->older;
    }

    if (match) {
        match->receivers |= receiver;
        return 1;
    }

    if (++last_entry == 0)                      // 0 means none
        ++last_entry;
    struct dedup_entry *e = &entries[last_entry & (DEDUP_ENTRIES - 1)];
    e->time = now;
    e->receivers = receiver;
    e->older = *bucket;
    e->bytes = (uint8_t) bytes;
    memcpy(e->msg, msg, bytes);
    *bucket = last_entry;
    return 0;
}
