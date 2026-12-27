// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// dedup.h: recognise transmissions that several receivers heard (prototypes)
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

#ifndef DUMP1090_DEDUP_H
#define DUMP1090_DEDUP_H

#include <stdint.h>

// Copies of one transmission from different receivers arrive within this time (milliseconds)
#ifndef DEDUP_WINDOW
#define DEDUP_WINDOW 250
#endif

// Returns 1 if another receiver already delivered this transmission, else 0. For Mode S and Mode A/C.
//   msg, bytes:  the message
//   source:      which receiver it is from (modesMessage.receiver)
//   now:         time in milliseconds
int dedupCheck(const uint8_t *msg, unsigned bytes, unsigned source, uint64_t now);

#endif
