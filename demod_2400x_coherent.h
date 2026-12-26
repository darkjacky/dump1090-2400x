// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// demod_2400x_coherent.h: coherent second pass for DEMOD_2400X
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

#ifndef DEMOD_2400X_COHERENT_H
#define DEMOD_2400X_COHERENT_H

#include <stdint.h>

// Settings (each can be overridden at build time, e.g. make CPPFLAGS=-DCOHERENT_STATS=1)
#ifndef COHERENT_GATE
#define COHERENT_GATE   96u     // minimum magnitude quality of the first 56 bits to try
#endif
// Second gate, on things already known when the magnitude bits fail (coherentGate()):
//   4 * quality + 3 * preamble metric (capped) - 2 * how much better an earlier candidate
//   that overlaps this one was (-80..40, in units of quality + metric / 3)
// against a threshold that depends on the DF. Candidates overlapping a better one are mostly
// data bits of that frame that look like a preamble. Fitted by logistic regression to a busy
// RTL-SDR capture, where 98% of attempts rescued nothing, and rounded.
// COHERENT_GATE_SCORE 0: only COHERENT_GATE, as in the original.
#ifndef COHERENT_GATE_SCORE
#define COHERENT_GATE_SCORE   650   // DF 0, 4, 5, 11, 17, 20, 21
#endif
#define COHERENT_GATE_RARE    260   // added for DF 16 and 18
#define COHERENT_GATE_FIXABLE 280   // added for other DFs one bit from one that is decoded
#define COHERENT_GATE_OTHER   520   // added for any other DF
#define COHERENT_METRIC_CAP 192u
#define COHERENT_OVERLAP    768     // 12 MHz samples: preamble and 56 bits
#ifndef COHERENT_RHO2
#define COHERENT_RHO2   614     // minimum carrier coherence, in 1/1024 (0.6)
#endif
#ifndef COHERENT_MIX
#define COHERENT_MIX    0       // 1: if the coherent frame fails, also try it with each half from the magnitude bits
#endif
#ifndef COHERENT_STATS
#define COHERENT_STATS  0       // 1: print statistics at exit
#endif
#ifndef COHERENT_DIAG
#define COHERENT_DIAG   0       // 1: also decode accepted frames, to count bit errors
#endif
#ifndef COHERENT_DUMP
#define COHERENT_DUMP   0       // 1: with COHERENT_DIAG, one line per frame (frequency, errors)
#endif
#ifndef COHERENT_SAMPLES
#define COHERENT_SAMPLES      NULL    // file name for the chip-sample dump, e.g. "chips.bin"
#endif
#ifndef COHERENT_SAMPLES_GATE
#define COHERENT_SAMPLES_GATE 257u    // also dump failed candidates of at least this quality (257: none)
#endif

// Coherent decode of the frame whose preamble starts at 12 MHz position 'pos'
// (the position the magnitude decoder chose). iq: 12-bit I/Q pairs, iq_len
// samples. out: 14 bytes; q1, q2: quality of the two 56-bit halves (0..256);
// rho2, rho2b: carrier coherence of each half in 1/1024 (~1024 for a stable
// carrier); below COHERENT_RHO2 (first half) the bits aren't sliced.
// The second half is only decoded if the DF in the first is in the set long_dfs (bit
// 1<<N is DF N); otherwise its bytes, q2 and rho2b are 0.
// Returns 0, or -1 if the frame runs past iq_len.
int coherentDecode(const int16_t *iq, unsigned iq_len, int pos,
                   uint32_t long_dfs, uint8_t *out, unsigned *q1, unsigned *q2, unsigned *rho2, unsigned *rho2b);

// Complex filter outputs (int32 I, Q, before rounding) at the chip centres
// pos + 6k, k = 0 .. nchips-1: 16 preamble chips then 2 per data bit.
// Returns 0, or -1 if they run past iq_len.
#define COHERENT_CHIPS (16 + 2 * 112)
int coherentChips(const int16_t *iq, unsigned iq_len, int pos, int32_t (*chips)[2], int nchips);

#endif
