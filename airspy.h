// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// airspy.h: Airspy real samples to the I/Q the DEMOD_2400X demodulator uses
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

#ifndef DUMP1090_AIRSPY_H
#define DUMP1090_AIRSPY_H

#include <stdint.h>

// The Airspy's real ADC samples (0..4095), with 1090 MHz at a quarter of the ADC rate, to
// the 2.4 MS/s Q11 I/Q pairs of the DEMOD_2400X demodulator
struct airspy_state;

// rate: ADC rate in MS/s: 12 (Airspy Mini), 20 or 24. NULL if not supported
struct airspy_state *airspyInit(int rate);
void airspyFree(struct airspy_state *s);

// Most ADC samples that give no more than n outputs in the next call
unsigned airspyInputFor(const struct airspy_state *s, unsigned n);

// Convert n ADC samples; returns the number of I/Q pairs written to out. Calls continue the
// same signal; n can be anything.
unsigned airspyConvert(struct airspy_state *s, const uint16_t *in, unsigned n, int16_t *out);

// Unpack USB transfers with bit packing on: 3 words hold 8 samples. n is in samples
void airspyUnpack(const uint32_t *in, uint16_t *out, unsigned n);

#endif
