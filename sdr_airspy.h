// Part of dump1090, a Mode S message decoder for RTLSDR devices.
//
// sdr_airspy.h: Airspy support (header)
//
// This file is free software: you may copy, redistribute and/or modify it
// under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 2 of the License, or (at your
// option) any later version.

#ifndef SDR_AIRSPY_H
#define SDR_AIRSPY_H

#define AIRSPY_BUF_SAMPLES 32768        // I/Q pairs per FIFO buffer: 14 ms

void airspyInitConfig();
void airspyShowHelp();
bool airspyHandleOption(int argc, char **argv, int *jptr);
bool airspyPresent();                   // is the device there? Doesn't print anything
bool airspyOpen();
void airspyRun();
void airspyStop();
void airspyClose();
int airspyGetGain();
double airspyGetGainDb(int step);       // the step itself: Airspy's gain settings aren't in dB
int airspySetGain(int step);

// Main thread:
void airspyDecoder(struct decoder_settings *d);         // change these to the settings for an Airspy
void airspyBeginBuffer(struct mag_buf *buf);            // before a buffer is demodulated
bool airspyCheckMessage(const struct modesMessage *mm, bool own);  // for all radios' messages. False if it's not to be used
double airspyNoise();                                   // dBFS

#endif
