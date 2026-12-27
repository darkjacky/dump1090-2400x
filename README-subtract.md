# Subtract decoded messages, then search again

Each decoded message is rebuilt as a signal (its bits, with the amplitude, phase, frequency and pulse shape
fitted to the samples) and subtracted from the I/Q. Messages that were under it can then be decoded. After that,
ADS-B messages that were partly hit can be [filled in](#filling-in-bits-that-were-hit).

This is off by default. Turn it on with `--subtract`, for example in `/etc/default/dump1090-fa`:

    EXTRA_OPTIONS="--subtract"

It gives about 10 to 17% more messages where the air is busy, from the same aircraft, and uses 10% of a
Raspberry Pi 4 core more for an Airspy, or 14% for an Airspy and an RTL-SDR together. Where few messages
overlap there is little to gain. It needs the DEMOD_2400X demodulator, and error correction (on by default) to
fill in bits. Messages of the second search come out up to a few ms later than the others; their timestamps
are not affected.

## Credits

The idea is not ours. For ADS-B it was published by:

> S. Yu, L. Chen, S. Li and L. Li, "Separation of Space-Based ADS-B Signals with Single Channel for Small
> Satellite", 2018 IEEE 3rd International Conference on Signal and Image Processing (ICSIP), Shenzhen, 2018

Their "reconstruction and cancellation" demodulates the stronger signal and subtracts it to get at the weaker one.
We found it through the overview in:

> Z. Liu, S. Tang, Y. Cao, S. Zhao, L. Liao and G. Zhang, "An Overlapping-Signal Separation Algorithm Based on a
> Self-Attention Neural Network for Space-Based ADS-B", Sensors 2026, 26(4), 1351, https://doi.org/10.3390/s26041351

We only know the 2018 paper from how others describe it, not its full text. This code was written from that idea,
not from theirs, and the results below are ours. In general the technique is called successive interference
cancellation.

## How it works

1. The normal search, but the expensive attempts at weak messages (coherent decoding, repairing bits) wait
2. Those that no decoded message overlaps are done now
3. Decoded messages with something in their empty half-bits are subtracted, the strongest first
4. Only what changed is upsampled again, and only messages that reach into it are searched for, now with the
   expensive attempts

`timing_corr`, `weakest_bits` and `subtract_frame` are starch functions, so `starch-benchmark` can time them and
a wisdom file can choose between their versions. The default wisdom files have no entries for them: then the NEON
versions come first, which were the fastest on a Raspberry Pi 4.

## Results

"Wrong" is the share of altitudes and squawks that disagree with the aircraft's other messages. The control
subtracts 100 us too late (`CPPFLAGS=-DSUBTRACT_OFFSET=1310`), which should find nothing. The method was developed
on Airspy A; the other two were only used to check it.

| | Airspy A, 40 s | Airspy B, 40 s | RTL-SDR, 40 s |
|---|---|---|---|
| Messages before | 101,757 | 103,976 | 89,732 |
| New | +14.7% | +14.8% | +9.8% |
| New ADS-B (DF17) | +16.0% | +16.7% | +11.4% |
| Wrong, before / new | 0.06% / 0.20% | 0.06% / 0.12% | 0.09% / 0.30% |
| Control | +0.9% | +0.9% | +0.6% |

9,998 known messages of 7 strengths, hidden in 30 s of a recording: 44% decoded before, 51% now.
No new aircraft: the gain is more messages from the same ones.

CPU on a Raspberry Pi 4, for 20 s of the Airspy at 2.4 MS/s: 5.45 s before, 7.19 s with `--subtract`, so 8.7% of
one core more. Both include 0.8 s for tables when starting. The first version, which searched everything again,
took 3.3 times the CPU on a PC, and found 2% more.

Live on that Raspberry Pi 4, with an RTL-SDR and an Airspy together and Mode A/C on: 3,460 messages/s in the minute
before (duplicates between the radios not counted), 3,850-3,980 in the five minutes after, with as many aircraft
(221, then 218-226). CPU of the whole program: 53.5% of a core before, 65-67% after.

`starch-benchmark` on the Pi, 112-bit messages, ns per call:

| | NEON | C, compiled for NEON | C |
|---|---|---|---|
| `timing_corr` | 282 | 616 | 616 |
| `weakest_bits` | 833 | 1759 | 1759 |
| `subtract_frame` | - | 8964 | 14940 |

## Filling in bits that were hit

The last attempt at an ADS-B message (DF17), on with `--subtract`. A bit that another signal hit is treated as unknown
instead of wrong, and the CRC is solved for the unknown bits. The idea is from:

> F. Ercan, K. Galligan, D. Starobinski, M. Medard, K. R. Duffy and R. T. Yazicigil, "GRAND-EDGE: A Universal,
> Jamming-resilient Algorithm with Error-and-Erasure Decoding", 2023, https://arxiv.org/abs/2301.09778

`fillBits()` takes 14 bits as unknown: those with power in both halves, then the least certain ones. One of the next 8
may be wrong too. Each unknown bit costs one bit of error detection, so there are two more rules:

1. The address must be known
2. The rest must fit what that aircraft sent just before in an undamaged message (`fitsAircraft()`): position and
   altitude where its speed and vertical rate put it, speed close to the last one, callsign and status the same.
   With nothing to compare, the message is dropped

Extra messages, compared with subtraction alone. The control solves for a wrong CRC, so all it finds is accidents
(`CPPFLAGS=-DFILL_CONTROL=1`). The settings were chosen on the first three; the others were used
for the choice of 14 bits:

| | Messages | New ADS-B | Control: accidents |
|---|---|---|---|
| Airspy A, 40 s | 117,503 -> 118,751 | +6.6% | 1 |
| Airspy B, 40 s | 120,187 -> 121,497 | +6.9% | 1 |
| RTL-SDR, 40 s | 98,887 -> 100,481 | +10.0% | 2 |
| Airspy, another time, 20 s | 39,769 -> 40,091 | +4.5% | 0 |
| Airspy C, 20 s | 58,832 -> 59,390 | +5.9% | 0 |
| RTL-SDR, another, 40 s | 99,550 -> 101,082 | +9.7% | 0 |

4 accidents next to 6,298 finds: about 1 in 1,600 may be wrong, and then only by as much as the rules allow. Compared
with the clean messages before and after them, 5 of 4,977 were off (0.10%), which is no more than for messages that
needed no filling (0.09-0.72%). With 18 bits there were 23% more finds, but 35 accidents.

CPU on the Raspberry Pi 4: 7.29 s without filling and 7.55 s with it for 20 s of the Airspy, so 1.3% of one core.

Tried and left out: comparing the signal level with the aircraft's last clean message. Accidents mostly are messages
from that aircraft, with the same level: 88% of the good ones and 89% of the refused accidents were within 6 dB. For
the repairs that were already there, a limit of 10 dB would drop 18% of the wrong ones (7 of 39), but also 1.9% of
the good ones (about 590 of 31,073).

## Files

* `demod_2400x.c`: `subtractAndSearch()`; `dsp/impl/subtract2400x.generic.c` and `dsp/impl/repair2400x.*.c`: the functions
* `--airspy-file`: decodes `--ifile` with the settings of an Airspy
* `experiments/subtract/subtract.c` and `remove.h`: the first version as a separate program; also converts a
  recording to 2.4 MS/s
* `experiments/subtract/compare.py`: what was gained, and whether it agrees with the aircraft's other messages

The new functions are in `dsp/starchgen.py`, but `dsp/generated` was extended by a script instead of by running
it, which needs the starch submodule and Mako. `starch-benchmark -V` checks that the versions agree.

Used live on one Raspberry Pi 4 (64-bit) so far. The CPU use on 32-bit ARM has not been measured.
