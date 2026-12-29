# Airspy support, and several receivers at once

This version of dump1090 can use an Airspy Mini or R2 directly, without airspy_adsb, and it can use
an Airspy and another receiver, such as an RTL-SDR stick, at the same time in one process.

![Message rate on the web page: the total, and below it rtlsdr, airspy and mlat](images/message-rates.png)

* [Quick start](#quick-start)
* [Compiling](#compiling)
* [Settings](#settings)
* [Gain](#gain)
* [Frequency error (ppm)](#frequency-error-ppm)
* [MLAT](#mlat)
* [Message rates](#message-rates)
* [If a receiver fails](#if-a-receiver-fails)
* [CPU usage](#cpu-usage)
* [How it works](#how-it-works)

## Quick start

For a system that already runs dump1090-fa as a service:

1. Install the Airspy library: `sudo apt install libairspy0`
2. Give every user access to the Airspy, as dump1090-fa doesn't run as root:

       sudo cp debian/60-airspy.rules /etc/udev/rules.d/
       sudo udevadm control --reload
       sudo udevadm trigger --action=change --attr-match=idVendor=1d50

3. Only one program can use an Airspy. If airspy_adsb is installed, stop it for good:
   `sudo systemctl disable --now airspy_adsb`
4. In `/etc/default/dump1090-fa`, set `RECEIVER=rtlsdr,airspy` (or `RECEIVER=airspy` for only an Airspy).
5. Install this dump1090 (see [Compiling](#compiling)), then `sudo systemctl restart dump1090-fa`

`journalctl -u dump1090-fa` then shows both devices with their serial numbers.

By hand it is:

    dump1090 --device-type rtlsdr,airspy ...

**The order matters**: the first receiver in the list is the main one. It provides the timestamps for
MLAT, and only it does adaptive gain. With an RTL-SDR and an Airspy, use `rtlsdr,airspy`.
You can use one device of each type.

## Compiling

Airspy support needs nothing extra to compile, but has to be turned on with `AIRSPY=yes`. The packages
have it. dump1090 doesn't link to
libairspy but loads it when it starts the Airspy, so only the system that runs it needs the library
(`libairspy0` on Debian and Raspberry Pi OS). Without it everything else works, and the Airspy has the
status "error".

For an RTL-SDR and an Airspy, on Debian or Raspberry Pi OS:

    sudo apt install build-essential pkg-config librtlsdr-dev libusb-1.0-0-dev libncurses-dev libairspy0
    make AIRSPY=yes

`make` starts with a list of what it will support; `make showconfig` shows only that. It should include
`Airspy support: yes` and `RTLSDR support: yes`. RTL-SDR support is only included if `librtlsdr-dev`
and `pkg-config` are installed.

| Command | Result |
|---|---|
| `make` | the receivers whose libraries are found, no Airspy |
| `make AIRSPY=yes` | the same, and Airspy |
| `make AIRSPY=yes RTLSDR=no` | Airspy without RTL-SDR; `librtlsdr-dev` isn't needed |

Airspy needs the DEMOD_2400X demodulator. That is on by default, and can't be combined with
`--no-demod2400x`.

To use the result on a system with a dump1090-fa package, see
[Installing over a dump1090-fa package](README-demod2400x.md#installing-over-a-dump1090-fa-package).
That doesn't replace the web page: for the rate of each receiver, also copy `public_html` to
`/usr/share/skyaware/html`. Make a copy of that folder first, and keep your own `config.js` if you
changed it.

## Settings

| Option | Default | Meaning |
|---|---|---|
| `--device-type <list>` | `rtlsdr` | receivers to use, separated by commas, main one first |
| `--airspy-serial <hex>` | first one found | which Airspy, if there are several |
| `--airspy-gain <0..21>` | `auto` | fixed gain, or `auto` |
| `--airspy-adaptive <mode>` | `both` | automatic gain that starts at the `--airspy-gain` before it: `range`, `burst`, `both` or `none` |
| `--airspy-range-target <dB>` | `28` | for `range`: how far the noise has to be below full scale |
| `--airspy-gain-range <min>:<max>` | `0:21` | limits for the automatic gain |
| `--airspy-fix <0\|1\|2>` | `2` | error correction: none, single bits, or as many as is safe |
| `--airspy-effort <1..60>` | `60` | how weak the messages are that it tries to decode; lower uses less CPU |
| `--airspy-rate <12\|20\|24>` | `12` | ADC sample rate in MS/s; an Airspy Mini officially has only 12 |
| `--airspy-packing` | off | less USB traffic, for a little CPU time |
| `--airspy-bias-tee` | off | power for an amplifier, through the antenna cable |
| `--rtlsdr-vga-gain <dB>` | `0.5` | RTL-SDR: gain of the tuner's VGA, on top of `--gain`; [who needs another value](README.adaptive-gain.md#vga-gain-of-an-rtl-sdr) |
| `--no-dedup` | off | count a message again for every receiver that got it |

The usual options such as `--device-index`, `--gain`, `--ppm` and `--adaptive-range` are for the other
receiver, not for the Airspy. `--freq` is for all of them.

In `/etc/default/dump1090-fa`, any of these can go in `EXTRA_OPTIONS`, for example:

    RECEIVER=rtlsdr,airspy
    EXTRA_OPTIONS="--airspy-gain-range 5:18"

### One value for each receiver

With this version's `start-dump1090-fa` (the packages have it), the receiver settings in that file can be
lists, in the order of `RECEIVER`:

    RECEIVER=rtlsdr,airspy
    RECEIVER_SERIAL=00001000,26A464DC01234567
    RECEIVER_GAIN=8.7,11
    ADAPTIVE_DYNAMIC_RANGE=yes,no
    ADAPTIVE_BURST=no,yes
    ADAPTIVE_DYNAMIC_RANGE_TARGET=34.5,
    ADAPTIVE_MIN_GAIN=0,0
    ADAPTIVE_MAX_GAIN=48,21

A receiver without a value uses its default, so with single values everything is for the first receiver.
For an Airspy they mean:

| Setting | For an Airspy | Default |
|---|---|---|
| `RECEIVER_SERIAL` | serial number (hex), as shown in the log | the first one found |
| `RECEIVER_GAIN` | gain, 0-21 and not dB: the first one if it's automatic | 13 |
| `ADAPTIVE_DYNAMIC_RANGE` | automatic gain from the noise level | yes |
| `ADAPTIVE_DYNAMIC_RANGE_TARGET` | how far the noise has to be below full scale, in dB | 28 |
| `ADAPTIVE_BURST` | automatic gain from loud messages | yes |
| `ADAPTIVE_MIN_GAIN`, `ADAPTIVE_MAX_GAIN` | limits, 0-21; higher values count as 21 | 0 and 21 |

`no` for both adaptive settings makes the gain fixed. Values that an Airspy can't use are reported in the log,
and its default is used. `AIRSPY_BIAS_TEE=yes` is a separate setting. An older `start-dump1090-fa` doesn't
know lists: it would turn off the adaptive gain of the first receiver, because `yes,no` isn't `yes`.

## Gain

**Both receivers have automatic gain, but separately.** They measure different things, at different
times, and changing the gain of one has no effect on the other.

| | RTL-SDR | Airspy |
|---|---|---|
| Turned on by | `--adaptive-range` and/or `--adaptive-burst` (`ADAPTIVE_...` settings) | on unless `--airspy-gain` has a number, or `--airspy-adaptive` |
| Decides from | the noise level, compared with the wanted dynamic range | strength of the decoded messages, and the noise level |
| How often | searches at the start, and again after `--adaptive-range-rescan-delay` seconds | looks at the last 10 seconds, all the time |
| Changes by | steps of the tuner, trying several during a search | one step of 0-21, no search |
| Limits | `--adaptive-min-gain`, `--adaptive-max-gain`, in dB | `--airspy-gain-range`, in steps |
| Fixed gain | `--gain <dB>` without the adaptive options | `--airspy-gain <0..21>` |

The RTL-SDR's search is dump1090-fa's own, see [README.adaptive-gain.md](README.adaptive-gain.md). It
only works for the main receiver: with `airspy,rtlsdr` the RTL-SDR stays at `--gain`.

The Airspy's gain settings are the 22 steps of libairspy's "linearity" mode, not dB. It starts at 13.
Every 10 seconds:

* **one step down** if more than 2% of the messages are stronger than -3 dBFS (at least 50 messages are
  needed to judge that), or if the noise is above -28 dBFS
* **one step up** if fewer than 1% are stronger than -8 dBFS and the noise is below -33 dBFS. With fewer
  than 50 messages the noise has to be below -45 dBFS
* with `--airspy-adaptive range`, it only looks at the noise. The two levels are the range target and 5 dB more
* with `--airspy-adaptive burst`, it only looks at the messages, and doesn't go above the gain it started with
* after a step down, no step up for 5 minutes. That time doubles with every step down, up to an hour,
  so it settles instead of going back and forth

Every change is logged:

    airspy: gain 12 (noise -36.3 dBFS, 2.2% of 28203 messages above -3 dBFS)

After a receiver was unplugged, it continues with the gain it had.

## Frequency error (ppm)

An RTL-SDR has `--ppm <correction>`. **An Airspy has no ppm setting, and doesn't need one**: libairspy
has no such function, and dump1090 doesn't correct the error in another way.

It doesn't matter for ADS-B because the signals are wide, and transponders themselves are allowed to
be 1 MHz off (917 ppm). An error in the receiver is small next to that: 10 ppm is 11 kHz. This is
what happens with a recording from each receiver that was shifted in frequency:

| Error | Shift | RTL-SDR, 20 s | Airspy Mini, 10 s |
|---|---|---|---|
| -100 ppm | -109 kHz | 21,323 messages (-1.1%) | 16,669 (-2.6%) |
| -50 ppm | -55 kHz | 21,629 (+0.3%) | 17,163 (+0.3%) |
| as recorded | 0 | 21,560 | 17,112 |
| +50 ppm | +55 kHz | 21,720 (+0.7%) | 17,306 (+1.1%) |
| +100 ppm | +109 kHz | 21,231 (-1.5%) | 17,351 (+1.4%) |

The same crystal also sets the sample rate, but over the 120 µs of a message 100 ppm is only 12 ns, and
a sample takes 417 ns.

For MLAT the clock has to be *steady*, not exact: the server works out how fast it runs. The RTL-SDR in
the example below runs 29 ppm off without any correction, and is synchronized with over 600 receivers.
So `--ppm` is rarely useful for an RTL-SDR either. If you do want to tune an Airspy that is used on
its own a little differently, use `--freq`: 10 ppm higher is `--freq 1090010900`.

## MLAT

MLAT works as with a single receiver. It compares when a message arrived at several places, for which
all timestamps have to come from one clock. An RTL-SDR and an Airspy each have a clock of their own, so:

* messages from the **main receiver** (the first in the list) have timestamps, and MLAT uses those
* messages from the **other receiver** have timestamp 0 in the Beast and AVR outputs. MLAT clients skip
  them, while they do count for everything else: the map, tracks and feeders

This means that MLAT gets no benefit from the second receiver, nor any harm.

Checked on a Raspberry Pi 4 with an RTL-SDR as the main receiver and an Airspy Mini:

| | RTL-SDR in dump1090, airspy_adsb feeding it | Both in dump1090 |
|---|---|---|
| FlightAware | synchronized | synchronized with 652 receivers |
| ADS-B Exchange, peers | 84-97 | 89 |
| ADS-B Exchange, outliers | 0-0.5% | 0.3% |

After every restart, FlightAware's client can report "clock unstable" for some minutes. That is not new.

## Message rates

If there is more than one source, or a problem with one, the web page lists them below the total:

| Row | What it counts |
|---|---|
| ADS-B Message Rate | everything together, with a message that several receivers got counted once |
| rtlsdr, airspy, ... | what that receiver decodes, including messages the others also got |
| beast | messages from other receivers over the network, in Beast or AVR format |
| mlat | results that MLAT clients such as those of FlightAware and ADS-B Exchange send back |

"beast" and "mlat" appear when there have been any, and say "disconnected" when their connection is
gone. A receiver that doesn't work has a red "error", with the reason as its tooltip.

With `--modeac`, all receivers decode Mode A/C replies and those are part of these numbers. The feeders only
get those of the main receiver, because the replies don't say which aircraft they are from.

The total is less than the sum of the rows, since both receivers get most messages. Copies count as one
within 250 ms (`dedup.c`). That is only about the counters: all copies are still tracked and forwarded.
`--no-dedup` counts them all, like dump1090-fa does.

The same numbers are in `aircraft.json` and `stats.json`, see [README-json.md](README-json.md).

## If a receiver fails

dump1090 keeps running with the other one, or with none. A receiver that stops, sends nothing for 10
seconds (Airspy: 5) or isn't there at the start has the status "error", and is tried again every 5
seconds, less often if it keeps failing. Plug it in again and it continues. This is for RTL-SDR and
Airspy; other types have the status "error" until dump1090 is restarted, or end dump1090 as before if
they are the only receiver.

If a driver doesn't react at all and no other receiver works, dump1090 does exit, as only a new process
can help then; systemd starts it again.

After reconnecting, the timestamps jump ahead by an hour. MLAT clients then notice that the clock has
changed, and synchronize again.

| Problem | Likely reason |
|---|---|
| airspy: "can't open the device" | no access (step 2 of the quick start), or airspy_adsb still uses it (step 3) |
| airspy: "device not found" | not plugged in, or a wrong `--airspy-serial` |
| no rows below the total | only one source, or the web page is still the old one: reload it with Ctrl+F5 |

## CPU usage

Raspberry Pi 4, live with a FlightAware Pro Stick Plus (RTL-SDR) and an Airspy Mini at 12 MS/s, about 200
aircraft, `--modeac` and adaptive gain, 64-bit. 100% is one of the four cores:

| | CPU | Messages/s, without duplicates |
|---|---|---|
| Before: dump1090 with the RTL-SDR | 23% | |
| Before: airspy_adsb with the Airspy | 112% | |
| **Before, together** | **135%** | 3399 |
| One dump1090 with both, first version | 60% | 3469 |
| **Now** | **52%** | 3443 |

"Before" was measured over 40 seconds, with airspy_adsb's options `-f 2 -e 60 -C 65 -w 5 -E 60 -P 5`, the first version over 18 minutes for the CPU and one minute for the messages, right after each other, and "now" over one minute, later that day. The
small differences in messages can be the traffic: the last two give identical output for the same recording. No samples were lost, and it used 23 MB of memory.

If it is too much for a slower system, lower `--airspy-effort` first.

## How it works

* Every receiver has a thread and a queue of its own. The main thread demodulates the samples of all of
  them (DEMOD_2400X, with its own settings and state for each) and does the rest as before, so tracking
  and outputs have the messages of all receivers together.
* The Airspy sends real samples at 12 MS/s, which `airspy.c` converts to the 2.4 MS/s I/Q that the
  demodulator needs. Its messages are only used for aircraft that recently sent a few messages without
  errors (to any receiver), because it repairs more damaged messages.
* The signal level shown for an aircraft is from the main receiver, as long as that hears the aircraft.
