# Several radios in one dump1090

This version of dump1090 can use an Airspy directly, and an Airspy and another SDR, such as an
RTL-SDR stick, at the same time:

    dump1090 --device-type rtlsdr,airspy ...

or `RECEIVER=rtlsdr,airspy` in `/etc/default/dump1090-fa`. `--device-type airspy` uses only the
Airspy. One device of each type is possible. `dump1090 --help` lists the options that start with
`--airspy-`; the usual ones such as `--gain`, `--device` and `--adaptive-range` are for the other SDR.

## Installing

* The Airspy needs libairspy when dump1090 runs (Debian: `apt install libairspy0`), not to build it.
* The user that dump1090 runs as needs access to the Airspy: see `debian/60-airspy.rules`.
* Only one program can use an Airspy. If airspy_adsb feeds dump1090 now, stop and disable it.

## How it works

* Every radio has a thread and a queue of its own. The main thread demodulates the samples of all of
  them (DEMOD_2400X, with its own settings and state for each radio) and does the rest as before, so
  tracking and outputs have the messages of all radios together.
* Only the messages of the **first** radio have timestamps in the Beast and AVR outputs; for others
  the timestamp is 0. Radios have unrelated clocks, and MLAT needs one. Adaptive gain and Mode A/C
  also use only the first radio, and the signal levels shown for an aircraft are from the first radio
  as long as that hears the aircraft.
* The Airspy sends real samples at 12 MS/s, which `airspy.c` converts to the 2.4 MS/s I/Q that the
  demodulator needs. Its messages are only used for aircraft that recently sent a few messages
  without errors (to any radio), because it repairs more damaged messages.
* The Airspy's gain is adjusted automatically: down if more than 2% of the messages are near full
  scale, up if hardly any are.

## If a radio fails

dump1090 keeps running with the others, or with none. A radio that stops, sends nothing for 10
seconds (Airspy: 5) or isn't there when dump1090 starts has the status "error" and is tried again
every 5 seconds, less often if it keeps failing. This is for RTL-SDR and Airspy; other types have
the status "error" until dump1090 is restarted, or end dump1090 as before if they are the only radio.

If a driver doesn't react at all and no other radio works, dump1090 does exit, as only a new process
can help then; systemd starts it again.

After reconnecting, the timestamps jump ahead by an hour. MLAT clients then notice that the clock has
changed and synchronise again.

## Message rates

The web page lists the rate of every source below the total if there is more than one, or if there is
a problem:

    ADS-B Message Rate:   2500.0/sec
      rtlsdr:             2000.0/sec
      airspy:             2100.0/sec
      beast:               500.0/sec
      mlat:                  5.0/sec

"beast" is what other receivers send over the network, in Beast or AVR format. "mlat" is the results
that MLAT clients send back. Both only appear once there are any. A radio that doesn't work has
"error" instead of a rate, with the reason as its tooltip.

The total counts a transmission once if several sources received it within 250 ms (`dedup.c`), so it
is less than the sum. That only affects the counters: all copies are still tracked and forwarded.
`--no-dedup` counts them all.

The same numbers are in `aircraft.json` and `stats.json`, see [README-json.md](README-json.md).
