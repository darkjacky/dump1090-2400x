# dump1090-fa Debian/Raspbian packages

dump1090-fa is a ADS-B, Mode S, and Mode 3A/3C demodulator and decoder that
will receive and decode aircraft transponder messages received via
a directly connected software defined radio, or from data provided over a
network connection.

It is the successor to
[dump1090-mutability](https://github.com/mutability/dump1090) and is
maintained by [FlightAware](http://flightaware.com/).

It can provide a display of locally received aircraft data in a terminal or
via a browser map. Together with [PiAware](http://flightaware.com/adsb/piaware)
it can be used to contribute crowd-sourced flight tracking data to FlightAware.

It is designed to build as a Debian package, but should also be buildable on
many other Linux or Unix-like systems.

## Credits

* **Aircraft database** (`public_html/db`): the
  [Mictronics aircraft database](https://github.com/Mictronics/aircraft-database),
  as published on 2026-12-21 by wiedehopf in
  [tar1090-db](https://github.com/wiedehopf/tar1090-db). It is made available under the
  [Open Data Commons Attribution License (ODC-By 1.0)](https://opendatacommons.org/licenses/by/1-0/).
  Aircraft it has no type for come from FlightAware's database and historical data from
  Virtual Radar Server. Details: [tools/README.aircraft-db.md](tools/README.aircraft-db.md).
* **DEMOD_2400X demodulator**: Charles Baud,
  [CharlesBaud/dump1090](https://github.com/CharlesBaud/dump1090/tree/demod-2400x-dev).
  The changes made here are described in [README-demod2400x.md](README-demod2400x.md).
* **dump1090-fa**: [FlightAware](https://github.com/flightaware/dump1090) and the earlier
  dump1090 authors.

## Airspy, and several receivers at once (this fork)

dump1090 can use an Airspy Mini or R2 directly, alone or at the same time as another receiver:

    dump1090 --device-type rtlsdr,airspy ...

The web page shows the message rate of each. If one fails, dump1090 keeps running with the other. On a
Raspberry Pi 4, an RTL-SDR and an Airspy Mini together take 52% of one core, against 135% for dump1090
and airspy_adsb.

![Message rate on the web page: the total, and below it rtlsdr, airspy and mlat](images/message-rates.png)

**[README-multi.md](README-multi.md)** explains how to install and compile it, all settings, gain, ppm
and MLAT.

## RTL-SDR gain (this fork)

The driver for RTL-SDRs is included, and gives the tuner's last amplifier (VGA) 0.5 dB instead of 16.3 dB, so that the
first ones can have more. Adaptive gain, which is on by default, takes care of that. **With a fixed gain, raise
`RECEIVER_GAIN` by about 16 dB**, or keep the old value with `--rtlsdr-vga-gain 16.3`.
**[README.adaptive-gain.md](README.adaptive-gain.md#vga-gain-of-an-rtl-sdr)** explains who may need another value.

## More messages in busy air (this fork)

`--subtract` removes each decoded message from the signal and searches again for messages that were under it, and
fills in ADS-B messages that were partly hit. That gives about 10 to 17% more messages where the air is busy. It is
off by default, because it uses 10 to 14% of a Raspberry Pi 4 core more.
**[README-subtract.md](README-subtract.md)** has the results, and credits the papers the ideas come from.

## Packages

The [latest release](https://github.com/darkjacky/dump1090-airspy-demod2400x/releases/latest) has packages for Debian
and Raspberry Pi OS, bookworm (12) and trixie (13): 64-bit ARM (`arm64`), 32-bit ARM (`armhf`, from the
Raspberry Pi 2 on) and Intel/AMD (`amd64`). This shows which one you need:

    . /etc/os-release; echo $VERSION_CODENAME; dpkg --print-architecture

Install it with `sudo apt install ./dump1090-fa_....deb`. It replaces an installed dump1090-fa, and keeps
your settings in `/etc/default/dump1090-fa` if you answer "keep" when it asks. FlightAware's own package
would replace it again as soon as that has a newer version; `sudo apt-mark hold dump1090-fa` prevents that.

GitHub builds the packages and a new release for each push to `main` that changes more than documentation
([packages.yaml](.github/workflows/packages.yaml)).

## DEMOD_2400X demodulator (this branch)

This branch adds an alternative Mode S demodulator for 2.4 MHz SDR input
(`demod_2400x.c`, enabled with `-DDEMOD_2400X -DUSE_MAGNITUDE` in the
Makefile; the build reports version `11.2x`; `--no-demod2400x` runs the stock
demodulator instead). It upsamples the I/Q to
12 MHz with a polyphase filter, finds preambles at every 12 MHz position and
refines the arrival time for MLAT. The heavy kernels are starch functions
with generic, NEON, SSE4.2, AVX2 and AVX-512 versions, checked by
`starch-benchmark -V`. All are bit-identical, except that the ARMv8.2 version of the
upsampler (Raspberry Pi 5) may differ slightly in rounding.

On a 60 s Raspberry Pi 4 RTL-SDR capture it decodes about 32% more messages
than stock dump1090-fa (16% without its coherent second pass), mostly weak
signals from distant aircraft, for about 1.8 to 2 times the demodulation CPU
on a Pi 4 or Pi 5 and 2.8 times on a Pi 3B.

* [README-demod2400x.md](README-demod2400x.md): design and results
* [NOTES-demod2400x.md](NOTES-demod2400x.md): development notes, decisions and
  what was tried
* [AI-DISCLOSURE.md](AI-DISCLOSURE.md): use of generative AI on this branch
* [sim/](sim/): coefficient generator and test-signal tools

## Building under bullseye, buster, or stretch

```bash
$ sudo apt-get install build-essential fakeroot debhelper libusb-1.0-0-dev pkg-config libncurses5-dev libbladerf-dev libhackrf-dev liblimesuite-dev libsoapysdr-dev devscripts
$ ./prepare-build.sh bullseye    # or buster, or stretch
$ cd package-bullseye            # or buster, or stretch
$ dpkg-buildpackage -b --no-sign
```

## Building with limited dependencies

(Supported for bullseye and buster builds only)

The package supports some build profiles to allow building without all
required SDR libraries being present. This will produce a package with
limited SDR support only.

Pass `--build-profiles` to `dpkg-buildpackage` with a comma-separated list of
profiles. The list of profiles should include `custom` and zero or more of
`rtlsdr`, `airspy`, `bladerf`, `hackrf`, `limesdr`, 'soapysdr' depending on what you want:

```bash
$ dpkg-buildpackage -b --no-sign --build-profiles=custom,rtlsdr          # builds with rtlsdr support only
$ dpkg-buildpackage -b --no-sign --build-profiles=custom,rtlsdr,bladerf  # builds with rtlsdr and bladeRF support
$ dpkg-buildpackage -b --no-sign --build-profiles=custom                 # builds with _no_ SDR support (network support only)
```


## Building manually

You can probably just run "make" after installing the required dependencies.
Binaries are built in the source directory; you will need to arrange to
install them (and a method for starting them) yourself.

``make BLADERF=no`` will disable bladeRF support and remove the dependency on
libbladeRF.

``make RTLSDR=no`` will disable rtl-sdr support and remove the dependency on
libusb.

``make RTLSDR_BUNDLED=no`` will use the installed librtlsdr instead of the copy in
[librtlsdr/](librtlsdr/README.md), which has a few fixes.

``make HACKRF=no`` will disable HackRF support and remove the dependency on 
libhackrf.

``make LIMESDR=no`` will disable LimeSDR support and remove the dependency on
libLimeSuite.

``make SOAPYSDR=no`` will disable SoapySDR support and remove the dependency on
libSoapySDR.

``make AIRSPY=yes`` will enable Airspy support. It needs no library to build; to use an Airspy,
install libairspy (`libairspy0` on Debian). See [README-multi.md](README-multi.md#compiling).

## Building on OSX

Minimal testing on Mojave 10.14.6, YMMV.

```
$ brew install libusb
$ brew install libbladerf
$ brew install hackrf
$ brew install pkg-config
$ make
```

## Building on FreeBSD

Minimal testing on 12.1-RELEASE, YMMV.

```
# pkg install gmake
# pkg install pkgconf
# pkg install bladerf
# pkg install hackrf
$ gmake
```

## Generating wisdom files

dump1090-fa uses [starch](https://github.com/flightaware/starch) to build
multiple versions of the DSP code and choose the fastest supported by the
hardware at runtime. The implementations chosen can been seen by running
`dump1090-fa --version`.

The implementations used are controlled by "wisdom files", a list of
implementations to use in order of priority. For each DSP function, the first
implementation listed that's supported by the current hardware is used.
By default dump1090-fa provides compiled-in wisdom for [x86](wisdom.x86),
[ARM 32-bit](wisdom.arm), and [ARM 64-bit](wisdom.aarch64). If the defaults
are not suitable for your hardware or if you're building on a different
architecture, you may want to generate your own external wisdom file.

Ideally, to get stable results, you want to do this on an idle system
with CPU frequency scaling disabled. Running the benchmarks will take
some time (10s of minutes).

### Package installs

Run `/usr/share/dump1090-fa/generate-wisdom`. Wait.

Follow the instructions to copy the resulting wisdom file to `/etc/dump1090-fa/wisdom.local`.

Restart dump1090.

### Manual installs

Run `make wisdom.local`. Wait.

Copy the resulting `wisdom.local` file somewhere appropriate.

Update the dump1090-fa command-line options to include `--wisdom /path/to/wisdom.local`
