# RTL-SDR driver

librtlsdr 2.0.3 (<https://gitea.osmocom.org/sdr/rtl-sdr>), by the authors in `AUTHORS`, under the GNU General Public
License version 2 or later (`COPYING`). Only the library, with these changes (December 2026):

- `tuner_r82xx.c`: the loop-through output of the R820T/R828D is really turned off. The value that was written didn't
  reach the bit that does it.
- `tuner_r82xx.c`: the gain of the VGA, after the LNA and mixer, can be set, with `rtlsdr_set_tuner_if_gain()`. It was fixed.
- `librtlsdr.c`: after a USB error, that transfer is used again. Before, each error left one less for the rest of the
  time. Transfers that are still in flight are no longer freed when the device is lost.

dump1090 is built with this version. `make RTLSDR_BUNDLED=no` uses the installed librtlsdr instead, as does setting
`RTLSDR_PREFIX`.
