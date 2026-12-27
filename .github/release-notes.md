dump1090-fa with the DEMOD_2400X demodulator, Airspy support and several receivers at once.

| File ends in | For |
|---|---|
| `bookworm_...` | Debian 12 and Raspberry Pi OS (Legacy) |
| `trixie_...` | Debian 13 and Raspberry Pi OS |
| `..._arm64.deb` | 64-bit Raspberry Pi OS: Pi 3, 4, 5, Zero 2 W |
| `..._armhf.deb` | 32-bit Raspberry Pi OS: Pi 2, 3, 4, 5, Zero 2 W (not Pi 1 and Zero) |
| `..._amd64.deb` | PCs with an Intel or AMD processor |

`. /etc/os-release; echo $VERSION_CODENAME; dpkg --print-architecture` shows which one you need. Install it with
`sudo apt install ./dump1090-fa_....deb`. [More about the packages](https://github.com/darkjacky/dump1090-airspy-demod2400x#packages)
