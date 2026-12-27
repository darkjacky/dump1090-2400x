#!/bin/bash
# Installs the package in a clean container and checks that it runs
#   test-deb.sh <package>
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive
apt-get update -q
apt-get install -qy "$1"
dpkg -s dump1090-fa | grep -E '^(Version|Architecture|Status|Depends)'
test -s /usr/share/skyaware/html/index.html
if ldd /usr/bin/dump1090-fa /usr/bin/view1090-fa | grep 'not found'; then exit 1; fi
ldconfig -p | grep libairspy.so.0

# Decode a second of silence, once for each kind of receiver
head -c 4800000 /dev/zero | tr '\0' '\177' > /tmp/rtl.uc8
head -c 24000000 /dev/zero | tr '\0' '\010' > /tmp/airspy.bin
dump1090-fa --version | head -1
dump1090-fa --ifile /tmp/rtl.uc8 --iformat UC8 --fix --stats | grep 'samples processed'
dump1090-fa --ifile /tmp/airspy.bin --iformat AIRSPY --fix --stats | grep 'samples processed'
