#!/bin/bash
# Installs the package in a clean container and checks that it runs
#   test-deb.sh <package>
set -euo pipefail
trap 'echo "::error::line $LINENO failed: $BASH_COMMAND"' ERR      # shown on the page of the run
export DEBIAN_FRONTEND=noninteractive
apt-get update -q
apt-get install -qy "$1"
dpkg -s dump1090-fa | grep -E '^(Version|Architecture|Status|Depends)'
test -s /usr/share/skyaware/html/index.html
if ldd /usr/bin/dump1090-fa /usr/bin/view1090-fa | grep 'not found'; then exit 1; fi
ldconfig -p | grep libairspy.so.0

# Decode a second of silence, once for each kind of receiver. At the end of a file, dump1090 exits with 1
head -c 4800000 /dev/zero | tr '\0' '\177' > /tmp/rtl.uc8
head -c 24000000 /dev/zero | tr '\0' '\010' > /tmp/airspy.bin
dump1090-fa --version | tee /tmp/version
grep ENABLE_AIRSPY /tmp/version
decode() {
    dump1090-fa --fix --stats "$@" > /tmp/out 2>&1 || true
    grep '2400000 samples processed' /tmp/out
}
decode --ifile /tmp/rtl.uc8 --iformat UC8
decode --ifile /tmp/airspy.bin --iformat AIRSPY
