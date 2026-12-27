#!/bin/bash
# Builds the Debian package. Runs as root in a clean container of the distribution, with the source
# mounted read-only on /src and the folder for the result on /out. See workflows/packages.yaml
#   build-deb.sh <version> <name of the resulting file>
set -euo pipefail
trap 'echo "::error::line $LINENO failed: $BASH_COMMAND"' ERR      # shown on the page of the run
version=$1 file=$2
export DEBIAN_FRONTEND=noninteractive

apt-get update -q
apt-get install -qy --no-install-recommends build-essential debhelper
cp -a /src /build
cd /build
apt-get build-dep -qy --no-install-recommends ./

# The version of this build on top of the changelog
{
    echo "dump1090-fa ($version) stable; urgency=medium"
    echo
    echo "  * Automated build, see https://github.com/darkjacky/dump1090-airspy-demod2400x/releases"
    echo
    echo " -- $(sed -n 's/^Maintainer: //p' debian/control)  $(date -R)"
    echo
    cat debian/changelog
} > /tmp/changelog
cp /tmp/changelog debian/changelog

# This also runs "make test"
DEB_BUILD_OPTIONS=noautodbgsym dpkg-buildpackage -b --no-sign
cp /dump1090-fa_*.deb "/out/$file"
