#!/bin/sh
# Rebuild the Raspberry Pi vc4 IPA of libcamera with SC230AI support and
# install it over the packaged one (original kept as .orig).
# Usage: sh build_ipa.sh  (needs sudo for the install step)
# Re-run after any apt upgrade of libcamera-ipa.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
VER=$(dpkg-query -W -f='${Version}' libcamera-ipa | sed 's/-[0-9]*$//')   # e.g. 0.8.0+rpt20261104
SRC=$HOME/libcamera
sudo apt-get install -y git meson ninja-build pkg-config cmake libyaml-dev \
    python3-yaml python3-ply python3-jinja2 libgnutls28-dev libdw-dev \
    libudev-dev libboost-dev >/dev/null
[ -d "$SRC" ] || git clone --depth 1 --branch "v$VER" \
    https://github.com/raspberrypi/libcamera.git "$SRC"
cd "$SRC"
H=src/ipa/rpi/cam_helper
cp "$HERE/cam_helper_sc230ai.cpp" $H/
grep -q sc230ai $H/meson.build || \
    sed -i "s/    'cam_helper_ov5647.cpp',/&\n    'cam_helper_sc230ai.cpp',/" $H/meson.build
[ -d build ] || meson setup build --buildtype=release \
    -Dpipelines=rpi/vc4 -Dipas=rpi/vc4 -Dv4l2=false -Dcam=disabled \
    -Dqcam=disabled -Dgstreamer=disabled -Dtest=false \
    -Dlc-compliance=disabled -Dpycamera=disabled -Ddocumentation=disabled
ninja -C build src/ipa/rpi/vc4/ipa_rpi_vc4.so
IPA=$(dirname "$(dpkg -L libcamera-ipa | grep 'ipa_rpi_vc4.so$')")
[ -f "$IPA/ipa_rpi_vc4.so.orig" ] || sudo cp "$IPA/ipa_rpi_vc4.so" "$IPA/ipa_rpi_vc4.so.orig"
sudo install -m 644 build/src/ipa/rpi/vc4/ipa_rpi_vc4.so "$IPA/ipa_rpi_vc4.so"
sudo install -m 644 "$HERE/sc230ai.json" /usr/share/libcamera/ipa/rpi/vc4/sc230ai.json
echo "OK: rpicam-hello --list-cameras"
