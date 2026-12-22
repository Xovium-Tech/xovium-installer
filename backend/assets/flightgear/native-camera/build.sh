#!/usr/bin/env bash
# Build the GT aircraft-relative camera extension in a private FlightGear tree.
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cache=$1
work=$2
jobs=$3
mkdir -p "$work"
for project in flightgear simgear; do
    if [[ ! -d "$work/$project-version-2020.3.18" ]]; then
        staging=$(mktemp -d "$work/unpack.XXXXXX")
        tar -xzf "$cache/$project-2020.3.18.tar.gz" -C "$staging"
        mv "$staging/$project-version-2020.3.18" "$work/"
        rmdir "$staging"
    fi
done
python3 -B "$here/apply-source-patch.py" "$work/flightgear-version-2020.3.18" "$work/simgear-version-2020.3.18"
cmake -G Ninja -S "$work/simgear-version-2020.3.18" -B "$work/sg-build" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$work/sg-install" \
    -DENABLE_TESTS=OFF -DENABLE_PKGUTIL=OFF -DUSE_AEONWAVE=OFF
cmake --build "$work/sg-build" --parallel "$jobs"
cmake --install "$work/sg-build"
cmake -G Ninja -S "$work/flightgear-version-2020.3.18" -B "$work/fg-build" \
    -DCMAKE_BUILD_TYPE=Release -DFG_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$work/runtime" \
    -DCMAKE_SKIP_RPATH=ON -DCMAKE_PREFIX_PATH="$work/sg-install" \
    -DENABLE_QT=OFF -DENABLE_COMPOSITOR=OFF -DENABLE_SWIFT=OFF -DUSE_DBUS=OFF -DENABLE_FGCOM=OFF \
    -DENABLE_IAX=OFF -DWITH_FGPANEL=OFF -DSYSTEM_SQLITE=ON
cmake --build "$work/fg-build" --target fgfs --parallel "$jobs"
