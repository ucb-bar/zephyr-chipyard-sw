#!/bin/bash
# Build libspike_ime.so against a Spike install (headers in $SPIKE/include).
#   build.sh [spike-install-prefix=$SPIKE_PREFIX or /usr/local] [out-dir=.]
set -euo pipefail
SPIKE=${1:-${SPIKE_PREFIX:-/usr/local}}; OUT=${2:-$(dirname "$0")}
g++ -std=c++17 -O2 -shared -fPIC -I"$SPIKE/include" -o "$OUT/libspike_ime.so" "$(dirname "$0")/spike_ime.cc"
echo "built $OUT/libspike_ime.so"
