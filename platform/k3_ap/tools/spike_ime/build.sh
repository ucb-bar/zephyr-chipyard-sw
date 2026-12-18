#!/bin/bash
# Build libspike_ime.so against a Spike install (headers in $SPIKE/include).
#   build.sh [spike-install-prefix=/scratch/dima/spike_timing/install] [out-dir=.]
set -euo pipefail
SPIKE=${1:-/scratch/dima/spike_timing/install}; OUT=${2:-$(dirname "$0")}
g++ -std=c++17 -O2 -shared -fPIC -I"$SPIKE/include" -o "$OUT/libspike_ime.so" "$(dirname "$0")/spike_ime.cc"
echo "built $OUT/libspike_ime.so"
