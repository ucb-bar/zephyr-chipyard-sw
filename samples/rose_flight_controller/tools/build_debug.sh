#!/usr/bin/env bash
# Alias for the 'viz' preset (visualize-only, motors OFF, continuous -- for tethered state_viz).
exec "$(dirname "$0")/build.sh" viz
