#!/usr/bin/env bash
# Build the project's Gazebo system plugins into $FPVSIM_STATE/build/plugins (Linux FS, out of
# the repo). Incremental: cheap to run when nothing changed. sim.sh calls it on every start.
set -euo pipefail
# shellcheck source=env.sh
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

BUILD=$FPVSIM_STATE/build/plugins
if [[ ! -f $BUILD/CMakeCache.txt ]]; then
    cmake -S "$FPVSIM_ROOT/plugins" -B "$BUILD" -DCMAKE_BUILD_TYPE=RelWithDebInfo
fi
cmake --build "$BUILD" -j"$(nproc)"
