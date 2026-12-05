#!/bin/sh
# Phase 6 self-test: the lock-step bridge (bridge/) against a fake sbc-emu client over TCP.
# Codec tests against the ENCOS manual's values, the wire format, a standing robot on
# the 25-DoF MuJoCo model (released from the gantry, 10 s), and byte-identical reruns.
#
#   sh scripts/run-bridge-selftest.sh [pytest args]
#
# Needs uv and the sim model with meshes: MESHES=1 sh scripts/fetch-asimov-1.sh
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
model=$here/external/asimov-1/sim-model/asimov_1_25dof
if [ ! -f "$model/meshes/pelvis_link.STL" ]; then
    echo "missing $model/meshes: run MESHES=1 sh scripts/fetch-asimov-1.sh" >&2
    exit 1
fi
UV=${UV:-$(command -v uv || echo /opt/homebrew/bin/uv)}
cd "$here"
"$UV" run --quiet --project bridge python -m bridge --print-map
cd bridge
exec "$UV" run --quiet pytest -q "$@"
