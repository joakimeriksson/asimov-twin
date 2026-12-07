#!/bin/sh
# The systems-view demo of a recorded run: build the page's data, render the fallback videos, serve it
# on 127.0.0.1.
#
#   sh viz/demo/run-demo.sh RUN_OUT [DEST] [PORT]
#       RUN_OUT: a run's output directory (RUN_OUT/run/events.ndjson, RUN_OUT/trace.csv, summary.json),
#                e.g. out/both-lockstep from scripts/run-both-lockstep.sh
#       DEST:    where the page goes (default RUN_OUT/demo); PORT default 8770
#       MOMENTS=file.json  extra key-moment patterns (build.py --moments); TITLE=text  the page's title
#       THREE=dir          a local three.js package to copy next to the page (else the page uses the CDN)
#       VIDEO=0            skip the CPU-rendered videos (the page's fallback when three.js cannot load)
#       FILM=out.mp4       also film the page (viz/demo/film.py; needs Playwright's Chromium)
set -eu
cd "$(dirname "$0")/../.."
RUN_OUT=${1:?RUN_OUT}
DEST=${2:-$RUN_OUT/demo}
PORT=${3:-8770}
set --
[ -n "${MOMENTS:-}" ] && set -- "$@" --moments "$MOMENTS"
[ -n "${THREE:-}" ] && set -- "$@" --three "$THREE"
[ -n "${TITLE:-}" ] && set -- "$@" --title "$TITLE"
uv run --project bridge python viz/demo/build.py "$RUN_OUT" "$DEST" "$@"
[ "${VIDEO:-1}" = 0 ] || uv run --project bridge --with pillow python viz/demo/render.py "$DEST"
if [ -n "${FILM:-}" ]; then
    # a server only for the filming, stopped when it ends (FILM_OPTS: film.py options, e.g. --chromium PATH --speed 2)
    python3 viz/demo/serve.py "$DEST" "$PORT" & srv=$!
    trap 'kill $srv' EXIT
    sleep 1
    # shellcheck disable=SC2086 # FILM_OPTS is a list of options
    uv run --no-project --with playwright --with pillow python viz/demo/film.py "http://127.0.0.1:$PORT/" "$FILM" ${FILM_OPTS:-}
    exit 0
fi
exec python3 viz/demo/serve.py "$DEST" "$PORT"
