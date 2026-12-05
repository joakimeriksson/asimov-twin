#!/bin/sh
# Phase 7's regression test: the stand-still twice; both must pass, with byte-identical lock-step
# sessions (every CAN frame at the same nanosecond) and physics traces.
set -eu
cd "$(dirname "$0")/.."
for k in 1 2; do
    PORT=$((7600 + k)) sh scripts/run-standstill.sh
    mkdir -p out/repeat-$k
    cp out/standstill/session.ndjson out/standstill/summary.json out/repeat-$k/
done
cmp out/repeat-1/session.ndjson out/repeat-2/session.ndjson
python3 -c "import json,sys; a,b=(json.load(open(f'out/repeat-{k}/summary.json'))['trace_sha256'] for k in (1,2)); sys.exit(a!=b)"
echo "REPEAT PASS: identical sessions and traces"
