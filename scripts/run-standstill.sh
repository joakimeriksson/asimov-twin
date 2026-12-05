#!/bin/sh
# Phase 7: the Asimov 1 stands still for 10 s, closed loop. The motion control board (sbc-emu,
# --board asimov-mcb) boots Linux and runs our stand-still controller, which commands the 25
# motors over the real mcp251xfd driver and the emulated MCP2518FDs; the bridge (bridge/) plays
# the motors against the MuJoCo model, in lock-step with the board (--cosim).
#
#   scripts/run-standstill.sh            (SBC_EMU=../sbc-emu by default; PORT=7600)
#
# Out: out/standstill/ (the bridge's trace.csv, can.ndjson, summary.json; the board's console
# and its CAN session). Passes when every motor answered without error and the pelvis height
# stayed within 2 cm after the release. The board's console gets no keyboard (stdin is /dev/null):
# typed input reaches the guest at wall-clock moments, and two runs would no longer be identical.
set -eu
cd "$(dirname "$0")/.."
SBC_EMU=${SBC_EMU:-../sbc-emu}
PORT=${PORT:-7600}
OUT=out/standstill
FIX=$SBC_EMU/cache/radxa-cm5
mkdir -p "$OUT"

[ -x "$SBC_EMU/target/release/sbc-emu" ] || (cd "$SBC_EMU" && cargo build --release)
[ -f "$FIX/initramfs.cpio.gz" ] || (cd "$SBC_EMU" && sh scripts/radxa-cm5-fixture.sh)
sh controller/build.sh

# the controller and its commands, appended to the fixture's initramfs (Linux unpacks
# concatenated archives in turn)
# reproducible (fixed inodes, times; no gzip timestamp): the kernel's unpacking time depends on
# the bytes, and two runs must be identical
python3 controller/mkcpio.py "$OUT/controller.cpio" usr/bin/standstill=out/controller/standstill \
    etc/standstill.txt=out/controller/standstill.txt:644
gzip -9 -n -f "$OUT/controller.cpio"
cat "$FIX/initramfs.cpio.gz" "$OUT/controller.cpio.gz" > "$OUT/initramfs.cpio.gz"

uv run --project bridge python -m bridge --listen "127.0.0.1:$PORT" --out "$OUT" --trace-every 10 > "$OUT/bridge.log" 2>&1 &
bridge=$!
# the bridge listens once MuJoCo has loaded the model
i=0
until grep -q -i listen "$OUT/bridge.log" 2>/dev/null || [ $i -ge 60 ]; do sleep 0.5; i=$((i + 1)); done

status=0
"$SBC_EMU/target/release/sbc-emu" run --board asimov-mcb --kernel "$FIX/Image" --initrd "$OUT/initramfs.cpio.gz" \
    --net none --cosim "127.0.0.1:$PORT" --can-record "$OUT/session.ndjson" \
    --script scripts/standstill.txt --timeout 600 > "$OUT/console.log" 2>&1 < /dev/null || status=$?
wait $bridge || true

grep -a 'standstill:\|STANDSTILL_DONE' "$OUT/console.log" | tr -d '\r'
grep -a '\[cosim\]' "$OUT/console.log" | tr -d '\r'
uv run --project bridge python - "$OUT" "$status" <<'PY'
import json, re, sys
out, status = sys.argv[1], int(sys.argv[2])
s = json.load(open(f"{out}/summary.json"))
done = re.findall(r"STANDSTILL_DONE sent=(\d+) replies=(\d+) missing=(\d+) errors=(\d+)", open(f"{out}/console.log", errors="replace").read())
zmin, zmax, rel = s["pelvis_z_min"], s["pelvis_z_max"], s["released_ns"]
standing = (s["t_end_ns"] - rel) / 1e9 if rel else 0
print(f"released at {rel / 1e9 if rel else None} s, then {standing:.2f} s; pelvis height {zmin} .. {zmax} m (end {s['pelvis_z_end']})")
ok = status == 0 and done and done[-1][2] == "0" and done[-1][3] == "0" and rel and standing >= 10 and zmax - zmin < 0.02
print("STANDSTILL PASS" if ok else "STANDSTILL FAIL")
sys.exit(0 if ok else 1)
PY
