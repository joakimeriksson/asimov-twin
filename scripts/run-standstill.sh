#!/bin/sh
# Phase 7: the Asimov 1 stands still for 10 s, closed loop. The motion control board (sbc-emu,
# --board asimov-mcb) boots Linux and runs our stand-still controller, which commands the 25
# motors over the real mcp251xfd driver and the emulated MCP2518FDs; the bridge (bridge/) plays
# the motors against the MuJoCo model, in lock-step with the board (--cosim).
#
#   scripts/run-standstill.sh            (SBC_EMU=../sbc-emu by default; PORT=7600)
#   IMU=noimu scripts/run-standstill.sh  the controller ignores the IMU (default IMU=imu: ankle
#                                        damping from the LSM6DSV's gyroscope, via /dev/i2c-7)
#   LIVE=1 scripts/run-standstill.sh    watch it: the board's console in this terminal, the robot
#                                        in MuJoCo's viewer (a live run is ~7x slower than real time)
#   PUSH="--push-at 6 --push-force 140 --push-ms 100 --push-dir x" scripts/run-standstill.sh
#                                        bridge options: push the pelvis; then the run passes if
#                                        the robot did not fall (OUT=out/DIR to keep runs apart)
#
# Out: out/standstill/ (the bridge's trace.csv, can.ndjson, summary.json; the board's console
# and its CAN session). Passes when every motor answered without error and the pelvis height
# stayed within 2 cm after the release. The board's console gets no keyboard (stdin is /dev/null):
# typed input reaches the guest at wall-clock moments, and two runs would no longer be identical.
set -eu
cd "$(dirname "$0")/.."
SBC_EMU=${SBC_EMU:-../sbc-emu}
PORT=${PORT:-7600}
IMU=${IMU:-imu}
PUSH=${PUSH:-}
LIVE=${LIVE:-}
OUT=${OUT:-out/standstill}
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
sed "s/@IMU@/$IMU/g" scripts/standstill.txt > "$OUT/standstill.txt"

# shellcheck disable=SC2086 # PUSH is a list of options
if [ -n "$LIVE" ]; then py="mjpython"; view="--viewer"; else py="python"; view=""; fi
uv run --project bridge $py -m bridge --listen "127.0.0.1:$PORT" --out "$OUT" --trace-every 10 $view $PUSH > "$OUT/bridge.log" 2>&1 &
bridge=$!
# the bridge listens once MuJoCo has loaded the model
i=0
until grep -q -i listen "$OUT/bridge.log" 2>/dev/null || [ $i -ge 60 ]; do sleep 0.5; i=$((i + 1)); done

status=0
emu() {
    "$SBC_EMU/target/release/sbc-emu" run --board asimov-mcb --kernel "$FIX/Image" --initrd "$OUT/initramfs.cpio.gz" \
        --net none --cosim "127.0.0.1:$PORT" --can-record "$OUT/session.ndjson" \
        --script "$OUT/standstill.txt" --timeout 600 < /dev/null
}
if [ -n "$LIVE" ]; then
    { emu 2>&1 || echo $? > "$OUT/status"; } | tee "$OUT/console.log"
    status=$(cat "$OUT/status" 2>/dev/null || echo 0); rm -f "$OUT/status"
else
    emu > "$OUT/console.log" 2>&1 || status=$?
fi
wait $bridge || true

grep -a 'standstill:\|STANDSTILL_DONE' "$OUT/console.log" | tr -d '\r'
grep -a '\[cosim\]' "$OUT/console.log" | tr -d '\r'
uv run --project bridge python - "$OUT" "$status" "$IMU" <<'PY'
import json, re, sys
out, status, imu = sys.argv[1], int(sys.argv[2]), sys.argv[3]
s = json.load(open(f"{out}/summary.json"))
done = re.findall(r"STANDSTILL_DONE sent=(\d+) replies=(\d+) missing=(\d+) errors=(\d+) imu_reads=(\d+) imu_errors=(\d+)", open(f"{out}/console.log", errors="replace").read())
zmin, zmax, rel = s["pelvis_z_min"], s["pelvis_z_max"], s["released_ns"]
standing = (s["t_end_ns"] - rel) / 1e9 if rel else 0
print(f"released at {rel / 1e9 if rel else None} s, then {standing:.2f} s; pelvis height {zmin} .. {zmax} m (end {s['pelvis_z_end']})")
pushes = s.get("pushes") or []
for p in pushes:
    print(f"push at {p['t_ns'] / 1e9} s: {p['force_n']} N along {p['dir']} for {p['duration_ns'] / 1e6:.0f} ms")
print("fell" if s.get("fell") else "did not fall", "| IMU:", imu, f"({done[-1][4]} reads, {done[-1][5]} errors)" if done else "")
imu_ok = done and (imu != "imu" or (int(done[-1][4]) > 0 and done[-1][5] == "0"))
steady = (not s.get("fell")) if pushes else zmax - zmin < 0.02
ok = status == 0 and done and done[-1][2] == "0" and done[-1][3] == "0" and imu_ok and rel and standing >= 10 and steady
print("STANDSTILL PASS" if ok else "STANDSTILL FAIL")
sys.exit(0 if ok else 1)
PY
