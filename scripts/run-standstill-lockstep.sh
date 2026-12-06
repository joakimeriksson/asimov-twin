#!/bin/sh
# The stand-still (run-standstill.sh) under the lock-step kernel: sbc-emu's asimov-mcb as a v1
# node (--lockstep) and the bridge as a v1 world node (bridge/v1node.py), wired by
# scripts/asimov-standstill.yaml, stepped by agent-sim-protocol's tools/cosim/kernel.py.
#
#   SBC_EMU=../sbc-emu-lockstep scripts/run-standstill-lockstep.sh
#       SBC_EMU: an sbc-emu checkout whose sbc-emu has --lockstep (default ../sbc-emu)
#       KERNEL_REPO: the agent-sim-protocol checkout (default ../agent-sim-protocol)
#       IMU=noimu: the controller ignores the IMU; PUSH="--push-at 6 --push-force 140 ...": bridge
#       options; OUT=out/DIR (default out/standstill-lockstep)
#       REPEAT=1: run it twice; the second run's session must equal the first's (kernel --compare)
#       VECTOR=1: a vector-sized run (default OUT=out/lockstep-vector-small): until_ms 3500 (boot,
#       the gantry release at about 2.8 s, a few hundred ms standing), the kernel's --no-session,
#       and the board's inputs (initramfs, controller archive, boot script) as `firmware`, so
#       result.json carries their sha256. With REPEAT=1 the two runs' events.ndjson must be equal
#       (cmp). Passes when the kernel passes and the gantry was released; the 10 s criteria are
#       the full run's.
#
# Out: $OUT/run (the kernel's run directory: events.ndjson with the board's console as `log`
# and every frame, session.ndjson, result.json), $OUT/console.log, $OUT/summary.json,
# $OUT/trace.csv, $OUT/mcb-session.ndjson (the board's own recording: sbc-emu --lockstep-replay
# plays it back without the kernel or the world). Passes like run-standstill.sh: every motor
# answered without error, the IMU was read, the robot was released and stood at least 10 s with
# the pelvis height within 2 cm (with a push: it did not fall), and the kernel passed.
set -eu
cd "$(dirname "$0")/.."
ASIMOV_TWIN=$(pwd)
SBC_EMU=$(cd "${SBC_EMU:-../sbc-emu}" && pwd)
KERNEL_REPO=$(cd "${KERNEL_REPO:-../agent-sim-protocol}" && pwd)
IMU=${IMU:-imu}
PUSH=${PUSH:-}
REPEAT=${REPEAT:-}
VECTOR=${VECTOR:-}
if [ -n "$VECTOR" ]; then OUT=${OUT:-out/lockstep-vector-small}; else OUT=${OUT:-out/standstill-lockstep}; fi
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
FIX=$SBC_EMU/cache/radxa-cm5

[ -x "$SBC_EMU/target/release/sbc-emu" ] || (cd "$SBC_EMU" && cargo build --release)
"$SBC_EMU/target/release/sbc-emu" run --board asimov-mcb --lockstep-replay /dev/null 2>&1 < /dev/null | grep -q "unsupported option" &&
    { echo "$SBC_EMU/target/release/sbc-emu has no --lockstep: give SBC_EMU=an sbc-emu checkout with it" >&2; exit 2; }
[ -f "$FIX/initramfs.cpio.gz" ] || (cd "$SBC_EMU" && sh scripts/radxa-cm5-fixture.sh)
sh controller/build.sh

# the controller appended to the fixture's initramfs, reproducibly (see run-standstill.sh)
python3 controller/mkcpio.py "$OUT/controller.cpio" usr/bin/standstill=out/controller/standstill \
    etc/standstill.txt=out/controller/standstill.txt:644
gzip -9 -n -f "$OUT/controller.cpio"
cat "$FIX/initramfs.cpio.gz" "$OUT/controller.cpio.gz" > "$OUT/initramfs.cpio.gz"
sed "s/@IMU@/$IMU/g" scripts/standstill.txt > "$OUT/standstill.txt"

TOPO=$ASIMOV_TWIN/scripts/asimov-standstill.yaml
KOPTS=
if [ -n "$VECTOR" ]; then
    # the topology with until_ms 3500 and the board's inputs as firmware (hashed in result.json)
    TOPO=$OUT/asimov-standstill.yaml
    sed -e 's/^until_ms: .*/until_ms: 3500/' \
        -e "s|^  mcb:\$|  mcb:\\
    firmware: [$OUT/initramfs.cpio.gz, $OUT/controller.cpio.gz, $OUT/standstill.txt]|" \
        scripts/asimov-standstill.yaml > "$TOPO"
    KOPTS=--no-session
fi
export ASIMOV_TWIN SBC_EMU OUT PUSH
kernel() { # RUN_DIR [kernel options]
    run=$1; shift
    # shellcheck disable=SC2086 # KOPTS is a list of options
    (cd "$KERNEL_REPO" && uv run python tools/cosim/kernel.py "$TOPO" --run-dir "$run" --overwrite $KOPTS "$@")
}
status=0
kernel "$OUT/run" || status=$?
if [ -n "$REPEAT" ]; then
    mkdir -p "$OUT/first"
    cp "$OUT/summary.json" "$OUT/console.log" "$OUT/first/"
    if [ -n "$VECTOR" ]; then
        kernel "$OUT/run2" || status=$?
        if cmp "$OUT/run/events.ndjson" "$OUT/run2/events.ndjson"; then echo "events.ndjson identical in both runs"
        else echo "events.ndjson DIFFERS between the runs"; status=1; fi
    else
        cp "$OUT/run/session.ndjson" "$OUT/first/session.ndjson"
        kernel "$OUT/run2" --compare "$OUT/first/session.ndjson" || status=$?
    fi
fi

grep -a 'standstill:\|STANDSTILL_DONE\|lockstep\]' "$OUT/console.log" | tr -d '\r'
uv run --project bridge python - "$OUT" "$status" "$IMU" "$VECTOR" <<'PY'
import json, re, sys
out, status, imu, vector = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4]
s = json.load(open(f"{out}/summary.json"))
r = json.load(open(f"{out}/run/result.json"))
done = re.findall(r"STANDSTILL_DONE sent=(\d+) replies=(\d+) missing=(\d+) errors=(\d+) imu_reads=(\d+) imu_errors=(\d+)", open(f"{out}/console.log", errors="replace").read())
zmin, zmax, rel = s["pelvis_z_min"], s["pelvis_z_max"], s["released_ns"]
standing = (s["t_end_ns"] - rel) / 1e9 if rel else 0
m = r["metrics"]
print(f"kernel: {r['verdict']} ({r['termination_reason']}), {m['steps']['value']} rounds to {r['simulation_time_ns'] / 1e9:.3f} s in {r['wall_ms'] / 1000:.1f} s wall;"
      f" exchanges {m['exchanges']['value']}; late stamps {m['late_stamps']['value']}; wall per round {m['wall_per_step']['value']}")
print("frames per wire:", {k.split('<->')[0]: v["frames"] for k, v in m.get("wires", {}).get("value", {}).items()})
print(f"released at {rel / 1e9 if rel else None} s, then {standing:.2f} s; pelvis height {zmin} .. {zmax} m (end {s['pelvis_z_end']})")
pushes = s.get("pushes") or []
for p in pushes:
    print(f"push at {p['t_ns'] / 1e9} s: {p['force_n']} N along {p['dir']} for {p['duration_ns'] / 1e6:.0f} ms")
print("fell" if s.get("fell") else "did not fall", "| IMU:", imu, f"({done[-1][4]} reads, {done[-1][5]} errors)" if done else "")
imu_ok = done and (imu != "imu" or (int(done[-1][4]) > 0 and done[-1][5] == "0"))
steady = (not s.get("fell")) if pushes else zmax - zmin < 0.02
if vector:
    ok = status == 0 and r["verdict"] == "pass" and rel is not None
    print("firmware:", [(f["path"].rsplit("/", 1)[-1], f["sha256"]) for f in r.get("firmware", [])])
    print("LOCKSTEP VECTOR PASS" if ok else "LOCKSTEP VECTOR FAIL")
    sys.exit(0 if ok else 1)
ok = status == 0 and r["verdict"] == "pass" and done and done[-1][2] == "0" and done[-1][3] == "0" and imu_ok and rel and standing >= 10 and steady
print("STANDSTILL LOCKSTEP PASS" if ok else "STANDSTILL LOCKSTEP FAIL")
sys.exit(0 if ok else 1)
PY
