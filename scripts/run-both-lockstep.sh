#!/bin/sh
# Phase 8e: the Asimov 1's two computers in one deterministic run. The emulated head (sbc-emu
# --board asimov-head, a Raspberry Pi 5) and the motion control board (--board asimov-mcb, the
# CM5) on one point-to-point Ethernet link (both --net lockstep) and one virtual clock, with the
# MuJoCo world (bridge/v1node.py) as the third node, under agent-sim-protocol's lock-step kernel
# (scripts/asimov-both.yaml). The CM5 runs the stand-still as in run-standstill-lockstep.sh and
# starts a TCP listener (scripts/both-mcb.txt); the head boots, pings the CM5 and opens a TCP
# connection to it (scripts/both-head.txt) while the controller runs.
#
#   SBC_EMU=../sbc-emu-rk3588-spi-gpio scripts/run-both-lockstep.sh
#       SBC_EMU: an sbc-emu checkout with --net lockstep (branch claude/lockstep-eth; default
#       ../sbc-emu); its cache/radxa-cm5 and cache/pi5 fixtures are built if missing
#       KERNEL_REPO: the agent-sim-protocol checkout (default ../agent-sim-protocol)
#       IMU=noimu, PUSH="...": as in run-standstill-lockstep.sh; OUT=out/DIR (default out/both-lockstep)
#       REPEAT=1: run it twice; the two runs' events.ndjson must be byte-identical (cmp)
#       VECTOR=1: a short run (default OUT=out/both-vector): until_ms 4000 (both boots, the ping
#       and the TCP exchange, the gantry release, a moment standing), the kernel's --no-session,
#       and the boards' inputs as `firmware` (hashed in result.json). Passes when the kernel
#       passes, the gantry was released and the ping and TCP checks pass; the 10 s stand-still
#       criteria are the full run's.
#
# Out: $OUT/run (the kernel's run directory: events.ndjson with both consoles as `log` events
# and every CAN and Ethernet frame; session.ndjson unless VECTOR; result.json), $OUT/console.log
# (the CM5), $OUT/head-console.log, the bridge's summary.json and trace.csv, and the boards' own
# recordings $OUT/mcb-session.ndjson and $OUT/head-session.ndjson (sbc-emu --lockstep-replay).
# Passes when the kernel passes, the head's ping got every reply and its TCP connection got the
# CM5's answer, the CM5 got the head's message, and (full run) the stand-still criteria of
# run-standstill-lockstep.sh hold.
set -eu
cd "$(dirname "$0")/.."
ASIMOV_TWIN=$(pwd)
SBC_EMU=$(cd "${SBC_EMU:-../sbc-emu}" && pwd)
KERNEL_REPO=$(cd "${KERNEL_REPO:-../agent-sim-protocol}" && pwd)
IMU=${IMU:-imu}
PUSH=${PUSH:-}
REPEAT=${REPEAT:-}
VECTOR=${VECTOR:-}
if [ -n "$VECTOR" ]; then OUT=${OUT:-out/both-vector}; else OUT=${OUT:-out/both-lockstep}; fi
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
FIX=$SBC_EMU/cache/radxa-cm5
HEADFIX=$SBC_EMU/cache/pi5

[ -x "$SBC_EMU/target/release/sbc-emu" ] || (cd "$SBC_EMU" && cargo build --release)
"$SBC_EMU/target/release/sbc-emu" run --board asimov-head --kernel /dev/null --net lockstep 2>&1 < /dev/null | grep -q "gives the Ethernet port to a lock-step kernel" ||
    { echo "$SBC_EMU/target/release/sbc-emu has no --net lockstep: give SBC_EMU=an sbc-emu checkout with it (branch claude/lockstep-eth), built" >&2; exit 2; }
[ -f "$FIX/initramfs.cpio.gz" ] || (cd "$SBC_EMU" && sh scripts/radxa-cm5-fixture.sh)
[ -f "$HEADFIX/initramfs.cpio.gz" ] || (cd "$SBC_EMU" && sh scripts/pi5-fixture.sh)
sh controller/build.sh

# the controller appended to the CM5 fixture's initramfs, reproducibly (see run-standstill.sh)
python3 controller/mkcpio.py "$OUT/controller.cpio" usr/bin/standstill=out/controller/standstill \
    etc/standstill.txt=out/controller/standstill.txt:644
gzip -9 -n -f "$OUT/controller.cpio"
cat "$FIX/initramfs.cpio.gz" "$OUT/controller.cpio.gz" > "$OUT/initramfs.cpio.gz"
sed "s/@IMU@/$IMU/g" scripts/both-mcb.txt > "$OUT/mcb.txt"
cp scripts/both-head.txt "$OUT/head.txt"

TOPO=$ASIMOV_TWIN/scripts/asimov-both.yaml
KOPTS=
if [ -n "$VECTOR" ]; then
    # the topology with until_ms 4000 and the boards' inputs as firmware (hashed in result.json)
    TOPO=$OUT/asimov-both.yaml
    sed -e 's/^until_ms: .*/until_ms: 4000/' \
        -e "s|^  mcb:\$|  mcb:\\
    firmware: [$FIX/Image, $OUT/initramfs.cpio.gz, $OUT/controller.cpio.gz, $OUT/mcb.txt]|" \
        -e "s|^  head:\$|  head:\\
    firmware: [$HEADFIX/Image, $HEADFIX/initramfs.cpio.gz, $OUT/head.txt]|" \
        scripts/asimov-both.yaml > "$TOPO"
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
same=
if [ -n "$REPEAT" ]; then
    mkdir -p "$OUT/first"
    cp "$OUT/summary.json" "$OUT/console.log" "$OUT/head-console.log" "$OUT/first/"
    kernel "$OUT/run2" || status=$?
    if cmp "$OUT/run/events.ndjson" "$OUT/run2/events.ndjson"; then echo "events.ndjson identical in both runs"; same=1
    else echo "events.ndjson DIFFERS between the runs"; status=1; same=0; fi
fi

echo "--- CM5 (motion control board)"
grep -a 'standstill:\|STANDSTILL_DONE\|NC_GOT_\|ETH0_STATS\|lockstep\]' "$OUT/console.log" | grep -av '%s' | tr -d '\r'
echo "--- head"
grep -a 'bytes from\|packets transmitted\|round-trip\|PING_RC_\|PING2_RC_\|TCP_REPLY_\|ETH0_STATS\|lockstep\]' "$OUT/head-console.log" | grep -av '%s' | tr -d '\r'
uv run --project bridge python - "$OUT" "$status" "$IMU" "$VECTOR" "$same" <<'PY'
import json, re, sys
out, status, imu, vector, same = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4], sys.argv[5]
s = json.load(open(f"{out}/summary.json"))
r = json.load(open(f"{out}/run/result.json"))
mcb = open(f"{out}/console.log", errors="replace").read().replace("\r", "")
head = open(f"{out}/head-console.log", errors="replace").read().replace("\r", "")
done = re.findall(r"STANDSTILL_DONE sent=(\d+) replies=(\d+) missing=(\d+) errors=(\d+) imu_reads=(\d+) imu_errors=(\d+)", mcb)
zmin, zmax, rel = s["pelvis_z_min"], s["pelvis_z_max"], s["released_ns"]
standing = (s["t_end_ns"] - rel) / 1e9 if rel else 0
m = r["metrics"]
print(f"kernel: {r['verdict']} ({r['termination_reason']}), {m['steps']['value']} rounds to {r['simulation_time_ns'] / 1e9:.3f} s in {r['wall_ms'] / 1000:.1f} s wall;"
      f" exchanges {m['exchanges']['value']}; late stamps {m['late_stamps']['value']}; undeclared {m['undeclared']['value']}; wall per round {m['wall_per_step']['value']}")
wires = m.get("wires", {}).get("value", {})
print("frames per wire:", {k.split('<->')[0]: v["frames"] for k, v in wires.items()})
eth = wires.get("mcb.eth0<->head.eth0", {})
print("ethernet:", eth.get("frames"), "frames,", eth.get("bytes"), "bytes")

# the network: every ping answered, the TCP exchange both ways, all while the controller ran
pings = re.findall(r"(\d+) packets transmitted, (\d+) packets received", head)
rtts = re.findall(r"round-trip min/avg/max = ([\d.]+)/([\d.]+)/([\d.]+) ms", head)
# the second ping (with the robot standing) is the full run's; a short run ends before it
second = re.search(r"^PING2_RC_(\d+)$", head, re.M)
ping_ok = bool(pings and all(a == b and int(a) > 0 for a, b in pings) and re.search(r"^PING_RC_0$", head, re.M)
               and (vector or (second and second[1] == "0")))
tcp_ok = bool(re.search(r"^TCP_REPLY_CM5_ACK_rc0$", head, re.M))
got_ok = bool(re.search(r"^NC_GOT_HEAD_HELLO_rc0$", mcb, re.M))
for (sent, got), rtt in zip(pings, rtts):
    print(f"ping: {got}/{sent} replies, rtt min/avg/max {'/'.join(rtt)} ms")
print(f"TCP: CM5->head {'CM5_ACK arrived' if tcp_ok else 'FAILED'}; head->CM5",
      "HEAD_HELLO arrived" if got_ok else "(printed by the CM5 after its controller is done: not in a short run)" if vector else "FAILED")
# when the network ran, against the stand-still (from the run's events: the head's console lines)
times, names = {}, {}
for line in open(f"{out}/run/events.ndjson"):
    e = json.loads(line)
    if e.get("type") == "mote_added":
        names[e["node"]] = e["name"]
    e["node"] = names.get(e.get("node"), e.get("node"))
    if e.get("type") == "log" and e.get("node") == "head":
        for mark in ("PING_RC_", "TCP_REPLY_", "PING2_RC_"):
            if e["line"].startswith(mark) and mark not in times:
                times[mark] = e["t"]
    if e.get("type") == "frame" and e.get("kind") == "eth":
        times.setdefault("first_eth", e["t"])
        if e.get("node") == "head" and b"HEAD_HELLO" in bytes.fromhex(e["data"]):
            times.setdefault("hello_on_wire", e["t"])
print("ping done at", times.get("PING_RC_", 0) / 1e9, "s, TCP done at", times.get("TCP_REPLY_", 0) / 1e9, "s, second ping done at", times.get("PING2_RC_", 0) / 1e9,
      "s; first Ethernet frame at", times.get("first_eth", 0) / 1e9, "s; gantry released at", rel / 1e9 if rel else None, "s")
print("HEAD_HELLO on the wire at", times.get("hello_on_wire", 0) / 1e9, "s")
# (a short run ends before the CM5 prints what it got: there the frame on the wire counts)
net_ok = ping_ok and tcp_ok and (got_ok or (vector and "hello_on_wire" in times))

print(f"released at {rel / 1e9 if rel else None} s, then {standing:.2f} s; pelvis height {zmin} .. {zmax} m (end {s['pelvis_z_end']})")
for p in s.get("pushes") or []:
    print(f"push at {p['t_ns'] / 1e9} s: {p['force_n']} N along {p['dir']} for {p['duration_ns'] / 1e6:.0f} ms")
print("fell" if s.get("fell") else "did not fall", "| IMU:", imu, f"({done[-1][4]} reads, {done[-1][5]} errors)" if done else "")
if same:
    print("repeat:", "events.ndjson identical" if same == "1" else "events.ndjson DIFFERS")
if vector:
    ok = status == 0 and r["verdict"] == "pass" and rel is not None and net_ok
    print("firmware:", [(f["path"].rsplit("/", 1)[-1], f["sha256"][:16]) for f in r.get("firmware", [])])
    print("BOTH LOCKSTEP VECTOR PASS" if ok else "BOTH LOCKSTEP VECTOR FAIL")
    sys.exit(0 if ok else 1)
imu_ok = done and (imu != "imu" or (int(done[-1][4]) > 0 and done[-1][5] == "0"))
steady = (not s.get("fell")) if s.get("pushes") else zmax - zmin < 0.02
ok = (status == 0 and r["verdict"] == "pass" and done and done[-1][2] == "0" and done[-1][3] == "0" and imu_ok
      and rel and standing >= 10 and steady and net_ok)
print("BOTH LOCKSTEP PASS" if ok else "BOTH LOCKSTEP FAIL")
sys.exit(0 if ok else 1)
PY
