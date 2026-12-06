"""Data for the nervous-system page (viz/nerves/index.html) from a closed-loop run's outputs.

    uv run --project bridge python viz/nerves/build.py [out/standstill] > out/nerves/data.json

Every CAN frame in the lock-step session is decoded with the bridge's codec: commands as the
controller's targets and gains, replies as what the controller reads back (position, velocity,
torque, temperature). Sampled every 20 ms of virtual time, with the frame counts per bus in
each window and the Linux console with its virtual timestamps.
"""
import csv, json, re, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from bridge import encos  # noqa: E402
from bridge.robot import MOTORS  # noqa: E402

run = Path(sys.argv[1] if len(sys.argv) > 1 else "out/standstill")
STEP = 20_000_000
by_id = {m.can_id: (i, m) for i, m in enumerate(MOTORS)}
ranges = {m.can_id: encos.MODELS[m.model] for m in MOTORS}
buses = ["can_waist_neck", "can_left_leg", "can_right_leg", "can_left_arm", "can_right_arm", "can_bms"]
summary = json.load(open(run / "summary.json"))
end = summary["t_end_ns"]
n = end // STEP + 1
cnt = [[[0, 0] for _ in buses] for _ in range(n)]   # per window, per bus: commands out, replies in
fb = [None] * len(MOTORS)                            # latest reply per motor
cmd = [None] * len(MOTORS)
last_hex = {b: ["", ""] for b in buses}              # latest command, latest reply per bus
frames, w = [], 0

def snap():
    return {"m": [[round(x, 3) for x in f[:3]] + [round(f[3], 1)] if f else None for f in fb],
            "c": [[round(c[0], 3), round(c[1]), round(c[2], 1)] if c else None for c in cmd],
            "hex": [last_hex[b][:] for b in buses]}


def flush(upto):
    global w
    while w < n and (w + 1) * STEP <= upto:
        frames.append(snap()); w += 1

for line in open(run / "session.ndjson"):
    o = json.loads(line)
    if o["op"] not in ("step", "done"):
        continue
    for f in o.get("out", []) + o.get("in", []):
        t, cid, data = f["t"], f["id"], bytes.fromhex(f["data"])
        flush(t)
        if cid not in by_id or w >= n:
            continue
        i, m = by_id[cid]
        b = buses.index(m.bus)
        hx = f"{cid:03X}#{f['data'].upper()}"
        if o["op"] == "step":
            c = encos.decode_mit(data, ranges[cid])
            cmd[i] = (c.p_des, c.kp, c.kd)
            cnt[w][b][0] += 1; last_hex[m.bus][0] = hx
        else:
            r = encos.decode_type1(data, ranges[cid])
            fb[i] = (r.position, r.velocity, r.torque(ranges[cid]), r.motor_temp)
            cnt[w][b][1] += 1; last_hex[m.bus][1] = hx
flush(end + STEP)

pelvis, pinned = [None] * n, [True] * n
for r in csv.DictReader(open(run / "trace.csv")):
    k = min(int(r["t_ns"]) // STEP, n - 1)
    pelvis[k] = round(float(r["base_z"]), 4); pinned[k] = r["pinned"] in ("1", "True", "true")
for k in range(n):
    if pelvis[k] is None:
        pelvis[k] = pelvis[k - 1] if k else None; pinned[k] = pinned[k - 1] if k else True

console, t_last = [], 0.0
esc = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|\[6n")
first_cmd = next((k for k, f in enumerate(frames) if any(f["c"])), 0) * STEP / 1e9
for raw in open(run / "console.log", errors="replace"):
    s = esc.sub("", raw.replace("\r", "")).rstrip()
    if not s or "[asimov-mcb script]" in s or s.startswith(("[asimov-mcb]", "[cosim]")):
        continue
    m = re.match(r"\[\s*(\d+\.\d+)\]", s)
    st = re.match(r"standstill: t=(\d+) s", s)
    if m: t_last = float(m.group(1))
    elif st: t_last = first_cmd + int(st.group(1))
    elif s.startswith("STANDSTILL_DONE"): t_last = end / 1e9
    console.append([round(t_last, 3), s[:160]])

json.dump({"step_ns": STEP, "end_ns": end, "released_ns": summary["released_ns"], "buses": buses,
           "motors": [{"id": m.can_id, "name": m.name, "bus": m.bus, "model": m.model,
                       "tmax": encos.MODELS[m.model].tor} for m in MOTORS],
           "counts": cnt, "frames": frames, "pelvis": pelvis, "pinned": pinned, "console": console,
           "summary": {k: summary[k] for k in ("frames_from_emu", "frames_to_emu", "lockstep_steps", "pelvis_z_min", "pelvis_z_max")}},
          sys.stdout, separators=(",", ":"))
