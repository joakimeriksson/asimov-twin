#!/bin/sh
# Pollen Robotics' Microduck in Asimov's world under the lock-step kernel: its emulated board
# running Pollen's own image and the MuJoCo world, on one clock (scripts/duck-alone.yaml; with
# BOTH=1, Asimov 1's two boards too: scripts/asimov-duck.yaml).
#
#   SBC_EMU=../sbc-emu DUCK_SIM=../duck-sim sh scripts/run-duck-lockstep.sh
#       SBC_EMU: an sbc-emu checkout with --dynamixel lockstep (default ../sbc-emu), built
#       DUCK_SIM: a duck-sim checkout with Pollen's sources fetched (default ../duck-sim)
#       DUCK_IMAGE: Pollen's microduck_yocto image (.wic), as duck-sim's scripts/microduck-image.sh
#       fetches it into $SBC_EMU/cache/microduck; DUCK_IDENTITY: the board's identity file
#       (default $DUCK_SIM/run/microduck-identity.txt)
#       DUCK_AT=X,Y,YAW: where the duck sits (default 1.0,0.6,-1.5708: in front of the gantry)
#       SEED, RADIUS: the endurance walk's seed (default 7) and goal radius in m (default 0.6)
#       UNTIL_MS: the run's virtual length (default: the topology's)
#       CM5_FIX, PI5_FIX (BOTH=1): Asimov's board fixtures, the CM5's Image and initramfs and the
#       Pi 5's Image, DTB and initramfs (default $SBC_EMU/cache/radxa-cm5 and $SBC_EMU/cache/pi5,
#       built there by sbc-emu's scripts if missing); STAND_S: the stand-still's length (default
#       the run's, plus 5 s)
#       KERNEL_REPO: the agent-sim-protocol checkout (default ../agent-sim-protocol)
#       LIVE=HOST:PORT: a live run you drive from the browser: the world serves the systems view
#       there as the run goes (viz/demo/live.py), the duck's console is wired to the world, and
#       instead of the endurance walk the duck waits for your gamepad (scripts/duck-live.txt,
#       scripts/duck-pad.sh). Its default length is an hour of virtual time (UNTIL_MS); a live run
#       does not repeat. Stop it early with Ctrl-C (the kernel stops every node).
#       In a live run the duck also has its Wi-Fi (scripts/duck-wifi.txt joins sbc-emu's access
#       point, DUCK_WIFI_SSID / DUCK_WIFI_PSK, duck-sim's defaults), its gateway forwarded to
#       127.0.0.1:9443 (the page's link to Pollen's console, /duck-console/), and a camera that sees
#       the world (DUCK_CAM, default 127.0.0.1:8798: the world renders the duck's head camera for
#       its emulated sensor); its board runs with --lockstep-live.
#       OUT=out/DIR (default out/duck-lockstep, or out/asimov-duck with BOTH=1)
#
# Out: $OUT/run (the kernel's events.ndjson and result.json), $OUT/duck-console.log, the world's
# summary.json, trace.csv (Asimov) and duck-trace.csv (the duck, every 10 ms).
set -eu
cd "$(dirname "$0")/.."
ASIMOV_TWIN=$(pwd)
SBC_EMU=$(cd "${SBC_EMU:-../sbc-emu}" && pwd)
DUCK_SIM=$(cd "${DUCK_SIM:-../duck-sim}" && pwd)
KERNEL_REPO=$(cd "${KERNEL_REPO:-../agent-sim-protocol}" && pwd)
DUCK_IMAGE=${DUCK_IMAGE:-$(ls "$SBC_EMU"/cache/microduck/microduck-image-*.wic 2>/dev/null | head -1)}
DUCK_IDENTITY=${DUCK_IDENTITY:-$DUCK_SIM/run/microduck-identity.txt}
DUCK_AT=${DUCK_AT:-1.0,0.6,-1.5708}
SEED=${SEED:-7}
RADIUS=${RADIUS:-0.6}
BOTH=${BOTH:-}
LIVE=${LIVE:-}
DUCK_CAM=${DUCK_CAM:-127.0.0.1:8798} DUCK_WIFI_SSID=${DUCK_WIFI_SSID:-duck-sim} DUCK_WIFI_PSK=${DUCK_WIFI_PSK:-quackquack}
if [ -n "$BOTH" ]; then OUT=${OUT:-out/asimov-duck${LIVE:+-live}}; TOPO=scripts/asimov-duck.yaml; else OUT=${OUT:-out/duck-lockstep${LIVE:+-live}}; TOPO=scripts/duck-alone.yaml; fi
[ -n "$LIVE" ] && UNTIL_MS=${UNTIL_MS:-3600000}
[ -f "$DUCK_IMAGE" ] || { echo "no Microduck image (DUCK_IMAGE): run duck-sim's scripts/microduck-image.sh" >&2; exit 2; }
[ -f "$DUCK_IDENTITY" ] || { echo "no identity file at $DUCK_IDENTITY (DUCK_IDENTITY)" >&2; exit 2; }
[ -x "$SBC_EMU/target/release/sbc-emu" ] || (cd "$SBC_EMU" && cargo build --release -p sbc-emu)
"$SBC_EMU/target/release/sbc-emu" run --board microduck --kernel /dev/null --dynamixel lockstep 2>&1 < /dev/null | grep -q "gives the servo bus to a lock-step kernel" ||
    { echo "$SBC_EMU/target/release/sbc-emu has no --dynamixel lockstep: give SBC_EMU=an sbc-emu checkout with it, built" >&2; exit 2; }
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
if [ -n "$LIVE" ]; then
    # the console script, then duck-pad.sh typed into /run (its comments left out) and run there
    { cat scripts/duck-live.txt
      sed -e "s/@SSID@/$DUCK_WIFI_SSID/" -e "s/@PSK@/$DUCK_WIFI_PSK/" scripts/duck-wifi.txt
      printf '%s\n' "serial cat > /run/duck-pad.sh <<'PAD_EOF'\\r"
      grep -v '^ *#' scripts/duck-pad.sh | sed -e 's/$/\\r/' -e 's/^/serial /'
      printf '%s\n' 'serial PAD_EOF\r' 'serial exec bash /run/duck-pad.sh\r'; } > "$OUT/duck.txt"
else
    sed -e "s/@SEED@/$SEED/g" -e "s/@RADIUS@/$RADIUS/g" scripts/duck-console.txt > "$OUT/duck.txt"
fi
# sbc-emu's script types \n as Enter and \t as Tab: a line with one would split where it is typed
if grep -v '^#' "$OUT/duck.txt" | grep -q -e '\\n' -e '\\t'; then echo "duck.txt: a \\n or \\t would be typed as Enter or Tab" >&2; exit 2; fi
if [ -n "$BOTH" ]; then
    # Asimov's boards as in run-both-lockstep.sh, the stand-still for the whole run
    CM5_FIX=$(cd "${CM5_FIX:-$SBC_EMU/cache/radxa-cm5}" 2>/dev/null && pwd || echo "$SBC_EMU/cache/radxa-cm5")
    PI5_FIX=$(cd "${PI5_FIX:-$SBC_EMU/cache/pi5}" 2>/dev/null && pwd || echo "$SBC_EMU/cache/pi5")
    [ -f "$CM5_FIX/initramfs.cpio.gz" ] || (cd "$SBC_EMU" && sh scripts/radxa-cm5-fixture.sh)
    [ -f "$PI5_FIX/initramfs.cpio.gz" ] || (cd "$SBC_EMU" && sh scripts/pi5-fixture.sh)
    FIX=$CM5_FIX
    sh controller/build.sh
    python3 controller/mkcpio.py "$OUT/controller.cpio" usr/bin/standstill=out/controller/standstill \
        etc/standstill.txt=out/controller/standstill.txt:644
    gzip -9 -n -f "$OUT/controller.cpio"
    cat "$FIX/initramfs.cpio.gz" "$OUT/controller.cpio.gz" > "$OUT/initramfs.cpio.gz"
    STAND_S=${STAND_S:-$(( (${UNTIL_MS:-150000} / 1000) + 5 ))}
    sed -e "s/@IMU@/imu/g" -e "s|standstill /etc/standstill.txt 12 |standstill /etc/standstill.txt $STAND_S |" scripts/both-mcb.txt > "$OUT/mcb.txt"
    cp scripts/both-head.txt "$OUT/head.txt"
fi
T=$TOPO
if [ -n "${UNTIL_MS:-}" ] || [ -n "$LIVE" ]; then
    T=$OUT/$(basename "$TOPO")
    sed -e "s/^until_ms: .*/until_ms: ${UNTIL_MS:-90000}/" "$TOPO" > "$T"
fi
if [ -n "$LIVE" ]; then
    # the world serves the page and talks to the duck's console: one more wire, and --live
    sed -i.bak -e 's|--duck-sim "$DUCK_SIM"|--duck-sim "$DUCK_SIM" --live "$DUCK_LIVE" --live-duck-camera "$DUCK_CAM" --live-duck-identity "$DUCK_IDENTITY"|' \
        -e 's|--dynamixel lockstep|--dynamixel lockstep --lockstep-live --wifi "ssid=$DUCK_WIFI_SSID,psk=$DUCK_WIFI_PSK" --wifi-fwd tcp:127.0.0.1:9443-:9443 --camera-feed "tcp:$DUCK_CAM"|' \
        -e 's|^\(  - \[duck.dynamixel, world.duck_bus, {baud: 1000000}\]\)$|\1\
  - [duck.console, world.duck_console, {baud: 1500000}]|' "$T" && rm -f "$T.bak"
    grep -q -- '--live "$DUCK_LIVE"' "$T" && grep -q 'world.duck_console' "$T" && grep -q -- '--lockstep-live' "$T" || { echo "$T: could not make it live" >&2; exit 2; }
    DUCK_LIVE=$LIVE
    echo "live: open http://$LIVE/ once the world is up (Ctrl-C stops the run)"
fi
export ASIMOV_TWIN SBC_EMU DUCK_SIM DUCK_IMAGE DUCK_IDENTITY DUCK_AT OUT ${BOTH:+CM5_FIX PI5_FIX} ${LIVE:+DUCK_LIVE DUCK_CAM DUCK_WIFI_SSID DUCK_WIFI_PSK}
T=$(cd "$(dirname "$T")" && pwd)/$(basename "$T")
(cd "$KERNEL_REPO" && uv run python tools/cosim/kernel.py "$T" --run-dir "$OUT/run" --overwrite)
