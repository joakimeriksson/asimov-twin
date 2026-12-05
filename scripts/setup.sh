#!/bin/sh
# One-time (and re-runnable) setup for asimov-twin: every clone and checkout the phases need.
# Run it yourself, outside Claude's sandbox (the sandbox blocks git from writing .git/config):
#
#   sh scripts/setup.sh            # everything
#   sh scripts/setup.sh --no-linux # skip the two kernel-source checkouts (the slowest part)
#
# Idempotent: an existing clone is fetched and updated, never deleted (except the API-fetched,
# .git-less external/asimov-1 and external/ugv-rover-twin, which become real clones).
#
# What it does:
#   1. git init this repository (if it is not one yet)
#   2. ../sbc-emu: fetch, fast-forward main if clean, add the phase-1 worktree ../sbc-emu-radxa-cm5
#   3. external/asimov-1: sparse clone (README, electrical/, sim-model/ with meshes) at the pinned commit
#   4. external/ugv-rover-twin: the sister project (structure reference)
#   5. external/encos/: the community ENCOS driver (with ENCOS's protocol manual) and the CAN decoder
#   6. external/linux: mainline, sparse: the drivers and device trees phases 1-5 model registers from
#   7. external/linux-rpi: raspberrypi/linux rpi-6.12.y, sparse: the Pi 5 / RP1 drivers and DTs (phase 8)
#   8. .venv: Python with mujoco, numpy, python-can (phase 6)
#   9. checks for host tools (cargo, dtc, ...)
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
ext=$here/external
work=$(dirname "$here")
LINUX=1
for a in "$@"; do
    case $a in
        --no-linux) LINUX=0 ;;
        *) echo "unknown option: $a" >&2; exit 2 ;;
    esac
done

ASIMOV1_SHA=8706ae89295b99c15a0d1a02eb2e5c9e77090718
LINUX_REF=master            # mainline: the CM5 DT (7.0+) and current drivers
RPI_REF=rpi-6.12.y          # Raspberry Pi OS's kernel branch

step() { printf '\n==> %s\n' "$*"; }
warn() { printf '    WARNING: %s\n' "$*"; }

# clone_sparse DIR URL REF PATTERN...  (blobless, no-cone sparse patterns, depth 1 for branches)
clone_sparse() {
    dir=$1 url=$2 ref=$3; shift 3
    if [ -d "$dir/.git" ]; then
        git -C "$dir" sparse-checkout set --no-cone "$@"
        git -C "$dir" fetch --depth 1 origin "$ref"
        git -C "$dir" checkout -q --detach FETCH_HEAD
    else
        rm -rf "$dir"
        git clone -q --filter=blob:none --no-checkout --depth 1 --branch "$ref" "$url" "$dir"
        git -C "$dir" sparse-checkout set --no-cone "$@"
        git -C "$dir" checkout -q
    fi
    echo "    $dir @ $(git -C "$dir" rev-parse --short HEAD)"
}

# clone_plain DIR URL  (shallow, default branch)
clone_plain() {
    dir=$1 url=$2
    if [ -d "$dir/.git" ]; then
        git -C "$dir" pull -q --ff-only
    else
        rm -rf "$dir"
        git clone -q --depth 1 "$url" "$dir"
    fi
    echo "    $dir @ $(git -C "$dir" rev-parse --short HEAD)"
}

mkdir -p "$ext"

step "1. asimov-twin as a git repository"
if git -C "$here" rev-parse --git-dir >/dev/null 2>&1; then
    echo "    already a repository"
else
    git -C "$here" init -q -b main && echo "    initialised (nothing committed)"
fi

step "2. sbc-emu"
sbc=$work/sbc-emu
if [ -d "$sbc/.git" ]; then
    git -C "$sbc" fetch -q --prune origin
    branch=$(git -C "$sbc" rev-parse --abbrev-ref HEAD)
    if [ "$branch" = main ] && [ -z "$(git -C "$sbc" status --porcelain --untracked-files=no)" ]; then
        git -C "$sbc" merge -q --ff-only origin/main && echo "    main fast-forwarded to $(git -C "$sbc" rev-parse --short HEAD)"
    else
        warn "sbc-emu is on '$branch' or has local changes; not touching it (origin/main is $(git -C "$sbc" rev-parse --short origin/main))"
    fi
    wt=$work/sbc-emu-radxa-cm5
    if [ -d "$wt" ]; then
        echo "    worktree $wt exists ($(git -C "$wt" rev-parse --abbrev-ref HEAD))"
    elif git -C "$sbc" show-ref -q --verify refs/heads/claude/radxa-cm5; then
        git -C "$sbc" worktree add -q "$wt" claude/radxa-cm5 && echo "    worktree $wt on existing claude/radxa-cm5"
    else
        git -C "$sbc" worktree add -q "$wt" -b claude/radxa-cm5 origin/main && echo "    worktree $wt on new branch claude/radxa-cm5 from origin/main"
    fi
else
    git clone -q https://github.com/joakimeriksson/sbc-emu.git "$sbc"
    echo "    cloned $sbc; re-run to add the worktree"
fi

step "3. asimov-1 (sparse; the mechanical CAD is skipped)"
d=$ext/asimov-1
if [ -d "$d/.git" ]; then
    git -C "$d" fetch -q origin
else
    rm -rf "$d"          # the .git-less copy scripts/fetch-asimov-1.sh made
    GIT_LFS_SKIP_SMUDGE=1 git clone -q --filter=blob:none --no-checkout \
        https://github.com/menloresearch/asimov-1.git "$d"
fi
git -C "$d" sparse-checkout set --no-cone /README.md /electrical/ /sim-model/
GIT_LFS_SKIP_SMUDGE=1 git -C "$d" checkout -q --detach "$ASIMOV1_SHA"
echo "$ASIMOV1_SHA" > "$d/TREE_SHA"
echo "    $d @ $(git -C "$d" rev-parse --short HEAD) (pinned; origin/main is $(git -C "$d" rev-parse --short origin/main))"

step "4. ugv-rover-twin"
clone_plain "$ext/ugv-rover-twin" https://github.com/joakimeriksson/ugv-rover-twin.git

step "5. ENCOS protocol sources"
mkdir -p "$ext/encos"
clone_plain "$ext/encos/s100-encos-control" https://github.com/yujiuyeguo/s100-encos-control.git
clone_plain "$ext/encos/ENCOS-CAN-Decoder" https://github.com/miles-p/ENCOS-CAN-Decoder.git

if [ "$LINUX" = 1 ]; then
    step "6. mainline Linux ($LINUX_REF, sparse)"
    clone_sparse "$ext/linux" https://git.kernel.org/pub/scm/linux/kernel/git/torvalds/linux.git "$LINUX_REF" \
        /drivers/spi/spi-rockchip.c \
        /drivers/gpio/gpio-rockchip.c \
        /drivers/pinctrl/pinctrl-rockchip.c /drivers/pinctrl/pinctrl-rockchip.h \
        /drivers/i2c/busses/i2c-rk3x.c \
        /drivers/net/can/spi/mcp251xfd/ \
        /drivers/net/can/dev/ \
        /drivers/iio/imu/st_lsm6dsx/ \
        /drivers/net/ethernet/stmicro/stmmac/dwmac-rk.c \
        /drivers/misc/rp1/ /drivers/clk/clk-rp1.c \
        /drivers/pinctrl/pinctrl-rp1.c \
        /drivers/pci/controller/pcie-brcmstb.c \
        /arch/arm64/boot/dts/rockchip/rk3588s-radxa-cm5.dtsi \
        /arch/arm64/boot/dts/rockchip/rk3588s-radxa-cm5-io.dts \
        '/arch/arm64/boot/dts/rockchip/rk3588-base*' \
        '/arch/arm64/boot/dts/rockchip/rk3588s.dtsi' \
        '/arch/arm64/boot/dts/rockchip/rockchip-pinconf.dtsi' \
        '/arch/arm64/boot/dts/broadcom/bcm2712*' '/arch/arm64/boot/dts/broadcom/rp1*' \
        /include/dt-bindings/ \
        /Documentation/devicetree/bindings/net/can/microchip,mcp2518fd.yaml \
        /Documentation/devicetree/bindings/spi/spi-rockchip.yaml \
        /Documentation/devicetree/bindings/gpio/rockchip,gpio-bank.yaml

    step "7. Raspberry Pi kernel ($RPI_REF, sparse)"
    clone_sparse "$ext/linux-rpi" https://github.com/raspberrypi/linux.git "$RPI_REF" \
        '/arch/arm64/boot/dts/broadcom/bcm2712*' '/arch/arm64/boot/dts/broadcom/rp1*' \
        /arch/arm64/boot/dts/overlays/README \
        /drivers/mfd/rp1.c /drivers/clk/clk-rp1.c /drivers/pinctrl/pinctrl-rp1.c \
        /drivers/pci/controller/pcie-brcmstb.c \
        /drivers/net/ethernet/cadence/ \
        /drivers/irqchip/irq-bcm2712-mip.c \
        /drivers/mmc/host/sdhci-brcmstb.c \
        /drivers/spi/spi-dw-core.c /drivers/spi/spi-dw-mmio.c /drivers/spi/spi-dw.h \
        '/drivers/i2c/busses/i2c-designware*' \
        /drivers/pwm/pwm-rp1.c \
        /include/dt-bindings/
fi

step "8. Python environment (.venv)"
if command -v uv >/dev/null 2>&1; then
    [ -d "$here/.venv" ] || uv venv -q "$here/.venv"
    VIRTUAL_ENV=$here/.venv uv pip install -q mujoco numpy python-can
else
    [ -d "$here/.venv" ] || python3 -m venv "$here/.venv"
    "$here/.venv/bin/pip" install -q --upgrade pip mujoco numpy python-can
fi
"$here/.venv/bin/python" -c 'import mujoco, numpy, can; print("    mujoco", mujoco.__version__, "numpy", numpy.__version__, "python-can", can.__version__)'

step "9. host tools"
for t in cargo rustup dtc python3; do
    if command -v "$t" >/dev/null 2>&1; then echo "    $t: $(command -v "$t")"
    else
        case $t in
            dtc) warn "dtc missing (phase 3 compiles mcb-io.dts): brew install dtc" ;;
            *) warn "$t missing" ;;
        esac
    fi
done
rustup target list --installed 2>/dev/null | grep -q wasm32-unknown-unknown \
    || warn "wasm32-unknown-unknown target missing (sbc-emu's pre-push wasm check): rustup target add wasm32-unknown-unknown"

step "check: hardware map"
"$here/.venv/bin/python" -I "$here/scripts/hwmap.py" --check | tail -1

cat <<EOF

Done. One more thing for Claude to work in sbc-emu: its sandbox can only write inside
$here. Either start Claude from $work, or add these to the sandbox's writable
directories (/config or settings.json):
    $work/sbc-emu
    $work/sbc-emu-radxa-cm5
EOF
