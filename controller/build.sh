#!/bin/sh
# Build the stand-still controller for the board (static aarch64 Linux, no libc) and its command
# file, into out/controller/.
set -eu
cd "$(dirname "$0")/.."
mkdir -p out/controller
"$(rustup which rustc)" --edition 2024 --target aarch64-unknown-linux-gnu -C panic=abort -C opt-level=2 \
    -C linker=rust-lld -C linker-flavor=ld.lld -C link-arg=-static -C relocation-model=static \
    controller/standstill.rs -o out/controller/standstill
uv run --project bridge python -m controller.frames > out/controller/standstill.txt
