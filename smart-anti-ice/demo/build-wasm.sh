#!/usr/bin/env sh
set -eu
cd "$(dirname "$0")"
clang++ --target=wasm32 -std=c++17 -Os -nostdlib -I../firmware/include \
  -Wl,--no-entry -Wl,--strip-all \
  -Wl,--export=restart -Wl,--export=configure -Wl,--export=sample \
  -Wl,--export=request -Wl,--export=tick -Wl,--export=state -Wl,--export=heating \
  controller-wasm.cpp -o controller.wasm
