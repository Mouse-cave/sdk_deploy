#!/usr/bin/env bash
# Compile file/pipe tests only. Nothing here starts a ROS node.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
sdk="$(cd "$here/.." && pwd)"
out="$1"
mkdir -p "$out"
case "$(uname -m)" in
  aarch64) arch=arm ;;
  x86_64) arch=x86 ;;
  *) echo 'Use Linux AArch64 or x86_64 for the bundled runtime.' >&2; exit 1 ;;
esac
for mode in OFF SI POLICY PRISTINE; do
  base="$sdk"
  flags=()
  case "$mode" in
    PRISTINE)
      if [[ -z "${ORIGINAL_S10_ROOT:-}" ]]; then continue; fi
      base="$ORIGINAL_S10_ROOT" ;;
    SI) flags=(-DS10_LEVEL_WALK=1) ;;
    POLICY) flags=(-DS10_LEVEL_WALK=2) ;;
  esac
  ort="$sdk/third_party/onnxruntime/$arch"
  "${CXX:-c++}" -std=c++17 -O2 -Wno-deprecated-declarations \
    -I"$base/run_policy" -I"$base/include/types" -I"$base/include/utils" \
    -I"$sdk/third_party/eigen" -I"$ort/include" "${flags[@]}" \
    "$here/policy_stream.cpp" -L"$ort/lib" -Wl,-rpath,"$ort/lib" \
    -lonnxruntime -pthread -ldl -o "$out/stream-$mode"
done
