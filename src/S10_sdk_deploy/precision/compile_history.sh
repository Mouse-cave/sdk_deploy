#!/usr/bin/env bash
# Optional historical comparisons, using the candidate's ONNX runtime and weights.
# Arguments are the roots of the extracted S10 SDK at R1, R2 and a build folder.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
sdk="$(cd "$here/.." && pwd)"
r1="$1"
r2="$2"
out="$3"
mkdir -p "$out"
case "$(uname -m)" in
  aarch64) arch=arm ;;
  x86_64) arch=x86 ;;
  *) echo 'Expected Linux AArch64 or x86_64.' >&2; exit 1 ;;
esac
ort="$sdk/third_party/onnxruntime/$arch"
check_header() {
  printf '%s  %s\n' "$2" "$1/precision/s10_level_walk.hpp" | sha256sum --check -
}
check_header "$r1" bf01af7bf59db8f820ec6308f7ee1a0610064943227682e28d8f39ca81d646e9
check_header "$r2" 0fd99406c18123a01bce17e97a8b49acab913df698f6eddf8d04f29d3ccf82e8
build_stream() {
  "${CXX:-c++}" -std=c++17 -O2 -Wno-deprecated-declarations "-DS10_LEVEL_WALK=$2" \
    -I"$1/run_policy" -I"$sdk/include/types" -I"$sdk/include/utils" \
    -I"$sdk/third_party/eigen" -I"$ort/include" "$here/policy_stream.cpp" \
    -L"$ort/lib" -Wl,-rpath,"$ort/lib" -lonnxruntime -pthread -ldl -o "$out/stream-$3"
}
build_stream "$r1" 1 R1
build_stream "$r2" 1 R2-SI
build_stream "$r2" 2 R2-POLICY
