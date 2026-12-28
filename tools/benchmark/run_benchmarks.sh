#!/usr/bin/env sh
set -eu

REPO_ROOT=$(CDPATH='' cd -- "$(dirname -- "$0")/../.." && pwd)
TMP_DIR=$(mktemp -d "${TMPDIR:-/tmp}/bloodflight-bench.XXXXXX")
trap 'rm -rf -- "$TMP_DIR"' EXIT

CPU_FLAG="x86-64-v3"
if [ "$(uname -m)" = "arm64" ] || [ "$(uname -m)" = "aarch64" ]; then
    CPU_FLAG="native"
fi

PIN=""
if command -v taskset >/dev/null 2>&1; then
    PIN="taskset -c 0"
fi

echo "Building baseline and v2 optimized benchmarks ($CPU_FLAG)..."
clang -O3 "-march=$CPU_FLAG" "$REPO_ROOT/tools/benchmark/c_bench.c" -lm -o "$TMP_DIR/c_bench"
clang -O3 "-march=$CPU_FLAG" "$REPO_ROOT/tools/benchmark/c_bench_opt.c" -lm -o "$TMP_DIR/c_bench_opt"
rustc -C opt-level=3 -C "target-cpu=$CPU_FLAG" "$REPO_ROOT/tools/benchmark/rust_bench.rs" -o "$TMP_DIR/rust_bench"
rustc -C opt-level=3 -C "target-cpu=$CPU_FLAG" "$REPO_ROOT/tools/benchmark/rust_bench_opt.rs" -o "$TMP_DIR/rust_bench_opt"
(cd "$REPO_ROOT/tools/benchmark/blood_bench" && blood build -o "$TMP_DIR/blood_bench")
(cd "$REPO_ROOT/tools/benchmark/blood_bench_opt" && blood build -o "$TMP_DIR/blood_bench_opt")

echo "--- baseline (single run) ---"
echo "lang,workload,iters,ns_per_op,mops_per_sec,checksum"
$PIN "$TMP_DIR/blood_bench"
$PIN "$TMP_DIR/c_bench"
$PIN "$TMP_DIR/rust_bench"

echo "--- v2 optimized (5-trial median,min,max) ---"
echo "lang,workload,iters,median_ns,min_ns,max_ns,checksum"
$PIN "$TMP_DIR/blood_bench_opt"
$PIN "$TMP_DIR/c_bench_opt"
$PIN "$TMP_DIR/rust_bench_opt"

echo "--- section sizes ---"
size "$TMP_DIR/blood_bench_opt" "$TMP_DIR/c_bench_opt" "$TMP_DIR/rust_bench_opt" || true
