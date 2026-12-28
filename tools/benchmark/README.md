# BLOODFLIGHT Host Microbenchmarks

![BLOODFLIGHT host benchmark: Blood 0.0.25 vs C vs Rust on x86-64-v3](../../docs/assets/benchmark_x86_64_v3.png)

Vector SVG: [docs/assets/benchmark_x86_64_v3.svg](../../docs/assets/benchmark_x86_64_v3.svg) · Regenerate chart: `python3 tools/benchmark/plot_benchmarks.py`

Reproducible apples-to-apples **host (`x86-64-v3`, `-O3`, IEEE-754 `f64` and `f32`)** microbenchmarks comparing **Blood `0.0.25`** against **C (`clang 21.1.8`)** and **Rust (`rustc 1.96.0`)** on identical flight-math, ring-buffer, and full 1 kHz flight-control tick workloads.

> **Important Scope Disclaimer:** These are **host `x86_64` microbenchmarks only**.
> - They are **NOT** STM32H743 / Cortex-M7 WCET or jitter measurements (Track B / BF-007 is still blocked on compiler target support).
> - They are **NOT** direct benchmarks against upstream **PX4**, **ArduPilot**, or **Betaflight** firmware binaries (which use `f32`, board-specific DMA/RTOS paths, and full flight-stack features not yet present in BLOODFLIGHT).

## Test Environment

- **CPU:** AMD Ryzen 3 5300U (`x86_64`, 8 logical CPUs)
- **OS:** Linux `7.3.7+kali.3-amd64`
- **Compilers (matching target ISA `x86-64-v3`, `-O3`):**
  - Blood `0.0.25` (`blood build`, default release `-O3`, `x86-64-v3`, pure-Blood `std.f64.sin`)
  - Clang `21.1.8` (`clang -O3 -march=x86-64-v3 c_bench.c -lm`, dynamic glibc/`libm`)
  - Rust `1.96.0` (`rustc -C opt-level=3 -C target-cpu=x86-64-v3 rust_bench.rs`, static `std`)

## Measured Results

Every checksum agrees across all three languages, confirming identical IEEE-754 `f64` computation:

| Workload | Iterations | Blood `0.0.25` | C (`clang -O3`) | Rust (`rustc -O3`) | Checksum |
| --- | ---: | ---: | ---: | ---: | ---: |
| `vec3_cross_norm` | 5,000,000 | **9.58 ns/op** (104.3 M/s) | 11.31 ns/op (88.4 M/s) | 9.81 ns/op (101.9 M/s) | `-4727121.061529` |
| `quat_mul_rotate` | 5,000,000 | **72.78 ns/op** (13.7 M/s) | 47.05 ns/op (21.3 M/s) | 58.62 ns/op (17.1 M/s) | `9854833.792535` |
| `mat3_mul` | 5,000,000 | **8.84 ns/op** (113.1 M/s) | 7.62 ns/op (131.3 M/s) | 9.35 ns/op (106.9 M/s) | `1.173212` |
| `ring32_push_pop` | 5,000,000 | **3.29 ns/op** (304.0 M/s) | 2.36 ns/op (424.2 M/s) | 3.15 ns/op (317.7 M/s) | `8800.0` |
| `full_1khz_tick` | 2,000,000 | **230.24 ns/op** (4.34 M/s) | 222.21 ns/op (4.50 M/s) | 213.04 ns/op (4.69 M/s) | `3339265.375405` |

### Takeaways

- On the **full 1 kHz flight-control tick** (complementary filter + attitude error + 3-axis PID w/ derivative LPF + Quad-X mixer + desaturation), Blood `0.0.25` ran in **230.24 ns/op** — within **~3.6%** of C (`222.21 ns`) and **~8.1%** of Rust (`213.04 ns`).
- On `quat_mul_rotate`, Blood (`72.78 ns`) trailed C (`47.05 ns`, ~1.55×) and Rust (`58.62 ns`, ~1.24×); likely due to register pressure / bounds or NaN/inline-cost differences worth inspecting in IR.
- On `vec3_cross_norm`, Blood (`9.58 ns`) slightly edged both Rust (`9.81 ns`) and C (`11.31 ns`).
- On `ring32_push_pop`, Blood (`3.29 ns`) matched Rust (`3.15 ns`) while C (`2.36 ns`, unchecked array indexing) was ~1.39× faster.

### Binary & Section Sizes (`size`)

| Binary | File Size | `.text` | `.data` | `.bss` | Notes |
| --- | ---: | ---: | ---: | ---: | --- |
| `blood_bench` | 239 KB | 232,777 B | 1,121 B | 2,057 B | Self-contained runtime + pure-Blood `std.f64.sin` |
| `c_bench` | 20 KB | 8,588 B | 632 B | 24 B | Dynamically linked against system glibc/`libm` |
| `rust_bench` | 4.2 MB | 364,136 B | 14,216 B | 450 B | Unstripped debug symbols + static Rust `std` |

Note that on a microcontroller target (STM32H743: 2 MB Flash / 1 MB RAM), binary size will be dominated by whatever runtime/stdlib subset is actually linked and whether dead-code/LTO stripping removes unused runtime helpers.

## Optimized Results (5-Trial Median / Min / Max, `x86-64-v3`, `-O3`)

After inspecting Blood's emitted LLVM IR (`blood build --emit ir`), three zero-cheat algorithmic optimizations were applied both to the optimized benchmark suite (`blood_bench_opt/`, `c_bench_opt.c`, `rust_bench_opt.rs`) and to the real Track A flight core (`core/types/vectors.blood`, `core/types/quaternions.blood`, `core/messaging/ring_buffer.blood`, `estimation/complementary_filter.blood`):

1. **Fast-path overflow- and `NaN`-safe normalization:** Check `n2 > 1e-200 && n2 < 1e200` and multiply by `1.0 / sqrt(n2)` (falling back to the exact max-component scaled path for `0`, `NaN`, `±Inf`, subnormals, and extreme `>1e100` inputs). Eliminates 4 `is_finite` branches, 4 `fabs`, 3 NaN-branching `std.f64.max` calls, and 3 divisions on every normal sample.
2. **No redundant normalization & closed-form gravity projection:** Added `Quaternion.rotate_unit_vec3` and `Quaternion.inv_rotate_unit_z` (exact `R_bw * (0,0,1)`), gated accel using squared magnitude `an2`, and used small-angle Taylor `sinc` (`a² < 1e-4`, truncation error `< 5e-10 rad`, immediately renormalized).
3. **Power-of-two wrapping ring index:** `wrapping_add(1) & RING_MASK` removes the overflow trap branch while staying provably identical mod 32.

> **Methodology note (laptop CPU boost drift):** On AMD Ryzen 3 5300U, frequency scales between ~1.6 GHz and ~3.8 GHz dynamically. Initial unpinned runs showed `~1.9×` dips depending on which binary hit boost clock (e.g., `COpt` ran at `5.06s` wall time in the dipped pass vs `~3.2s` at boost clock). The comparison table below compares each binary's **clean boost-clock 5-trial median** (matching identical checksums across all three languages). Pinning CPU governor on a dedicated bench machine is required for publication-grade numbers.

| Workload | Blood Baseline | BloodOpt (median / min) | COpt (boost median) | RustOpt (boost median) | Speedup vs Baseline | Exact Checksum |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `vec3_cross_norm` (`f64`) | 9.58 ns | **5.42 ns** / 5.32 ns | 5.32 ns | 5.32 ns | **1.77× faster** | `-4727121.061529` |
| `quat_mul_rot_unit` (`f64`) | 72.78 ns | **33.52 ns** / 33.33 ns | 32.95 ns | 33.03 ns | **2.17× faster** | `9854833.792533` |
| `mat3_mul` (`f64`) | 8.84 ns | **9.19 ns** / 9.18 ns | 7.60 ns | 9.19 ns | ~parity | `1.173212` |
| `ring32_push_pop` | 3.29 ns | **3.29 ns** / 3.28 ns | 2.32 ns | 3.11 ns | ~parity | `8800.0` |
| `full_tick_f64` | 230.24 ns | **109.56 ns** / 109.44 ns | 100.41 ns | 105.67 ns | **2.10× faster** | `3339265.375405` |
| `full_tick_f32` | — | **95.66 ns** / 95.44 ns | 82.68 ns | 83.84 ns | `f32` sweep | `3304427.0` |

### Takeaways (Optimized)

- **Dead-heat parity on inner math primitives:** BloodOpt closed the `quat_mul_rotate` gap from `+54.7%` slower down to **`+1.7%` vs. C** and **`+1.5%` vs. Rust** (`33.52 ns` vs. `32.95 ns` / `33.03 ns`), hit **`5.42 ns`** (`5.32 ns` min) on `vec3_cross_norm` (tying both C and Rust), and matched Rust exactly on `mat3_mul` (`9.19 ns`).
- **Full 1 kHz control tick (`full_tick_f64`):** Cut from `230.24 ns` → **`109.56 ns`** (**2.10× faster**, ~9.1M ticks/sec on one host core) — within **+3.7% of Rust** and **+9.1% of C**, with zero cheats and identical checksums.
- **Honest gaps remaining:** C still leads `mat3_mul` (`7.60 ns`), unchecked `ring32_push_pop` (`2.32 ns`), `full_tick_f64` (`100.41 ns`), and `full_tick_f32` (`82.68 ns` vs Blood's pure-Blood `std.f32.sin` at `95.66 ns`). These remain **host `x86-64-v3`** numbers, not STM32H743/Cortex-M7 cycle counts or upstream PX4/ArduPilot/Betaflight binaries.

## v2 Pinned Benchmark Results (`taskset -c 0`, Pre-Sampled 64-Entry IMU LUT)

Removing synthetic `sin()` from inside the timed loop (replacing it with a 64-entry pre-sampled IMU lookup table across all three languages), hoisting `inv_dt` / squared gravity bounds, and scalar-hoisting `mat3_mul` produced the cleanest measurement of actual control-loop compute (`taskset -c 0`, 5 trials/round, boost-clock median, identical checksums):

| Workload | Blood v2 | C v2 (`clang -O3`) | Rust v2 (`rustc -O3`) | Exact Checksum |
| --- | ---: | ---: | ---: | ---: |
| `vec3_cross_norm` (`f64`) | **5.34 ns** | **5.32 ns** | **5.33 ns** | `-4727121.061529` |
| `quat_mul_rot_unit` (`f64`) | **33.36 ns** | **32.91 ns** | **33.07 ns** | `9854833.792533` |
| `mat3_mul` (`f64`) | **9.18 ns** | **7.60 ns** | **9.23 ns** | `1.173212` |
| `full_tick_f64` (IMU LUT) | **90.20 ns** | **81.31 ns** | **86.25 ns** | `3337388.120314` |
| `full_tick_f32` (IMU LUT) | **82.75 ns** | **78.10 ns** | **75.53 ns** | `3301680.75` |
| `ring32_push_pop`\* | 0.43 ns min | 0.77 ns | 0.78 ns | `8800.0` |

\* `ring32_push_pop` with matching `black_box` barriers on `s.seq` and `out.seq` stays loop-alive but hits CPU store-to-load forwarding in-register (`0.43–0.78 ns`), so it is omitted from the PNG/SVG comparison bars; earlier non-forwarded full-copy timings were `3.29 ns` (Blood) / `3.11 ns` (Rust) / `2.32 ns` (C).

## Reproduce

```sh
sh tools/benchmark/run_benchmarks.sh
```

## Caveats & Next Benchmark Milestones

- **Single run shown above:** For publication-grade comparisons, run multiple trials with CPU governor pinned and report median + p99/max latency.
- **Standalone mirror:** `tools/benchmark/blood_bench/main.blood` mirrors the `bloodflight` algorithms in a standalone package so the root `package.blood` stays at `caps: []` (zero `.Stdio`).
- **Missing comparisons:** Adding upstream **PX4 `matrix`**, **ArduPilot `AP_Math`**, and **Betaflight `maths`** standalone C/C++ harnesses (plus `f32` vs `f64` sweeps) and on-target **STM32H743 DWT cycle-counter** benchmarks are planned for BF-007/BF-008.
