# Timing & Scheduling Model

## Confirmed Runtime Baseline

- **Reference MCU:** STM32H743 (ARM Cortex-M7, up to 480 MHz, FPv5-D16 double-precision FPU, TCM RAM for deterministic low-jitter code/data).
- **RTOS Architecture:** Apache NuttX RTOS (chosen for PX4-style separation between board drivers, middleware, estimators, controllers, and actuator output).
- **Host Validation:** Deterministic tick-driven simulation on Linux and macOS (no wall-clock dependency in core algorithms).

## Monotonic Time Representation

- **Unit:** Microseconds (`us`) stored as unsigned 64-bit integer (`u64`) in `core/types/timestamps.blood`.
- **Range:** `2^64 - 1` microseconds ≈ **584,542 years** before natural rollover, eliminating routine 32-bit `u32` (≈ 71.6 minute) timer wraparound hazards in core logic.
- **Explicit Wraparound Arithmetic:** Because hardware timers (e.g., 32-bit timers) and synthetic boundary tests still wrap at integer maximums, `Timestamp` exposes:
  - Wrapping-safe modular difference (`wrapping_elapsed_us`) when measuring intervals known to be shorter than half the counter period (`i64` / `u64` half-range rule).
  - Checked/saturating advance and comparison helpers with explicit validity results for out-of-order timestamps.
- **No Wall-Clock Leakage:** Core modules accept `Timestamp` values as inputs rather than calling OS clocks directly.

## Target Execution Rate Budget (Design Target, Unmeasured Until BF-007)

| Loop / Domain | Target Rate | Period | Priority Class | Notes |
| --- | --- | --- | --- | --- |
| IMU Acquisition & Timestamping | 1–4 kHz | 250–1000 µs | Highest | Driven by hardware data-ready / DMA in Track B |
| Inner Rate Controller & Allocation | 1 kHz (initial target) | 1000 µs | Critical | Bounded WCET, zero heap allocation, gated by `safety/` |
| Attitude Estimation | 250–1000 Hz | 1–4 ms | High | Consumes timestamped IMU samples from ring buffer |
| Safety Supervisor & Watchdog | 100–1000 Hz | 1–10 ms | Critical | Independent output-inhibit authority |
| Altitude / Position Loops | 50–100 Hz | 10–20 ms | Medium | Outer loops; degraded gracefully on sensor loss |
| Telemetry / Logging / CLI | 10–50 Hz | 20–100 ms | Low | Non-blocking ring-buffer drain; never blocks control |

## Determinism Rules on Critical Paths

1. No dynamic heap allocation inside acquisition, estimation, control, allocation, or safety loops.
2. No blocking mutex waits, filesystem I/O, or unbounded retries in the rate loop.
3. Bounded fixed-capacity ring buffers between producers and consumers with explicit overflow accounting.
4. All latency and WCET budgets are **unverified design targets** until benchmarked on actual STM32H743 hardware under `verification/timing/`.
