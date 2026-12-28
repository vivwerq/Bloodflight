# BLOODFLIGHT Architecture

## Five Architectural Principles

1. **Hardware-independent core:** Flight algorithms (`core/`, `estimation/`, `control/`, `vehicle/`, `safety/`, `middleware/`) have zero knowledge of STM32 registers, NuttX syscalls, or host OS APIs. Enforced in `package.blood` via `caps: []`.
2. **Deterministic data flow:** Modules exchange typed messages carrying monotonic timestamps (`Timestamp`), sequence numbers, and explicit `SampleValidity` flags through fixed-capacity ring buffers (`ImuRingBuffer`, capacity 32). Zero dynamic allocation or blocking operations on the critical path.
3. **Separate control from safety supervision:** `control/` computes *desired* commands only. `safety/` independently owns arming state, sensor health, failsafe transitions, and fail-closed `output_inhibit` gating.
4. **Explicit hardware capabilities:** Sensor reads, timers, telemetry links, and actuator outputs sit behind narrow interfaces implemented separately for host simulation (`simulation/`) and hardware targets (`embedded/`).
5. **Test every important mathematical component:** Unit tests (`verification/unit/`), numerical edge-case tests (`verification/numerical/`), and deterministic `std.Tape` property tests (`verification/property/`) validate invariants on host before embedded integration. These tests complement—and never replace—independent review and physical hardware testing.

## Layered Dependency Graph

```mermaid
flowchart TD
    Sim["simulation/ (Host Sensor/Vehicle Models)"] --> Core["core/ (types, math, messaging)"]
    Emb["embedded/ (Track B: STM32H743 + NuttX HAL)"] --> Drv["drivers/ (Narrow Hardware Interfaces)"]
    Drv --> Core
    Est["estimation/ (Calibration, Attitude, EKF)"] --> Core
    Ctrl["control/ (Rate, Attitude, Allocation)"] --> Est
    Ctrl --> Veh["vehicle/ (Quad-X Geometry)"]
    Ctrl --> Core
    Safety["safety/ (Supervisor, Arming, Failsafe, Output Inhibit)"] --> Est
    Safety --> Core
    Safety --> Gate["Actuator Output Gate (Fail-Closed)"]
    Ctrl --> Gate
    Mw["middleware/ (Scheduler, Params, Watchdog, Event Bus)"] --> Core
```

## Track Separation

- **Track A (`bloodflight.core.*`, `simulation/`, `verification/`):** Pure Blood, zero host capabilities (`caps: []`), zero dynamic allocation on critical paths, validated on Linux and macOS.
- **Track B (`embedded/`):** Investigates and builds the `thumbv7em-none-eabihf` compiler target, runtime, linker scripts, Apache NuttX integration, and STM32H743 (Nucleo-H743ZI2) board support. Temporary C/assembly boundaries stay isolated and documented.

## BF-001 Module Map

| Module | Namespace | Purpose |
| --- | --- | --- |
| `core/types/vectors.blood` | `bloodflight.core.types` | `Vec3`, `MathError`, overflow-safe `try_normalize` |
| `core/types/quaternions.blood` | `bloodflight.core.types` | Hamilton `Quaternion` (FRD->NED), safe inverse/rotation |
| `core/types/timestamps.blood` | `bloodflight.core.types` | `Timestamp` (`u64` µs), `Duration`, `Tick32` wraparound |
| `core/types/units.blood` | `bloodflight.core.types` | `SampleValidity`, `AngularVelocity`, `Acceleration`, `LinearVelocity`, `Radians` |
| `core/math/matrix.blood` | `bloodflight.core.math` | Row-major `Matrix3`, checked inverse, Shepperd `to_quaternion` |
| `core/math/interpolation.blood` | `bloodflight.core.math` | `clamp_f64`, `lerp_f64`, `lerp_vec3`, `nlerp`, `slerp` |
| `core/math/filters.blood` | `bloodflight.core.math` | `FirstOrderLpf`, `compute_lpf_alpha` |
| `core/messaging/messages.blood` | `bloodflight.core.messaging` | `MessageHeader`, `ImuSample`, `BaroSample`, `MagSample`, `ActuatorCommandPlaceholder` |
| `core/messaging/topics.blood` | `bloodflight.core.messaging` | Static `TopicId` catalog and freshness budgets |
| `core/messaging/ring_buffer.blood` | `bloodflight.core.messaging` | Zero-alloc fixed-capacity `ImuRingBuffer` (32 slots) |
| `simulation/sensor_model/sim_source.blood` | `bloodflight.simulation` | Deterministic simulated IMU source (no OS clock) |
