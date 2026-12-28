# BLOODFLIGHT

**An experimental open-source quadcopter flight-control stack written in [Blood](https://github.com/anomalyco/blood).**

> **Status: Experimental research and development (`BF-001`–`BF-006` host-complete, `BF-007` Track B in progress).** Not approved, certified, or validated for real-world flight. **No hardware or actuator output is enabled.**

BLOODFLIGHT explores memory-safe systems programming, deterministic execution, embedded computing, state estimation, and modular flight-control architecture.

## Confirmed Engineering Baseline

| Attribute | Decision |
| --- | --- |
| Airframe | Quadcopter (Quad-X planned) |
| Language | Blood (`toolchain: "0.0.25"`, `caps: []` on core) |
| Track A (Core) | Hardware-independent flight logic, verified on host |
| Track B (Embedded reference) | STM32H743 (ARM Cortex-M7, e.g., Nucleo-H743ZI2) |
| RTOS architecture | Apache NuttX RTOS (PX4-style separation) |
| Host dev & CI platforms | Linux (`x86_64` / `arm64`) and macOS 15+ (`arm64`) |
| License | Apache-2.0 (`LICENSE`) |

## Honest Technical Reality

Blood (`anomalyco/blood`, inspected at commit `a32e09a` / `v0.0.25`) compiles to native desktop targets and WebAssembly—it does **not** yet support bare-metal ARM Cortex-M (`thumbv7em-none-eabihf`) out of the box, and its ownership checker is pre-alpha with documented gaps.

BLOODFLIGHT therefore separates work into two tracks:

- **Track A — BloodFlight Core:** Flight algorithms, types, math, messaging, estimation, control, and safety supervision written in Blood and tested on Linux and macOS hosts.
- **Track B — BloodFlight Embedded:** Compiler target, ABI, runtime, linker, and Apache NuttX integration for STM32H743. Any temporary C or assembly boundary under `embedded/` is isolated, documented, and tracked for progressive elimination.

See [docs/CORTEX_M_FEASIBILITY.md](docs/CORTEX_M_FEASIBILITY.md) for the source-grounded analysis.

## Repository Structure

```text
bloodflight/
├── package.blood          # Root manifest (`caps: []`, pinned toolchain)
├── docs/                  # Vision, architecture, safety, feasibility, timing, roadmap
├── core/
│   ├── types/             # Vec3, Quaternion, Timestamp/Duration/Tick32, SI units
│   ├── math/              # Matrix3, interpolation (lerp/nlerp/slerp), low-pass filter
│   └── messaging/         # Typed headers/samples, static topics, fixed-capacity ring buffer
├── drivers/               # (BF-002+) Narrow sensor & actuator interfaces
├── estimation/            # (BF-003) Calibration, attitude, complementary filter, EKF
├── control/               # (BF-004) Cascaded controllers & control allocation
├── vehicle/               # (BF-004) Quad-X geometry & actuator mapping
├── safety/                # (BF-005) Supervisor, arming, failsafe, output_inhibit
├── middleware/            # (BF-002–005) Scheduler, parameters, event bus, watchdog
├── embedded/              # (Track B) STM32H743 + Apache NuttX HAL/startup/linker/runtime
├── simulation/            # Hardware-independent simulated sensors & vehicle models
├── verification/          # unit/, property/, model/, numerical/, timing/
├── tools/                 # Telemetry, log analyzer, benchmarks
└── examples/              # Host-side examples
```

## Quick Start (Host Validation)

Install the pinned Blood toolchain (`0.0.25`) on Linux or macOS:

```sh
sh -c "$(curl -fsSL https://blood-lang.org/install.sh)" -- --version 0.0.25
export PATH="$HOME/.blood/bin:$PATH"
blood --version
```

Then validate BF-001:

```sh
blood check
blood test
blood lint
```

## Host Microbenchmarks (`x86-64-v3`, `-O3`)

![BLOODFLIGHT host benchmark: Blood 0.0.25 vs C vs Rust on x86-64-v3](docs/assets/benchmark_x86_64_v3.png)

Track A (`caps: []`, zero heap) runs the full control tick (complementary filter + attitude error + 3-axis PID w/ D-term LPF + Quad-X mixer) in **90.2 ns (`f64`, ~11.1M ticks/s)** and **82.8 ns (`f32`, ~12.1M ticks/s)** on a single host `x86_64` core — within **~5–11%** of C (`clang 21 -O3`) and Rust (`rustc 1.96 -O3`). Full methodology, checksums, and scripts live in [tools/benchmark/README.md](tools/benchmark/README.md).

## Documentation

- [Vision](docs/VISION.md)
- [Architecture](docs/ARCHITECTURE.md)
- [Cortex-M7 Feasibility Report (BF-001)](docs/CORTEX_M_FEASIBILITY.md)
- [Flight Safety](docs/FLIGHT_SAFETY.md)
- [Control Systems & Coordinate Frames](docs/CONTROL_SYSTEMS.md)
- [Timing Model](docs/TIMING_MODEL.md)
- [Hardware Support](docs/HARDWARE_SUPPORT.md)
- [Roadmap (BF-001–BF-008)](docs/ROADMAP.md)

## Official References

- [Blood programming language](https://github.com/anomalyco/blood)
- [PX4 Autopilot](https://px4.io/)
- [ArduPilot](https://ardupilot.org/)
- [Apache NuttX](https://nuttx.apache.org/)
- [STM32 Nucleo-H743ZI2](https://www.st.com/en/evaluation-tools/nucleo-h743zi.html)

## Contributing & Security

See [CONTRIBUTING.md](CONTRIBUTING.md), [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md), and [SECURITY.md](SECURITY.md).
