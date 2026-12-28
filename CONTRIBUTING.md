# Contributing to BLOODFLIGHT

Thank you for your interest in contributing to BLOODFLIGHT!

## Project Principles

Every contribution must uphold five architectural rules:

1. **Hardware-independent core:** Flight algorithms (`core/`, `estimation/`, `control/`, `vehicle/`, `safety/`, `middleware/`) must not depend on MCU-specific registers, RTOS calls, or desktop OS APIs.
2. **Deterministic data flow:** No uncontrolled heap allocations or blocking calls on the critical control path. Fixed-capacity structures must state explicit capacity and failure behavior.
3. **Separate control from safety supervision:** Controllers compute desired outputs; `safety/` independently gates whether outputs are permitted.
4. **Explicit hardware capabilities:** Isolate sensors, timers, communication, and actuators behind narrow capability/interface boundaries.
5. **Blood-first implementation:** Core flight-control logic is written in Blood. Temporary C or assembly boundaries under `embedded/` must be minimal, isolated, documented, and tracked for elimination where feasible.

## Development Environment

- **Primary hosts:** Linux (`x86_64` / `arm64`) and macOS (`arm64`), matching supported Blood toolchains and CI.
- **Reference embedded target (Track B):** STM32H743 (ARM Cortex-M7, e.g., Nucleo-H743ZI2) with Apache NuttX RTOS architecture.
- **Toolchain:** Install the pinned Blood toolchain version documented in `README.md` (currently validated against `blood 0.0.25`).

## Pull Request Workflow

1. Fork and branch from `main`.
2. Keep changes focused and modular. State which track (`Track A: Core` or `Track B: Embedded`) and milestone (`BF-00x`) your change advances.
3. Run verification on the host (`blood check` and `blood test`).
4. For numerical or state-machine changes, add unit tests covering normal behavior, boundary conditions, and invalid inputs (`NaN`, `Inf`, zero vectors, overflow/wraparound, full buffers).
5. For `embedded/` changes, document any C/assembly boundary, target assumptions, and linker/runtime requirements.
6. Update relevant documentation under `docs/` when architecture, timing, or safety invariants change.

## Licensing

By contributing to BLOODFLIGHT, you agree that your contributions will be licensed under the Apache License, Version 2.0 (`LICENSE`). Do not submit code from incompatible licenses or without verifying upstream provenance.
