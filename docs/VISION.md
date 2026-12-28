# BLOODFLIGHT Vision

## Mission

BLOODFLIGHT is an experimental open-source quadcopter flight-control stack written in **Blood**, targeting microcontroller hardware.

The goal is a serious, modular, safety-oriented embedded systems project—not a quick demonstration that spins a motor on a bench.

## Core Thesis

Flight-control logic should be **owned by Blood** and completely isolated from any individual microcontroller or RTOS behind narrow hardware interfaces. This allows BLOODFLIGHT to target:

- Host-side deterministic simulation and verification (Linux and macOS).
- Multiple flight-controller boards over time without rewriting estimation, control, or safety logic.
- A staged migration path from temporary, tightly isolated C/assembly board-support boundaries toward Blood-first embedded firmware.

## Two-Track Execution Model

Because Blood currently documents native targets for desktop platforms and WebAssembly—not bare-metal ARM Cortex-M—and remains pre-alpha with known gaps in its ownership checker, BLOODFLIGHT explicitly separates work into two honest tracks:

- **Track A — BloodFlight Core:** All flight algorithms, typed data models, control logic, state estimation, configuration, messaging, and safety-supervisor state machines implemented in Blood and verified on host platforms.
- **Track B — BloodFlight Embedded:** Compiler-target feasibility, LLVM/ABI/runtime investigation, startup/linker integration, Apache NuttX RTOS integration, and board support for the reference STM32H743 (ARM Cortex-M7, e.g., Nucleo-H743ZI2) platform.

We will not quietly write C flight-control firmware, label it BLOODFLIGHT, and pretend the language target goal was met. Any temporary C or assembly boundary under `embedded/` must be minimal, explicit, documented, and progressively eliminated where feasible.

## Non-Goals (For Now)

- Claiming flight readiness or safety certification from simulation or pre-alpha compiler checks.
- Writing a custom RTOS scheduler from scratch (Apache NuttX provides the RTOS architecture reference).
- Enabling motor or actuator output before the safety supervisor, HIL validation, and bench-test procedures are in place.
- Maintaining project identity tied to any personal brand or organization.
