# Hardware Support Matrix

## Reference Platform (Track B)

| Attribute | Value |
| --- | --- |
| Microcontroller | STM32H743 (ARM Cortex-M7, FPv5-D16 double-precision FPU, up to 480 MHz) |
| Reference board | STM32 Nucleo-H743ZI2 (development/bring-up reference only; **not** a complete flight controller) |
| RTOS architecture | Apache NuttX RTOS (PX4-style separation of drivers, middleware, estimation, control, and actuators) |
| Planned target triple | `thumbv7em-none-eabihf` |
| Current Blood status | **Not yet supported natively** — see [CORTEX_M_FEASIBILITY.md](CORTEX_M_FEASIBILITY.md) |
| Hardware outputs enabled | **None** (BF-001) |

## Host Development & CI Platforms

| Platform | Architecture | Role | Status |
| --- | --- | --- | --- |
| Linux | `x86_64` / `arm64` | Track A dev, tests, benchmarks, Track B cross-build host | Supported (`blood 0.0.25`, Clang 16+) |
| macOS 15+ | `arm64` | Track A dev, tests, CI matrix | Supported (`blood 0.0.25`, Xcode CLT) |

## Planned Board-Support Isolation

Board-specific resources (pinouts, clocks, DMA channels, SPI/I2C/UART buses, timers, ESC PWM/DShot peripherals, board sensor orientations) live exclusively under `embedded/targets/<board>/` and `embedded/hal/`.

Track A modules (`core/`, `estimation/`, `control/`, `vehicle/`, `safety/`, `middleware/`) must compile and pass tests on host platforms with `caps: []` and zero references to `embedded/`.

## Future Board Candidates (Post-BF-007)

Future flight-controller hardware (e.g., STM32H743-class flight controllers with dual IMUs, barometer, magnetometer, and safety switches) will be added behind the same narrow HAL capability interfaces defined in Track B once the Nucleo-H743ZI2 reference port is validated.
