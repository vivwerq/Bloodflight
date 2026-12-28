# BLOODFLIGHT Roadmap

> **Notice:** Passing simulation or reaching a release candidate does **not** make firmware flight-ready. Real-world flight requires independent review, hardware-in-the-loop validation, bench verification (props removed), tethered/controlled testing, and documented limitations.

| Milestone | Name | Status | Scope & Exit Criteria |
| --- | --- | --- | --- |
| **BF-001** | Core Foundation & Compiler Feasibility | Complete (Host) | Reproducible Blood package (`package.blood`, `caps: []`), typed primitives (`Vec3`, `Quaternion`, `Matrix3`, `Timestamp`, `Duration`, `Tick32`, `AngularVelocity`, `Acceleration`), fixed-capacity `ImuRingBuffer`, `SimImuSource`, host tests, and source-grounded + empirical Cortex-M7 feasibility report. |
| **BF-002** | Sensor Architecture | Complete (Host) | Narrow IMU/RC validation contracts (`drivers/imu/imu_interface.blood`), bias/scale calibration & stationary gyro-bias estimator (`estimation/calibration.blood`). Physical SPI/I2C/DMA drivers await Track B. |
| **BF-003** | State Estimation | Complete (Host) | Quaternion-to-Euler/Euler-to-quaternion (`estimation/attitude.blood`), Mahony/PI complementary filter (`estimation/complementary_filter.blood`), and 6-state Error-State Attitude Kalman Filter (`estimation/ekf/attitude_ekf.blood`) with gravity-window gating and covariance PSD guards. |
| **BF-004** | Control Architecture | Complete (Host) | Quad-X geometry (`vehicle/quad_x.blood`), quaternion attitude controller, PID inner rate controller w/ anti-windup & derivative-on-measurement, and roll/pitch-preserving Quad-X mixer (`control/`). Altitude/position loops remain planned. |
| **BF-005** | Safety Architecture | Complete (Host) | Independent `safety/` supervisor, arming state machine, failsafe latching (no auto-rearm), monotonic `Watchdog` (`middleware/watchdog.blood`), fail-closed `output_inhibit` gate, and exhaustive BFS model check over all 256 boolean health input vectors (`verification/model/safety_model_tests.blood`). |
| **BF-006** | Simulation | Complete (Host) | 6-DOF rigid-body quadcopter dynamics (`simulation/vehicle_model/quad_dynamics.blood`), first-order motor lag (`simulation/actuator_model/motor_model.blood`), deterministic noise/bias PRNG (`simulation/scenarios/stress_scenarios.blood`), integrated `FlightStack`, and closed-loop tilt/disturbance/noise/wind/fault tests. |
| **BF-007** | Embedded Port (Track B) | In Progress | C ABI boundary (`embedded/hal/bf_hal_abi.h`, `bf_hal_stub.c`), draft STM32H743 section map (`embedded/linker/stm32h743_bloodflight.ld`), and 7-patch Blood compiler plan (`embedded/targets/stm32h7/README.md`). Blocked on upstream `thumbv7em-none-eabihf` target/runtime work and real Nucleo-H743ZI2 HIL testing. |
| **BF-008** | Release Candidate | Planned | Independent code and safety review, reproducible Linux/macOS cross-builds, hardware bench testing, documented residual compiler/hardware risks, and explicit limitations statement. |

## Track A vs Track B Cadence

- **Track A (BF-001 through BF-006)** advances continuously on Linux and macOS hosts without blocking on Cortex-M compiler patches.
- **Track B (starts in BF-001 feasibility study, matures in BF-007)** runs in parallel to close compiler, runtime, ABI, and NuttX integration gaps on STM32H743.
