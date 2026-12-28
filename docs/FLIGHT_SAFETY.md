# Flight Safety Philosophy

> **Status: Experimental.** BLOODFLIGHT is not validated or approved for real-world flight. BF-001 enables **no** actuator or hardware output.

## Principle of Independent Supervision

Control computation and output permission are strictly separated:

- **`control/`** produces *desired* control commands (torques, thrust, normalized actuator demands). It does not hold authority to energize actuators.
- **`safety/`** independently evaluates arming state, sensor health, estimator validity, watchdog liveness, battery/link status, and failsafe rules, and is the sole gatekeeper for `output_inhibit`.
- **Fail-closed default:** At boot, on reset, on any invalid numerical state (`NaN` / `Inf`), on stale timestamps, or on ambiguous state transitions, outputs default to inhibited/disarmed.

## Core Safety Invariants

1. **No silent unit confusion:** Angular rates, accelerations, quaternions, and monotonic timestamps are distinct types.
2. **Explicit failure on numerical anomalies:** Zero-length vector normalization, zero-norm quaternion normalization, non-finite inputs, and division by zero never silently produce `NaN` that propagates into downstream estimators or controllers.
3. **Bounded memory & execution:** Core data structures have compile-time-known fixed capacity and explicit full/empty/overflow return states. No unbounded allocation or blocking wait is allowed on the control path.
4. **Freshness & monotonicity:** Messages carry timestamps and validity flags. Consumers must reject stale data, backward time steps, or wraparound anomalies according to explicit rules in `TIMING_MODEL.md`.
5. **Explicit ownership & compiler caution:** Blood is pre-alpha with documented ownership-checker gaps. Safety-critical invariants are backed by unit tests, property tests, and (where supported) model checking, and must still undergo independent code review and hardware testing.

## Bench & Hardware Safety Rules (For Future Milestones)

- Always remove propellers during firmware flashing, ESC calibration, motor-direction checks, and initial bench runs.
- Keep a hardware-level power cutoff / kill switch independent of software.
- Treat any compiler version upgrade as a safety-relevant change requiring full regression, numerical, and timing re-verification.
- Never claim simulation results prove real-world flight safety.
