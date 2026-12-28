# Safety Supervisor

Independent, fail-closed safety domain:

- `sensor_health.blood` — Single-cycle health snapshot evaluation.
- `arming_state.blood` — `Disarmed`, `PreArmCheck`, `Armed`, `FaultLocked` states and pre-arm gate.
- `failsafe_state.blood` — `FailsafeReason` classification.
- `output_inhibit.blood` — Sole motor-output gate forcing `[0.0; 4]` on any fault or invalid value.
- `supervisor.blood` — Latching state machine (no auto-rearm from `FaultLocked`).
