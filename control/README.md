# Control

- `attitude_controller.blood` — Canonicalized quaternion error outer loop with tilt clamping.
- `rate_controller.blood` — 3-axis PID inner loop (derivative-on-measurement, D-term LPF, conditional anti-windup).
- `control_allocation.blood` — Quad-X mixer with collective-shift / differential-scale desaturation.

Controllers produce desired motor commands only; `safety/` independently gates output permission. Altitude and position controllers remain planned.
