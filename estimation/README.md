# State Estimation

- `calibration.blood` — Bias/scale calibration and stationary gyro-bias estimator.
- `attitude.blood` — Attitude estimate state, health enum, and ZYX Euler conversions.
- `complementary_filter.blood` — Quaternion Mahony/PI complementary filter with gravity gating.
- `ekf/attitude_ekf.blood` — 6-state Error-State Attitude Kalman Filter (inline covariance, zero heap).
