# Control Systems & Mathematical Conventions

## Coordinate Frames

All core math, estimation, and control modules adopt one consistent frame convention (matching aerospace / PX4 NED conventions):

- **World / Local Navigation Frame (NED):**
  - `+X`: North
  - `+Y`: East
  - `+Z`: Down (gravity vector points toward `+Z`, ≈ `+9.80665 m/s²` in rest-frame specific-force accelerometer convention: specific force measured by a level stationary IMU is `(0, 0, -9.80665) m/s²`).
- **Body Frame (FRD):**
  - `+X`: Forward (nose)
  - `+Y`: Right (starboard)
  - `+Z`: Down (belly)
- **Rotations & Quaternions:**
  - Right-handed rotations.
  - Unit quaternions stored in Hamilton convention `(w, x, y, z)`, where `w` is the scalar part and `(x, y, z)` is the vector part.
  - Identity quaternion is `(1.0, 0.0, 0.0, 0.0)`.
  - `q` represents the orientation mapping vectors from **body frame to world frame** (`v_world = rotate(q, v_body)`), matching the column-vector rotation matrix `R_wb` (`v_world = R_wb * v_body`).
  - Double cover: `q` and `-q` represent the same physical attitude; shortest-path operations must canonicalize sign where needed.

## Units (SI Throughout)

| Quantity | Type | Unit |
| --- | --- | --- |
| Linear position / length | `Vec3` / `f64` or `f32` (see precision note) | `m` |
| Linear velocity | `Vec3` | `m/s` |
| Linear acceleration / specific force | `Acceleration` | `m/s²` |
| Angular velocity | `AngularVelocity` | `rad/s` |
| Angle | scalar | `rad` |
| Monotonic time | `Timestamp` | `us` (`u64`) |
| Duration | `Duration` | `us` (`u64`) |

## Floating-Point Precision Note

BF-001 evaluates `f64` vs `f32` cleanly for host numerical baseline vs STM32H743 hardware execution:

- **STM32H743 (Cortex-M7 with FPv5-D16):** Includes a **double-precision hardware FPU** (`f64` and `f32`), though `f32` still uses half the register/memory bandwidth and executes faster for vector-heavy loops and SIMD-friendly code.
- **BF-001 Baseline:** Uses `f64` in core math primitives for high-precision host reference testing and round-trip error bounds, while keeping types explicit so a future precision policy (e.g., `f32` hot-loop control vs `f64` navigation/timestamps or generic/newtype abstraction) can be benchmarked empirically in BF-003/BF-004/BF-007.

## Numerical Safety Policy

- Normalization checks finiteness and compares squared norm against a strict positive epsilon threshold (`1e-12` for `f64` in BF-001) before dividing.
- Invalid inputs (`NaN`, `Inf`, zero vectors/quaternions) return explicit failure variants rather than propagating silent `NaN` values.
- Matrix multiplication is row-major `3x3` (`m00..m22`) matching standard mathematical notation `M * v`.

## Planned Control Hierarchy (BF-004)

1. **Position Controller (`control/position_controller.blood`):** Optional outer loop generating desired attitude/thrust setpoints.
2. **Altitude Controller (`control/altitude_controller.blood`):** Vertical velocity/position loop.
3. **Attitude Controller (`control/attitude_controller.blood`):** Quaternion error to desired body angular velocity (`rad/s`).
4. **Rate Controller (`control/rate_controller.blood`):** Inner high-rate loop producing desired body torques + collective thrust.
5. **Control Allocation (`control/control_allocation.blood`):** Maps wrench `(roll, pitch, yaw, thrust)` using `vehicle/quad_x.blood` geometry to normalized actuator demands, gated independently by `safety/output_inhibit.blood`.
