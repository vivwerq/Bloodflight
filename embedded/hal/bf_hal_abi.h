/*
 * BLOODFLIGHT Track B — Hardware Abstraction Layer C ABI Contract (EXPERIMENTAL)
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Purpose:
 *   Isolate Apache NuttX / STM32H743 (ARM Cortex-M7, thumbv7em-none-eabihf)
 *   board-support code from the Blood flight-control core.
 *
 * Safety invariants:
 *   - Fixed-width stdint.h / IEEE-754 types only; no dynamic allocation.
 *   - Default output state is fail-closed (inhibited = 1, motors = {0,0,0,0}).
 *   - No hardware output is enabled by this header alone.
 *   - Track B status: EXPERIMENTAL / NOT YET LINKED TO BLOOD CORTEX-M7 OUTPUT.
 */

#ifndef BLOODFLIGHT_HAL_ABI_H
#define BLOODFLIGHT_HAL_ABI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BF_HAL_ABI_VERSION 1u
#define BF_NUM_MOTORS      4u

typedef enum bf_hal_status {
    BF_HAL_OK               = 0,
    BF_HAL_ERR_INVALID_ARG  = 1,
    BF_HAL_ERR_FAULT_LOCKED = 2,
    BF_HAL_ERR_UNSUPPORTED  = 3
} bf_hal_status_t;

typedef enum bf_sample_validity {
    BF_VALIDITY_VALID     = 0,
    BF_VALIDITY_STALE     = 1,
    BF_VALIDITY_SATURATED = 2,
    BF_VALIDITY_INVALID   = 3
} bf_sample_validity_t;

typedef struct bf_imu_sample {
    uint64_t seq;
    uint64_t timestamp_us;
    uint32_t validity;     /* bf_sample_validity_t */
    uint32_t reserved;     /* keep 8-byte alignment explicit */
    double gyro_rad_s[3];  /* body FRD frame (x, y, z) */
    double accel_m_s2[3];  /* body FRD specific force (x, y, z) */
    double temperature_c;
} bf_imu_sample_t;

typedef struct bf_rc_setpoint {
    uint64_t seq;
    uint64_t timestamp_us;
    uint32_t validity;       /* bf_sample_validity_t */
    uint8_t  arm_requested;  /* 0 or 1 */
    uint8_t  kill_switch;    /* 0 or 1 */
    uint16_t reserved;
    double   roll_rad;
    double   pitch_rad;
    double   yaw_rate_rad_s;
    double   throttle;       /* [0.0, 1.0] */
} bf_rc_setpoint_t;

typedef struct bf_actuator_output {
    uint32_t inhibited;              /* 1 = inhibited (fail-closed), 0 = permitted */
    uint32_t failsafe_reason;        /* mirrors bloodflight.safety.FailsafeReason */
    double   motors[BF_NUM_MOTORS];  /* normalized [0.0, 1.0]; all 0.0 if inhibited */
} bf_actuator_output_t;

typedef struct bf_hal_ops {
    uint32_t abi_version;
    uint64_t (*monotonic_us)(void *ctx);
    int32_t  (*read_imu)(void *ctx, bf_imu_sample_t *out_sample);
    int32_t  (*read_rc)(void *ctx, bf_rc_setpoint_t *out_setpoint);
    int32_t  (*write_actuators)(void *ctx, const bf_actuator_output_t *cmd);
    void     (*emergency_inhibit)(void *ctx, uint32_t reason_code);
    void     (*kick_hardware_watchdog)(void *ctx);
} bf_hal_ops_t;

/* Return a strictly fail-closed zeroed actuator output. */
static inline bf_actuator_output_t bf_actuator_output_inhibited(uint32_t reason_code) {
    bf_actuator_output_t out;
    out.inhibited = 1u;
    out.failsafe_reason = reason_code;
    out.motors[0] = 0.0;
    out.motors[1] = 0.0;
    out.motors[2] = 0.0;
    out.motors[3] = 0.0;
    return out;
}

/* Host-side/NuttX boundary validation helper (never authorizes hardware output). */
bf_hal_status_t bf_hal_validate_ops(const bf_hal_ops_t *ops);

/* Placeholder emergency-inhibit hook; implementations must force PWM/DShot off. */
void bf_hal_force_inhibit(const bf_hal_ops_t *ops, void *ctx, uint32_t reason_code);

#ifdef __cplusplus
}
#endif

#endif /* BLOODFLIGHT_HAL_ABI_H */
