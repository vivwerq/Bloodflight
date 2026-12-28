/*
 * BLOODFLIGHT Track B — Fail-Closed HAL ABI Verification Stub (EXPERIMENTAL)
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Verifies ABI alignment/layout assumptions under C11 on both 64-bit hosts and
 * future 32-bit ARM Cortex-M7 (ARM AAPCS) targets. Never enables motor output.
 */

#include "bf_hal_abi.h"
#include <math.h>
#include <stddef.h>

/* Explicit ABI layout guards (must hold on both x86_64 SysV and ARMv7E-M AAPCS). */
_Static_assert(sizeof(bf_imu_sample_t) == 80, "bf_imu_sample_t must remain 80 bytes with explicit padding");
_Static_assert(offsetof(bf_imu_sample_t, gyro_rad_s) == 24, "gyro_rad_s offset mismatch");
_Static_assert(offsetof(bf_imu_sample_t, accel_m_s2) == 48, "accel_m_s2 offset mismatch");
_Static_assert(sizeof(bf_rc_setpoint_t) == 56, "bf_rc_setpoint_t must remain 56 bytes with explicit padding");
_Static_assert(sizeof(bf_actuator_output_t) == 40, "bf_actuator_output_t must remain 40 bytes");
_Static_assert(offsetof(bf_actuator_output_t, motors) == 8, "motors offset mismatch");

bf_hal_status_t bf_hal_validate_ops(const bf_hal_ops_t *ops) {
    if (ops == NULL) {
        return BF_HAL_ERR_INVALID_ARG;
    }
    if (ops->abi_version != BF_HAL_ABI_VERSION) {
        return BF_HAL_ERR_UNSUPPORTED;
    }
    if (ops->monotonic_us == NULL ||
        ops->read_imu == NULL ||
        ops->read_rc == NULL ||
        ops->write_actuators == NULL ||
        ops->emergency_inhibit == NULL ||
        ops->kick_hardware_watchdog == NULL) {
        return BF_HAL_ERR_INVALID_ARG;
    }
    return BF_HAL_OK;
}

void bf_hal_force_inhibit(const bf_hal_ops_t *ops, void *ctx, uint32_t reason_code) {
    if (ops == NULL) {
        return;
    }
    if (ops->emergency_inhibit != NULL) {
        ops->emergency_inhibit(ctx, reason_code);
    }
    if (ops->write_actuators != NULL) {
        bf_actuator_output_t safe = bf_actuator_output_inhibited(reason_code);
        (void)ops->write_actuators(ctx, &safe);
    }
}

/* Host self-check verifying finite/fail-closed guard behavior. */
int bf_hal_self_check(void) {
    bf_actuator_output_t safe = bf_actuator_output_inhibited(1u);
    if (safe.inhibited != 1u || safe.failsafe_reason != 1u) {
        return 1;
    }
    for (size_t i = 0; i < BF_NUM_MOTORS; i++) {
        if (!isfinite(safe.motors[i]) || safe.motors[i] != 0.0) {
            return 2;
        }
    }
    return (bf_hal_validate_ops(NULL) == BF_HAL_ERR_INVALID_ARG) ? 0 : 3;
}
