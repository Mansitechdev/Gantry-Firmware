/* motion_control.c — Per-axis authorization, preparation, CiA402 enable/clear, PP and guarded halt routines. Depends on application arming, CANopen and CAN policy. */
#include "motion_control.h"
#include "lab_motion_limits.h"
#include "canopen_sdo.h"
#include "cia402.h"
#include "canopen_pdo.h"
#include "can_driver.h"
#include "canopen_sync.h"
#include <string.h>

/* X and Z maintain independent authorization states. */
extern axis_t axis_x;
extern axis_t axis_z;

/* Independent bound for all X motion call sites. Never substitutes for
 * a home sensor or for the configured drive limits. */
bool Motion_BenchWindowContains(const axis_t *axis, int32_t position)
{
    return (axis == &axis_x || axis == &axis_z) &&
           axis->bench_window_valid && axis->bench_min < axis->bench_max &&
           position >= axis->bench_min && position <= axis->bench_max;
}
bool Motion_XBenchWindowContains(int32_t position)
{
    return Motion_BenchWindowContains(&axis_x, position);
}
bool Motion_ZBenchWindowContains(int32_t position)
{
    return Motion_BenchWindowContains(&axis_z, position);
}

static motion_auth_state_t x_auth_state = MOTION_AUTH_DISABLED;
static motion_auth_state_t z_auth_state = MOTION_AUTH_DISABLED;
/*
 * Per-axis Enable Operation authorization.
 * Both flags are disabled by default.
 */
static bool x_enable_sequence_active = false;
static bool z_enable_sequence_active = false;
bool Motion_IsEnableSequenceActive(const axis_t *axis);
bool Motion_AuthMarkReady(axis_t *axis);
motion_auth_state_t Motion_GetAuthState(const axis_t *axis)
{
    if (axis == &axis_x)
        return x_auth_state;

    if (axis == &axis_z)
        return z_auth_state;

    return MOTION_AUTH_DISABLED;
}
bool Motion_IsEnableSequenceActive(const axis_t *axis)
{
    if (axis == &axis_x)
        return x_enable_sequence_active;

    if (axis == &axis_z)
        return z_enable_sequence_active;

    return false;
}
static void Motion_ServiceDelay(uint32_t ms)
{
    while (ms--) { CAN_Driver_ServiceRx(); HAL_Delay(1U); }
    CAN_Driver_ServiceRx();
}
bool Motion_IsKnownAxis(const axis_t *axis)
{
    return (axis == &axis_x || axis == &axis_z);
}
bool Motion_IsPermitted(const axis_t *axis)
{
    /* The console must explicitly arm after a validated physical reference.
     * Until that console path is installed, motion_armed remains false. */
    return Motion_IsKnownAxis(axis) && Motion_IsSystemArmed() &&
           axis->nmt_state == 0x05U && axis->bench_reference_validated &&
           axis->bench_window_valid && axis->bench_min < axis->bench_max &&
           Motion_GetAuthState(axis) != MOTION_AUTH_FAULT;
}

void Motion_AuthFault(axis_t *axis)
{
    if (axis == &axis_x)
    {
        x_auth_state = MOTION_AUTH_FAULT;
        axis_x.prepared = false;
        axis_x.config_write_active = false;
        axis_x.fault_reset_active = false;
        x_enable_sequence_active = false;
        axis_x.safety_gate_ok = false;
    }
    else if (axis == &axis_z)
    {
        z_auth_state = MOTION_AUTH_FAULT;
        axis_z.prepared = false;
        axis_z.config_write_active = false;
        axis_z.fault_reset_active = false;
        z_enable_sequence_active = false;
        axis_z.safety_gate_ok = false;
    }
}
void Motion_AuthDisable(axis_t *axis)
{
    if (axis == &axis_x)
    {
        /* A disarm must not clear a latched fault. */
        if (x_auth_state != MOTION_AUTH_FAULT)
        {
            x_auth_state = MOTION_AUTH_DISABLED;
        }

        axis_x.prepared = false;
        axis_x.config_write_active = false;
        axis_x.fault_reset_active = false;
        x_enable_sequence_active = false;
        axis_x.safety_gate_ok = false;
    }
    else if (axis == &axis_z)
    {
        if (z_auth_state != MOTION_AUTH_FAULT)
        {
            z_auth_state = MOTION_AUTH_DISABLED;
        }

        axis_z.prepared = false;
        axis_z.config_write_active = false;
        axis_z.fault_reset_active = false;
        z_enable_sequence_active = false;
        axis_z.safety_gate_ok = false;
    }
}
bool Motion_AuthBeginInitialization(axis_t *axis)
{
    motion_auth_state_t *state = NULL;

    if (axis == &axis_x)
    {
        state = &x_auth_state;
    }
    else if (axis == &axis_z)
    {
        state = &z_auth_state;
    }
    else
    {
        return false;
    }

    /* Only begin from the DISABLED state. */
    if (*state != MOTION_AUTH_DISABLED)
        return false;

    /* Require explicit motion permission. */
    if (!Motion_IsPermitted(axis))
        return false;

    /* Movement remains unauthorized during initialization. */
    axis->safety_gate_ok = false;
    /* Begin each initialization with enable authorization closed. */
    if (axis == &axis_x)
        x_enable_sequence_active = false;
    else if (axis == &axis_z)
        z_enable_sequence_active = false;

    *state = MOTION_AUTH_INITIALIZING;

    return true;
}

bool Motion_AuthMarkReady(axis_t *axis)
{
    motion_auth_state_t *state = NULL;

    if (axis == &axis_x)
        state = &x_auth_state;
    else if (axis == &axis_z)
        state = &z_auth_state;
    else
        return false;

    /* Only initialization may transition to READY. */
    if (*state != MOTION_AUTH_INITIALIZING)
        return false;

    if (!Motion_IsPermitted(axis))
        return false;

    if (axis->cia402_state != CIA402_STATE_OPERATION_ENABLED)
        return false;
    /* Initialization complete: revoke temporary enable authorization. */
    if (axis == &axis_x)
        x_enable_sequence_active = false;
    else if (axis == &axis_z)
        z_enable_sequence_active = false;

    *state = MOTION_AUTH_READY;
    return true;
}
#define CIA402_STATUSWORD_TARGET_REACHED  0x0400U
#define CIA402_STATUSWORD_SETPOINT_ACK    0x1000U
motion_result_t Motion_WaitForState(
    axis_t *axis,
    cia402_state_t expected_state,
    uint32_t timeout_ms)
{
    uint32_t start;
    uint16_t statusword = 0U;
    if (axis == NULL)
        return MOTION_RESULT_COMM_ERROR;
    start = HAL_GetTick();
    while ((HAL_GetTick() - start) < timeout_ms)
    {
        CAN_Driver_ServiceRx();
        if (!Motion_IsPermitted(axis)) return MOTION_RESULT_COMM_ERROR;
        if (CANopen_ReadStatusword(
                axis->node_id,
                &statusword,
                50U) == HAL_OK)
        {
            axis->statusword = statusword;
            axis->cia402_state = CIA402_DecodeState(statusword);

            if (axis->cia402_state == expected_state)
                return MOTION_RESULT_OK;

            if (axis->cia402_state == CIA402_STATE_FAULT)
            {
                axis->safety_gate_ok = false;
                return MOTION_RESULT_DRIVE_FAULT;
            }
        }
        Motion_ServiceDelay(5U);
    }
    axis->safety_gate_ok = false;
    return MOTION_RESULT_TIMEOUT;
}
motion_result_t Motion_WaitStatuswordBit(
    axis_t *axis,
    uint16_t mask,
    uint8_t expected_set,
    uint32_t timeout_ms)
{
    uint32_t start;
    uint16_t statusword = 0U;
    uint8_t bit_is_set;
    if (axis == NULL)
        return MOTION_RESULT_COMM_ERROR;
    expected_set = (expected_set != 0U) ? 1U : 0U;
    start = HAL_GetTick();
    while ((HAL_GetTick() - start) < timeout_ms)
    {
        CAN_Driver_ServiceRx();
        if (!Motion_IsPermitted(axis)) return MOTION_RESULT_COMM_ERROR;
        if (CANopen_ReadStatusword(
                axis->node_id,
                &statusword,
                50U) == HAL_OK)
        {
            axis->statusword = statusword;
            axis->cia402_state = CIA402_DecodeState(statusword);

            if (axis->cia402_state == CIA402_STATE_FAULT)
            {
                axis->safety_gate_ok = false;
                return MOTION_RESULT_DRIVE_FAULT;
            }
            bit_is_set = ((statusword & mask) != 0U) ? 1U : 0U;

            if (bit_is_set == expected_set)
                return MOTION_RESULT_OK;
        }
        Motion_ServiceDelay(5U);
    }
    axis->safety_gate_ok = false;
    return MOTION_RESULT_TIMEOUT;
}
/* Prepare writes are confirmed, then independently read back. No power
 * stage enable, no new-setpoint command, and no retry of uncertain writes. */
static bool Motion_ReadPowerStageOff(axis_t *a)
{
    uint16_t sw = 0U;
    if (CANopen_ReadStatusword(a->node_id, &sw, 500U) != HAL_OK) return false;
    a->statusword = sw;
    a->cia402_state = CIA402_DecodeState(sw);
    return (sw & 0x0010U) == 0U &&
           (a->cia402_state == CIA402_STATE_SWITCH_ON_DISABLED ||
            a->cia402_state == CIA402_STATE_READY_TO_SWITCH_ON);
}
static bool Motion_WriteAndVerify(axis_t *a, uint16_t index, uint8_t sub, uint32_t value)
{
    uint32_t readback = 0U;
    if (!Motion_IsPermitted(a) || Motion_GetAuthState(a) != MOTION_AUTH_DISABLED ||
        a->safety_gate_ok || !Motion_ReadPowerStageOff(a)) return false;
    a->config_write_active = true;
    HAL_StatusTypeDef status = CANopen_SDO_Write32Confirmed(a->node_id, index, sub, value, 500U);
    a->config_write_active = false;
    return status == HAL_OK &&
           CANopen_ReadU32(a->node_id, index, sub, &readback, 500U) == HAL_OK &&
           readback == value && Motion_ReadPowerStageOff(a);
}
static bool Motion_VerifyPrepared(axis_t *a)
{
    uint32_t pos=0U, target=0U, velocity=0U, actual_velocity=0U, low=0U, high=0U;
    return CANopen_ReadU32(a->node_id, 0x6064U, 0U, &pos, 500U) == HAL_OK &&
        CANopen_ReadU32(a->node_id, 0x607AU, 0U, &target, 500U) == HAL_OK &&
        CANopen_ReadU32(a->node_id, 0x60FFU, 0U, &velocity, 500U) == HAL_OK &&
        CANopen_ReadU32(a->node_id, 0x606CU, 0U, &actual_velocity, 500U) == HAL_OK &&
        CANopen_ReadU32(a->node_id, 0x607DU, 1U, &low, 500U) == HAL_OK &&
        CANopen_ReadU32(a->node_id, 0x607DU, 2U, &high, 500U) == HAL_OK &&
        pos == target && pos == (uint32_t)a->actual_position && velocity == 0U &&
        (int32_t)actual_velocity >= -1 && (int32_t)actual_velocity <= 1 &&
        (int32_t)low == a->bench_min && (int32_t)high == a->bench_max &&
        Motion_BenchWindowContains(a, (int32_t)pos);
}
motion_result_t Motion_PrepareAxis(axis_t *a)
{
    uint32_t first=0U, second=0U, actual_vel=0U, old_low=0U, old_high=0U;
    if (!Motion_IsKnownAxis(a) || Motion_GetAuthState(a) != MOTION_AUTH_DISABLED ||
        a->safety_gate_ok || !Motion_IsPermitted(a) || a->nmt_state != 0x05U ||
        !a->bench_reference_validated || !a->bench_window_valid ||
        a->bench_min >= a->bench_max) return MOTION_RESULT_COMM_ERROR;
    a->prepared = false;
    a->config_write_active = false;
    if (!Motion_ReadPowerStageOff(a) ||
        CANopen_ReadU32(a->node_id, 0x6064U, 0U, &first, 500U) != HAL_OK ||
        CANopen_ReadU32(a->node_id, 0x606CU, 0U, &actual_vel, 500U) != HAL_OK ||
        (int32_t)actual_vel < -1 || (int32_t)actual_vel > 1 ||
        CANopen_ReadU32(a->node_id, 0x607DU, 1U, &old_low, 500U) != HAL_OK ||
        CANopen_ReadU32(a->node_id, 0x607DU, 2U, &old_high, 500U) != HAL_OK)
        return MOTION_RESULT_COMM_ERROR;
    Motion_ServiceDelay(50U);
    if (CANopen_ReadU32(a->node_id, 0x6064U, 0U, &second, 500U) != HAL_OK ||
        first != second || !Motion_BenchWindowContains(a, (int32_t)second) ||
        ((old_low != 0U || old_high != 0U) && (int32_t)old_low >= (int32_t)old_high))
        return MOTION_RESULT_COMM_ERROR;
    a->actual_position = (int32_t)second;
    if (!Motion_WriteAndVerify(a, 0x60FFU, 0U, 0U) ||
        !Motion_WriteAndVerify(a, 0x607AU, 0U, second)) goto failed;
    /* Avoid a transient inverted interval when replacing an old window. */
    if (a->bench_min >= (int32_t)old_high) {
        if (!Motion_WriteAndVerify(a, 0x607DU, 2U, (uint32_t)a->bench_max) ||
            !Motion_WriteAndVerify(a, 0x607DU, 1U, (uint32_t)a->bench_min)) goto failed;
    } else {
        if (!Motion_WriteAndVerify(a, 0x607DU, 1U, (uint32_t)a->bench_min) ||
            !Motion_WriteAndVerify(a, 0x607DU, 2U, (uint32_t)a->bench_max)) goto failed;
    }
    if (!Motion_VerifyPrepared(a) || !Motion_ReadPowerStageOff(a)) goto failed;
    a->prepared = true;
    return MOTION_RESULT_OK;
failed:
    Motion_AuthFault(a); /* Do not continue after a partial/uncertain write. */
    a->bench_reference_validated = false;
    a->bench_window_valid = false;
    return MOTION_RESULT_COMM_ERROR;
}

motion_result_t Motion_EnableAxis(axis_t *a, int8_t mode, uint32_t submode, uint32_t timeout_ms)
{
    uint8_t observed_mode = 0U;
    uint16_t observed_sw = 0U;
    uint32_t observed_submode = 0U;
    motion_result_t result = MOTION_RESULT_COMM_ERROR;
    if (!Motion_IsKnownAxis(a) || (mode != 1 && mode != 8) ||
        (mode == 8 && (!a->csp_pdo_verified || CANopen_SYNC_HasTxFault())) ||
        (mode == 1 && a->csp_pdo_verified) || CANopen_SYNC_IsEnabled() ||
        CANopen_SYNC_GetState()->tx_pending || CANopen_SYNC_GetState()->pending_target ||
        timeout_ms < 100U || timeout_ms > 5000U ||
        !Motion_IsPermitted(a) || Motion_GetAuthState(a) != MOTION_AUTH_DISABLED ||
        !a->bench_reference_validated || a->safety_gate_ok ||
        a->nmt_state != 0x05U) return result;
    if (Motion_PrepareAxis(a) != MOTION_RESULT_OK) return result;
    if (CANopen_ReadU8(a->node_id, 0x6061U, 0U, &observed_mode, 500U) != HAL_OK ||
        CANopen_ReadU32(a->node_id, 0x3202U, 0U, &observed_submode, 500U) != HAL_OK ||
        observed_submode != submode || !Motion_ReadPowerStageOff(a)) goto failed;
    a->current_mode = (int8_t)observed_mode;
    a->drive_submode_0x3202 = observed_submode;
    a->requested_mode = mode;
    if (!Motion_AuthBeginInitialization(a)) goto failed;
    if (CANopen_SendRPDO1(a->rpdo1_cob_id, 0x0006U, mode, submode) != HAL_OK) goto failed;
    result = Motion_WaitForState(a, CIA402_STATE_READY_TO_SWITCH_ON, timeout_ms);
    if (result != MOTION_RESULT_OK) goto failed;
    result = MOTION_RESULT_COMM_ERROR;
    if (CANopen_ReadU8(a->node_id, 0x6061U, 0U, &observed_mode, 500U) != HAL_OK ||
        observed_mode != (uint8_t)mode) goto failed;
    a->current_mode = mode;
    if (CANopen_SendRPDO1(a->rpdo1_cob_id, 0x0007U, mode, submode) != HAL_OK) goto failed;
    result = Motion_WaitForState(a, CIA402_STATE_SWITCHED_ON, timeout_ms);
    if (result != MOTION_RESULT_OK) goto failed;
    result = MOTION_RESULT_COMM_ERROR;
    /* Never enqueue 0x0F after an unverified mode, target, limits or velocity. */
    if (CANopen_ReadU8(a->node_id, 0x6061U, 0U, &observed_mode, 500U) != HAL_OK ||
        observed_mode != (uint8_t)mode || !Motion_VerifyPrepared(a) ||
        CANopen_ReadStatusword(a->node_id, &observed_sw, 500U) != HAL_OK ||
        CIA402_DecodeState(observed_sw) != CIA402_STATE_SWITCHED_ON ||
        !Motion_IsPermitted(a)) goto failed;
    if (mode == 8 && (!a->csp_pdo_verified || CANopen_SYNC_IsEnabled() ||
        CANopen_SYNC_HasTxFault())) goto failed;
    a->csp_initial_target = a->actual_position;
    a->statusword = observed_sw;
    a->cia402_state = CIA402_STATE_SWITCHED_ON;
    if (a == &axis_x) x_enable_sequence_active = true;
    else z_enable_sequence_active = true;
    HAL_StatusTypeDef sent = CANopen_SendRPDO1(a->rpdo1_cob_id, 0x000FU, mode, submode);
    if (a == &axis_x) x_enable_sequence_active = false;
    else z_enable_sequence_active = false;
    if (sent != HAL_OK) goto failed;
    result = Motion_WaitForState(a, CIA402_STATE_OPERATION_ENABLED, timeout_ms);
    if (result != MOTION_RESULT_OK) goto failed;
    result = MOTION_RESULT_COMM_ERROR;
    if (CANopen_ReadU8(a->node_id, 0x6061U, 0U, &observed_mode, 500U) != HAL_OK ||
        observed_mode != (uint8_t)mode || !Motion_AuthMarkReady(a)) goto failed;
    a->safety_gate_ok = false;
    return MOTION_RESULT_OK;
failed:
    /* A stop request is not proof of stopping. Never retry enable. */
    if (a->current_mode != 0 && Motion_GetAuthState(a) == MOTION_AUTH_INITIALIZING)
        (void)CANopen_SendRPDO1(a->rpdo1_cob_id, 0x0006U, a->current_mode, a->drive_submode_0x3202);
    Motion_AuthFault(a);
    return result;
}

motion_result_t Motion_ClearFault(axis_t *a)
{
    uint16_t sw=0U;
    uint8_t mode=0U;
    uint32_t submode=0U, vel=0U, p1=0U, p2=0U;
    if (!Motion_IsKnownAxis(a) || Motion_IsSystemArmed() ||
        (Motion_GetAuthState(a) != MOTION_AUTH_FAULT &&
         Motion_GetAuthState(a) != MOTION_AUTH_DISABLED) || a->safety_gate_ok ||
        a->nmt_state != 0x05U ||
        CANopen_ReadStatusword(a->node_id, &sw, 500U) != HAL_OK) return MOTION_RESULT_COMM_ERROR;
    a->statusword=sw; a->cia402_state=CIA402_DecodeState(sw);
    if (a->cia402_state == CIA402_STATE_FAULT) Motion_AuthFault(a);
    if (Motion_GetAuthState(a) != MOTION_AUTH_FAULT || (sw & 0x0010U) != 0U)
        return MOTION_RESULT_COMM_ERROR;
    if (a->cia402_state != CIA402_STATE_FAULT &&
        a->cia402_state != CIA402_STATE_SWITCH_ON_DISABLED &&
        a->cia402_state != CIA402_STATE_READY_TO_SWITCH_ON) return MOTION_RESULT_COMM_ERROR;
    if (CANopen_ReadU32(a->node_id, 0x606CU, 0U, &vel, 500U) != HAL_OK ||
        (int32_t)vel < -1 || (int32_t)vel > 1 ||
        CANopen_ReadU32(a->node_id, 0x6064U, 0U, &p1, 500U) != HAL_OK) return MOTION_RESULT_COMM_ERROR;
    Motion_ServiceDelay(50U);
    if (CANopen_ReadU32(a->node_id, 0x6064U, 0U, &p2, 500U) != HAL_OK || p1 != p2)
        return MOTION_RESULT_COMM_ERROR;
    if (a->cia402_state == CIA402_STATE_FAULT) {
        if (CANopen_ReadU8(a->node_id, 0x6061U, 0U, &mode, 500U) != HAL_OK || mode == 0U ||
            CANopen_ReadU32(a->node_id, 0x3202U, 0U, &submode, 500U) != HAL_OK ||
            CANopen_ReadStatusword(a->node_id, &sw, 500U) != HAL_OK ||
            CIA402_DecodeState(sw) != CIA402_STATE_FAULT) return MOTION_RESULT_COMM_ERROR;
        a->current_mode=(int8_t)mode; a->drive_submode_0x3202=submode;
        a->fault_reset_active=true;
        HAL_StatusTypeDef sent=CANopen_SendRPDO1(a->rpdo1_cob_id, 0x0000U, (int8_t)mode, submode);
        if (sent == HAL_OK) {
            Motion_ServiceDelay(20U);
            sent=CANopen_SendRPDO1(a->rpdo1_cob_id, 0x0080U, (int8_t)mode, submode);
        }
        a->fault_reset_active=false;
        if (sent != HAL_OK) return MOTION_RESULT_COMM_ERROR;
        uint32_t began=HAL_GetTick();
        while ((uint32_t)(HAL_GetTick()-began) < 1000U) {
            if (Motion_ReadPowerStageOff(a)) break;
            Motion_ServiceDelay(10U);
        }
    }
    if (!Motion_ReadPowerStageOff(a) || Motion_IsSystemArmed() ||
        CANopen_ReadU32(a->node_id, 0x606CU, 0U, &vel, 500U) != HAL_OK ||
        (int32_t)vel < -1 || (int32_t)vel > 1 ||
        CANopen_ReadU32(a->node_id, 0x6064U, 0U, &p2, 500U) != HAL_OK || p1 != p2)
        return MOTION_RESULT_COMM_ERROR;
    if (a == &axis_x) x_auth_state=MOTION_AUTH_DISABLED;
    else z_auth_state=MOTION_AUTH_DISABLED;
    a->bench_window_valid=false; a->bench_reference_validated=false; a->homed=false;
    a->requested_mode=0;
    Motion_AuthDisable(a);
    return MOTION_RESULT_OK;
}
/* X-only stop verification. This is not a safety-rated stopping function.
 * The physical emergency stop remains the independent protective measure.
 * A CAN enqueue result is NOT proof the drive received or acted on a command.
 */
static motion_x_stop_report_t x_last_stop_report;

motion_x_stop_report_t Motion_GetLastXStopReport(void)
{
    return x_last_stop_report;
}

bool Motion_XReadStopFeedback(motion_x_stop_report_t *report)
{
    uint32_t p1 = 0U, p2 = 0U, velocity = 0U;
    uint16_t status = 0U;
    if (report == NULL)
        return false;
    memset(report, 0, sizeof(*report));
    /* Read-only diagnostic; bit 10 alone does not prove standstill. */
    if (CANopen_ReadStatusword(axis_x.node_id, &status, 100U) != HAL_OK ||
        CANopen_ReadU32(axis_x.node_id, 0x606CU, 0U, &velocity, 100U) != HAL_OK ||
        CANopen_ReadU32(axis_x.node_id, 0x6064U, 0U, &p1, 100U) != HAL_OK)
        return false;
    Motion_ServiceDelay(100U);
    if (CANopen_ReadU32(axis_x.node_id, 0x6064U, 0U, &p2, 100U) != HAL_OK)
        return false;
    report->feedback_ok = true;
    report->statusword = status;
    report->velocity = (int32_t)velocity;
    report->position_first = (int32_t)p1;
    report->position_second = (int32_t)p2;
    /* Do signed comparisons without overflow (including INT32_MIN). */
    const int64_t v = (int64_t)report->velocity;
    const int64_t delta = (int64_t)report->position_second -
                          (int64_t)report->position_first;
    report->velocity_near_zero = (v >= -1 && v <= 1);
    report->position_stable = (delta >= -1 && delta <= 1);
    report->status_bit10 = (status & 0x0400U) != 0U;
    return true;
}

/* One bounded, blocking verified Halt for X. Not callable as an interrupt:
 * while a synchronous movement routine blocks, the console cannot interrupt it.
 * If verification fails, request Quick Stop and latch an authorization fault.
 * A Quick Stop request is not a verified stop or an emergency stop.
 */
static motion_result_t Motion_HaltXVerified(void)
{
    uint8_t actual_mode = 0U;
    uint32_t submode = 0U;
    uint16_t sw = 0U;
    motion_x_stop_report_t sample;
    memset(&x_last_stop_report, 0, sizeof(x_last_stop_report));
    axis_x.safety_gate_ok = false;
    /* Obtain mode and submode for both Halt and fallback Quick Stop.
     * Mode 3 is intentionally rejected: this is a Profile Position stop. */
    if (CANopen_ReadU8(axis_x.node_id, 0x6061U, 0U,
                       &actual_mode, 100U) != HAL_OK ||
        actual_mode != 1U ||
        CANopen_ReadU32(axis_x.node_id, 0x3202U, 0U,
                        &submode, 100U) != HAL_OK ||
        CANopen_ReadStatusword(axis_x.node_id, &sw, 100U) != HAL_OK ||
        CIA402_DecodeState(sw) != CIA402_STATE_OPERATION_ENABLED)
    {
        Motion_AuthFault(&axis_x);
        return MOTION_RESULT_COMM_ERROR;
    }
    axis_x.drive_submode_0x3202 = submode;
    axis_x.current_mode = (int8_t)actual_mode;
    axis_x.cia402_state = CIA402_DecodeState(sw);
    x_last_stop_report.halt_attempted = true;
    if (CANopen_SendRPDO1(axis_x.rpdo1_cob_id,
                           CIA402_CONTROLWORD_HALT, 1, submode) != HAL_OK)
        goto stop_unconfirmed;

    const uint32_t start = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - start) < 1500U)
    {
        if (Motion_XReadStopFeedback(&sample) &&
            sample.velocity_near_zero && sample.position_stable &&
            sample.status_bit10 &&
            CIA402_DecodeState(sample.statusword) == CIA402_STATE_OPERATION_ENABLED)
        {
            x_last_stop_report = sample;
            x_last_stop_report.halt_attempted = true;
            x_last_stop_report.stop_verified = true;
            return MOTION_RESULT_OK;
        }
        /* Report the last sample even when it did not prove standstill. */
        if (sample.feedback_ok)
        {
            x_last_stop_report = sample;
            x_last_stop_report.halt_attempted = true;
        }
    }

stop_unconfirmed:
    /* Fallback request. Do not claim that a transmitted Quick Stop actually
     * stopped the motor. Physical E-stop is required for unsafe motion. */
    x_last_stop_report.quick_stop_attempted = true;
    x_last_stop_report.quick_stop_tx_ok =
        (CANopen_SendRPDO1(axis_x.rpdo1_cob_id, 0x0002U, 1, submode) == HAL_OK);
    Motion_AuthFault(&axis_x);
    return MOTION_RESULT_TIMEOUT;
}

/* Z standstill observation is independent from a Halt request.  A static
 * position reading without a preceding Halt never proves a successful stop. */
static motion_x_stop_report_t z_last_stop_report;

motion_x_stop_report_t Motion_GetLastZStopReport(void)
{
    return z_last_stop_report;
}

bool Motion_ZReadStopFeedback(motion_x_stop_report_t *report)
{
    uint16_t sw = 0U;
    uint32_t velocity = 0U, p1 = 0U, p2 = 0U;
    if (report == NULL) return false;
    memset(report, 0, sizeof(*report));
    if (CANopen_ReadStatusword(axis_z.node_id, &sw, 100U) != HAL_OK ||
        CANopen_ReadU32(axis_z.node_id, 0x606CU, 0U, &velocity, 100U) != HAL_OK ||
        CANopen_ReadU32(axis_z.node_id, 0x6064U, 0U, &p1, 100U) != HAL_OK)
        return false;
    Motion_ServiceDelay(100U);
    if (CANopen_ReadU32(axis_z.node_id, 0x6064U, 0U, &p2, 100U) != HAL_OK)
        return false;
    report->feedback_ok = true;
    report->statusword = sw;
    report->velocity = (int32_t)velocity;
    report->position_first = (int32_t)p1;
    report->position_second = (int32_t)p2;
    const int64_t vel = (int64_t)(int32_t)velocity;
    const int64_t step = (int64_t)(int32_t)p2 - (int64_t)(int32_t)p1;
    report->velocity_near_zero = vel >= -1 && vel <= 1;
    report->position_stable = step >= -1 && step <= 1;
    report->status_bit10 = (sw & 0x0400U) != 0U;
    return true;
}

/* This only verifies a software Halt response, not a safety-rated stop.
 * Lock down authorization when anything fails, and request Quick Stop as a
 * fallback.  Neither CAN transmit success nor Quick Stop imply standstill. */
static motion_result_t Motion_HaltZVerified(void)
{
    uint8_t mode = 0U;
    uint32_t submode = 0U;
    uint16_t sw = 0U;
    motion_x_stop_report_t sample;
    memset(&z_last_stop_report, 0, sizeof(z_last_stop_report));
    axis_z.safety_gate_ok = false;
    if (CANopen_ReadU8(axis_z.node_id, 0x6061U, 0U, &mode, 100U) != HAL_OK ||
        mode != 1U ||
        CANopen_ReadU32(axis_z.node_id, 0x3202U, 0U, &submode, 100U) != HAL_OK ||
        CANopen_ReadStatusword(axis_z.node_id, &sw, 100U) != HAL_OK ||
        CIA402_DecodeState(sw) != CIA402_STATE_OPERATION_ENABLED)
    {
        Motion_AuthFault(&axis_z);
        return MOTION_RESULT_COMM_ERROR;
    }
    axis_z.drive_submode_0x3202 = submode;
    axis_z.current_mode = (int8_t)mode;
    axis_z.cia402_state = CIA402_DecodeState(sw);
    z_last_stop_report.halt_attempted = true;
    if (CANopen_SendRPDO1(axis_z.rpdo1_cob_id,
                          CIA402_CONTROLWORD_HALT, 1, submode) != HAL_OK)
        goto stop_unconfirmed;

    const uint32_t start = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - start) < 1500U)
    {
        if (Motion_ZReadStopFeedback(&sample) &&
            sample.velocity_near_zero && sample.position_stable &&
            sample.status_bit10 &&
            CIA402_DecodeState(sample.statusword) == CIA402_STATE_OPERATION_ENABLED)
        {
            z_last_stop_report = sample;
            z_last_stop_report.halt_attempted = true;
            z_last_stop_report.stop_verified = true;
            return MOTION_RESULT_OK;
        }
        if (sample.feedback_ok)
        {
            z_last_stop_report = sample;
            z_last_stop_report.halt_attempted = true;
        }
    }

stop_unconfirmed:
    z_last_stop_report.quick_stop_attempted = true;
    z_last_stop_report.quick_stop_tx_ok =
        (CANopen_SendRPDO1(axis_z.rpdo1_cob_id, 0x0002U, 1, submode) == HAL_OK);
    Motion_AuthFault(&axis_z);
    return MOTION_RESULT_TIMEOUT;
}

motion_result_t Motion_HaltAxis(axis_t *axis)
{
    if (!Motion_IsKnownAxis(axis)) return MOTION_RESULT_COMM_ERROR;
    if (axis == &axis_x) return Motion_HaltXVerified();
    return Motion_HaltZVerified();
}
/* Timed Halt experiment: separate from the blocking target-completion path.
 * The CANopen transactions are still blocking, but motion starts before the
 * function waits for completion. A software Halt is NOT a safety function. */
motion_result_t Motion_HaltTestX(
    int32_t target_position, uint32_t profile_velocity,
    uint32_t delay_ms, motion_halt_test_report_t *report)
{
    if (report == NULL) return MOTION_RESULT_COMM_ERROR;
    memset(report, 0, sizeof(*report));
    report->last_hal = HAL_OK;
    report->stage = 1U;
    /* These declarations are only needed in the separately enabled motion
     * experiment. A locked lab build should compile without unused warnings. */
    uint32_t raw_pos = 0U, raw_min = 0U, raw_max = 0U;
    uint8_t actual_mode = 0U;
    uint32_t actual_submode = 0U;
    uint16_t sw = 0U;
    bool started = false;
    motion_result_t result = MOTION_RESULT_COMM_ERROR;
    if (!Motion_IsPermitted(&axis_x) || !axis_x.safety_gate_ok ||
        !axis_x.bench_reference_validated ||
        Motion_GetAuthState(&axis_x) != MOTION_AUTH_READY ||
        axis_x.cia402_state != CIA402_STATE_OPERATION_ENABLED ||
        profile_velocity == 0U || profile_velocity > MOTION_LAB_MAX_VELOCITY ||
        delay_ms < 20U || delay_ms > 500U ||
        !Motion_XBenchWindowContains(target_position))
        return MOTION_RESULT_COMM_ERROR;

    report->stage = 2U;
    report->last_hal = CANopen_ReadU32(axis_x.node_id, 0x6064U, 0U,
                                       &raw_pos, 200U);
    if (report->last_hal != HAL_OK) return MOTION_RESULT_COMM_ERROR;
    report->start_position = (int32_t)raw_pos;
    report->target_position = target_position;
    int64_t delta = (int64_t)target_position - report->start_position;
    if (delta == 0 || delta < -(int64_t)MOTION_LAB_MAX_DELTA ||
        delta > (int64_t)MOTION_LAB_MAX_DELTA ||
        !Motion_XBenchWindowContains(report->start_position))
        return MOTION_RESULT_COMM_ERROR;

    report->stage = 3U;
    if (CANopen_ReadU32(axis_x.node_id, 0x607DU, 1U, &raw_min, 200U) != HAL_OK ||
        CANopen_ReadU32(axis_x.node_id, 0x607DU, 2U, &raw_max, 200U) != HAL_OK ||
        (int32_t)raw_min >= (int32_t)raw_max ||
        target_position < (int32_t)raw_min || target_position > (int32_t)raw_max ||
        report->start_position < (int32_t)raw_min ||
        report->start_position > (int32_t)raw_max)
        return MOTION_RESULT_COMM_ERROR;

    report->stage = 4U;
    if (CANopen_ReadU8(axis_x.node_id, 0x6061U, 0U,
                       &actual_mode, 200U) != HAL_OK || actual_mode != 1U ||
        CANopen_ReadU32(axis_x.node_id, 0x3202U, 0U,
                        &actual_submode, 200U) != HAL_OK ||
        CANopen_ReadStatusword(axis_x.node_id, &sw, 200U) != HAL_OK ||
        CIA402_DecodeState(sw) != CIA402_STATE_OPERATION_ENABLED ||
        actual_submode != axis_x.drive_submode_0x3202)
        return MOTION_RESULT_COMM_ERROR;

    report->stage = 5U;
    report->last_hal = CANopen_SendRPDO2(axis_x.rpdo2_cob_id,
                                         target_position, profile_velocity);
    if (report->last_hal != HAL_OK) return MOTION_RESULT_COMM_ERROR;
    report->stage = 6U;
    report->start_ms = HAL_GetTick();
    report->last_hal = CANopen_SendRPDO1(axis_x.rpdo1_cob_id,
                                         CIA402_CONTROLWORD_NEW_SETPOINT,
                                         1, actual_submode);
    if (report->last_hal != HAL_OK) goto halt_failed;
    started = true;
    report->stage = 7U;
    result = Motion_WaitStatuswordBit(&axis_x, 0x1000U, 1U, 300U);
    if (result != MOTION_RESULT_OK) goto halt_failed;
    report->stage = 8U;
    report->last_hal = CANopen_SendRPDO1(axis_x.rpdo1_cob_id,
                                         CIA402_CONTROLWORD_ENABLE_OPERATION,
                                         1, actual_submode);
    if (report->last_hal != HAL_OK) goto halt_failed;
    report->stage = 9U;
    result = Motion_WaitStatuswordBit(&axis_x, 0x1000U, 0U, 300U);
    if (result != MOTION_RESULT_OK) goto halt_failed;
    /* Keep the software stop schedule bounded even if acknowledgement took time.
     * Actual stop time is recorded rather than claiming exact timing. */
    report->stage = 10U;
    uint32_t elapsed = HAL_GetTick() - report->start_ms;
    if (elapsed < delay_ms) Motion_ServiceDelay(delay_ms - elapsed);
    report->halt_request_ms = HAL_GetTick();
    report->stage = 11U;
    result = Motion_HaltAxis(&axis_x);
    report->halt_sent = Motion_GetLastXStopReport().halt_attempted;
    report->stop_verified = Motion_GetLastXStopReport().stop_verified;
    report->stop_done_ms = HAL_GetTick();
    motion_x_stop_report_t stop = Motion_GetLastXStopReport();
    report->stop_position = stop.position_second;
    axis_x.safety_gate_ok = false;
    report->stage = report->stop_verified ? 12U : 13U;
    if (!report->stop_verified) Motion_AuthFault(&axis_x);
    return result;

halt_failed:
    /* A setpoint may already have been accepted: attempt verified Halt.
     * Never treat a CAN transmit acknowledgment as confirmed standstill. */
    if (started)
    {
        report->halt_request_ms = HAL_GetTick();
        (void)Motion_HaltAxis(&axis_x);
        report->halt_sent = Motion_GetLastXStopReport().halt_attempted;
        report->stop_verified = Motion_GetLastXStopReport().stop_verified;
        report->stop_done_ms = HAL_GetTick();
        report->stop_position = Motion_GetLastXStopReport().position_second;
    }
    axis_x.safety_gate_ok = false;
    Motion_AuthFault(&axis_x);
    return result == MOTION_RESULT_OK ? MOTION_RESULT_COMM_ERROR : result;
}

/* Bounded dual-axis profile-position attempt. This is a separate opt-in
 * test path, not a synchronous interpolated trajectory. Each SDO transaction
 * is blocking; start-of-motion timing is therefore NOT simultaneous.
 * No motion may be authorized solely by passing the read-only preflight. */
motion_result_t Motion_ProfilePositionXZ(
    int32_t dx, int32_t dz, uint32_t velocity, uint32_t timeout_ms,
    motion_xz_report_t *report)
{
    if (report == NULL) return MOTION_RESULT_COMM_ERROR;
    memset(report, 0, sizeof(*report));
    report->hal_status = HAL_OK;
    axis_t *axes[2] = { &axis_x, &axis_z };
    int32_t deltas[2] = { dx, dz };
    int32_t targets[2] = { 0, 0 };
    uint32_t modes[2] = { 0U, 0U };
    uint32_t submodes[2] = { 0U, 0U };
    bool started = false;
    motion_result_t result = MOTION_RESULT_COMM_ERROR;
    if (velocity == 0U || velocity > MOTION_LAB_MAX_VELOCITY ||
        timeout_ms < 100U || timeout_ms > PP_XZ_MAX_TIMEOUT_MS ||
        dx == 0 || dz == 0 ||
        (int64_t)dx < -(int64_t)MOTION_LAB_MAX_DELTA ||
        (int64_t)dx > (int64_t)MOTION_LAB_MAX_DELTA ||
        (int64_t)dz < -(int64_t)MOTION_LAB_MAX_DELTA ||
        (int64_t)dz > (int64_t)MOTION_LAB_MAX_DELTA)
        return result;
    /* Nominal PP velocity units/s: calibrate with timed bench data before use.
     * The caller's timeout is a floor; the estimate is bounded to 30 s. */
    uint64_t ax = dx < 0 ? (uint64_t)(-(int64_t)dx) : (uint64_t)dx;
    uint64_t az = dz < 0 ? (uint64_t)(-(int64_t)dz) : (uint64_t)dz;
    uint64_t travel_ms = ((ax > az ? ax : az) * 1000U + velocity - 1U) / velocity + PP_MOVE_TIMEOUT_MARGIN_MS;
    if (travel_ms > PP_XZ_MAX_TIMEOUT_MS) return result;
    if (timeout_ms < travel_ms) timeout_ms = (uint32_t)travel_ms;
    report->stage = 1U;
    /* Complete BOTH preflights before touching either RPDO. Refuse on
     * stale stored targets: an unarmed drive may have an old setpoint. */
    for (unsigned i=0; i<2U; ++i)
    {
        axis_t *a=axes[i];
        uint32_t raw=0U, stored=0U, min=0U, max=0U, vel=0U;
        uint8_t mode=0U;
        uint16_t sw=0U;
        if (!Motion_IsPermitted(a) || !a->bench_reference_validated ||
            Motion_GetAuthState(a)!=MOTION_AUTH_READY ||
            a->cia402_state!=CIA402_STATE_OPERATION_ENABLED ||
            a->nmt_state!=0x05U || a->safety_gate_ok)
            return result;
        report->stage=2U+(uint8_t)i;
        if ((report->hal_status=CANopen_ReadStatusword(a->node_id,&sw,200U))!=HAL_OK ||
            CIA402_DecodeState(sw)!=CIA402_STATE_OPERATION_ENABLED ||
            (report->hal_status=CANopen_ReadU8(a->node_id,0x6061U,0U,&mode,200U))!=HAL_OK ||
            mode!=1U ||
            (report->hal_status=CANopen_ReadU32(a->node_id,0x3202U,0U,&submodes[i],200U))!=HAL_OK ||
            submodes[i]!=a->drive_submode_0x3202 ||
            (report->hal_status=CANopen_ReadU32(a->node_id,0x6064U,0U,&raw,200U))!=HAL_OK ||
            (report->hal_status=CANopen_ReadU32(a->node_id,0x607AU,0U,&stored,200U))!=HAL_OK ||
            (report->hal_status=CANopen_ReadU32(a->node_id,0x606CU,0U,&vel,200U))!=HAL_OK ||
            (report->hal_status=CANopen_ReadU32(a->node_id,0x607DU,1U,&min,200U))!=HAL_OK ||
            (report->hal_status=CANopen_ReadU32(a->node_id,0x607DU,2U,&max,200U))!=HAL_OK)
            return result;
        int32_t pos=(int32_t)raw;
        int64_t target=(int64_t)pos+(int64_t)deltas[i];
        int64_t mismatch=(int64_t)pos-(int64_t)(int32_t)stored;
        int64_t signed_vel=(int64_t)(int32_t)vel;
        if (target < INT32_MIN || target > INT32_MAX ||
            mismatch < -2 || mismatch > 2 ||
            signed_vel < -1 || signed_vel > 1 ||
            !Motion_BenchWindowContains(a,pos) ||
            !Motion_BenchWindowContains(a,(int32_t)target))
            return result;
        /* Both axes must have valid, installed drive limits. */
        if ((int32_t)min >= (int32_t)max ||
            pos < (int32_t)min || pos > (int32_t)max ||
            target < (int32_t)min || target > (int32_t)max)
            return result;
        targets[i]=(int32_t)target;
        modes[i]=mode;
        if (i==0U) {report->x_start=pos; report->x_target=(int32_t)target;}
        else {report->z_start=pos; report->z_target=(int32_t)target;}
    }
    report->stage=4U;
    /* The existing CAN TX policy verifies each axis's READY and safety gate.
     * RPDO targets are staged before either new-setpoint edge. */
    axes[0]->safety_gate_ok=true;
    axes[1]->safety_gate_ok=true;

    report->hal_status=CANopen_SendRPDO2(axes[0]->rpdo2_cob_id,targets[0],velocity);
    if (report->hal_status!=HAL_OK) goto xz_failed;
    report->stage=5U;

    report->hal_status=CANopen_SendRPDO2(axes[1]->rpdo2_cob_id,targets[1],velocity);
    if (report->hal_status!=HAL_OK) goto xz_failed;
    /* The first setpoint can begin motion before the second CAN transmission.*/
    for (unsigned i = 0U; i < 2U; ++i)
    {
        uint32_t confirmed_target = 0U;
        uint32_t confirmed_velocity = 0U;

        report->stage = (uint8_t)(18U + i);

        for (uint32_t attempt = 0U; attempt < 5U; ++attempt)
        {
            report->hal_status = CANopen_ReadU32(
                axes[i]->node_id, 0x607AU, 0x00U,
                &confirmed_target, 500U);

            if (report->hal_status != HAL_OK)
                goto xz_failed;

            if ((int32_t)confirmed_target == targets[i])
                break;

            if (attempt == 4U)
                goto xz_failed;

            Motion_ServiceDelay(10U);
        }

        report->stage = (uint8_t)(20U + i);

        for (uint32_t attempt = 0U; attempt < 5U; ++attempt)
        {
            report->hal_status = CANopen_ReadU32(
                axes[i]->node_id, 0x6081U, 0x00U,
                &confirmed_velocity, 500U);

            if (report->hal_status != HAL_OK)
                goto xz_failed;

            if (confirmed_velocity == velocity)
                break;

            if (attempt == 4U)
                goto xz_failed;

            Motion_ServiceDelay(10U);
        }
    }
    /* The first setpoint can begin motion before the second CAN transmission.
     * Mark both as potentially moving before sending either edge. */
    report->stage=6U;

    started=true;
    report->hal_status=CANopen_SendRPDO1(axes[0]->rpdo1_cob_id,
        CIA402_CONTROLWORD_NEW_SETPOINT,(int8_t)modes[0],submodes[0]);
    if (report->hal_status!=HAL_OK) goto xz_failed;
    report->stage=7U;

    report->hal_status=CANopen_SendRPDO1(axes[1]->rpdo1_cob_id,
        CIA402_CONTROLWORD_NEW_SETPOINT,(int8_t)modes[1],submodes[1]);
    if (report->hal_status!=HAL_OK) goto xz_failed;
    for (unsigned i=0U;i<2U;++i)
    {
        report->stage=(uint8_t)(8U+i);
        result=Motion_WaitStatuswordBit(axes[i],0x1000U,1U,300U);
        if (result!=MOTION_RESULT_OK) goto xz_failed;
    }
    for (unsigned i=0U;i<2U;++i)
    {
    	report->stage=(uint8_t)(10U+i);

        report->hal_status=CANopen_SendRPDO1(axes[i]->rpdo1_cob_id,
            CIA402_CONTROLWORD_ENABLE_OPERATION,(int8_t)modes[i],submodes[i]);
        if (report->hal_status!=HAL_OK) goto xz_failed;
    }
    for (unsigned i=0U;i<2U;++i)
    {
        report->stage=(uint8_t)(12U+i);
        result=Motion_WaitStatuswordBit(axes[i],0x1000U,0U,300U);
        if (result!=MOTION_RESULT_OK) goto xz_failed;
    }
    /* Poll BOTH until 3 consecutive samples each prove target proximity and
     * standstill. The result never relies on statusword bit10 alone. */
    uint32_t began=HAL_GetTick();
    unsigned good[2]={0U,0U};
    while ((uint32_t)(HAL_GetTick()-began)<timeout_ms)
    {
        CAN_Driver_ServiceRx();
        if (!Motion_IsPermitted(&axis_x) || !Motion_IsPermitted(&axis_z)) { result=MOTION_RESULT_COMM_ERROR; goto xz_failed; }
        for (unsigned i=0U;i<2U;++i)
        {
            uint32_t raw=0U, vel=0U;
            uint16_t sw=0U;
            report->stage=(uint8_t)(14U+i);
            if ((report->hal_status=CANopen_ReadStatusword(axes[i]->node_id,&sw,150U))!=HAL_OK ||
                (report->hal_status=CANopen_ReadU32(axes[i]->node_id,0x6064U,0U,&raw,150U))!=HAL_OK ||
                (report->hal_status=CANopen_ReadU32(axes[i]->node_id,0x606CU,0U,&vel,150U))!=HAL_OK)
            {
                result = MOTION_RESULT_COMM_ERROR;
                goto xz_failed;
            }
            if (CIA402_DecodeState(sw)!=CIA402_STATE_OPERATION_ENABLED)
            {result=MOTION_RESULT_DRIVE_FAULT; goto xz_failed;}
            int32_t pos=(int32_t)raw, velocity_now=(int32_t)vel;
            if (i==0U) {report->x_position=pos;report->x_velocity=velocity_now;}
            else {report->z_position=pos;report->z_velocity=velocity_now;}
            int64_t e=(int64_t)targets[i]-(int64_t)pos;
            int64_t v=(int64_t)velocity_now;
            if (!Motion_BenchWindowContains(axes[i], pos)) {result=MOTION_RESULT_COMM_ERROR; goto xz_failed;}
            if (e>=-2 && e<=2 && v>=-1 && v<=1 && (sw & 0x0400U)) {
                if (good[i]<3U) ++good[i];
            } else good[i]=0U;
            if (i==0U) report->x_samples_ok=(uint8_t)good[i];
            else report->z_samples_ok=(uint8_t)good[i];
        }
        if (good[0]>=3U && good[1]>=3U)
        {
            axes[0]->safety_gate_ok=false;
            axes[1]->safety_gate_ok=false;
            report->stage=16U;
            return MOTION_RESULT_OK;
        }
        Motion_ServiceDelay(20U);
    }
    result=MOTION_RESULT_TIMEOUT;
    xz_failed:
	if (result == MOTION_RESULT_OK)
	{
	    result = MOTION_RESULT_COMM_ERROR;
	}
    axes[0]->safety_gate_ok=false;
    axes[1]->safety_gate_ok=false;
    if (started)
    {
        /* Attempt BOTH stops regardless of the first stop's outcome.
         * A transmitted Halt or Quick Stop never by itself proves standstill. */
        report->x_halt_requested=true;
        (void)Motion_HaltAxis(&axis_x);
        report->x_stop_observed=Motion_GetLastXStopReport().stop_verified;
        report->z_halt_requested=true;
        (void)Motion_HaltAxis(&axis_z);
        report->z_stop_observed=Motion_GetLastZStopReport().stop_verified;
    }
    Motion_AuthFault(&axis_x);
    Motion_AuthFault(&axis_z);

    return result;
}

/* Stage values are stable IDs printed by the UART MOVE result.
 *  1=guard, 2=actual SDO, 3=step guard, 4=bench window,
 *  5=drive limits SDO, 6=drive limits check, 7=RPDO2 target,
 *  8=RPDO1 setpoint, 9=ack high, 10=RPDO1 clear,
 * 11=ack low, 12=target-reached low, 13=target-reached high,
 * 14=completion position SDO, 15=completion velocity SDO,
 * 16=completion tolerance, 17=completed.
 */
static motion_profile_diagnostic_t last_profile_diag;

motion_profile_diagnostic_t Motion_GetLastProfileDiagnostic(void)
{
    return last_profile_diag;
}

motion_result_t Motion_ProfilePosition(
    axis_t *axis,
    int32_t target_position,
    uint32_t profile_velocity,
    uint32_t timeout_ms)
{
    motion_result_t result = MOTION_RESULT_COMM_ERROR;
    HAL_StatusTypeDef tx_or_sdo;
    uint32_t raw_min = 0U, raw_max = 0U;
    int32_t min_position, max_position;
    uint32_t raw_position = 0U, raw_velocity = 0U;

    memset(&last_profile_diag, 0, sizeof(last_profile_diag));
    last_profile_diag.stage = 1U;
    last_profile_diag.hal_status = HAL_OK;

    /* Pre-transmission checks intentionally return without calling Halt. */
    if (axis == NULL)
        return MOTION_RESULT_COMM_ERROR;
    if (!Motion_IsPermitted(axis) || !axis->safety_gate_ok)
        return MOTION_RESULT_COMM_ERROR;
    if (profile_velocity == 0U || profile_velocity > MOTION_LAB_MAX_VELOCITY)
        return MOTION_RESULT_COMM_ERROR;

    last_profile_diag.stage = 2U;
    tx_or_sdo = CANopen_ReadU32(axis->node_id, 0x6064U, 0x00U,
                                &raw_position, 500U);
    last_profile_diag.hal_status = tx_or_sdo;
    if (tx_or_sdo != HAL_OK)
    {
        axis->safety_gate_ok = false;
        return MOTION_RESULT_COMM_ERROR;
    }
    last_profile_diag.stage = 3U;
    int64_t step = (int64_t)target_position - (int64_t)(int32_t)raw_position;
    if (step == 0 || step < -(int64_t)MOTION_LAB_MAX_DELTA ||
        step > (int64_t)MOTION_LAB_MAX_DELTA)
    {
        axis->safety_gate_ok = false;
        return MOTION_RESULT_COMM_ERROR;
    }
    last_profile_diag.stage = 4U;
    if ((axis == &axis_x || axis == &axis_z) &&
        (!Motion_BenchWindowContains(axis, (int32_t)raw_position) ||
         !Motion_BenchWindowContains(axis, target_position)))
    {
        axis->safety_gate_ok = false;
        return MOTION_RESULT_COMM_ERROR;
    }
    last_profile_diag.stage = 5U;
    tx_or_sdo = CANopen_ReadU32(axis->node_id, 0x607DU, 0x01U,
                                &raw_min, 500U);
    last_profile_diag.hal_status = tx_or_sdo;
    if (tx_or_sdo != HAL_OK)
    {
        axis->safety_gate_ok = false;
        return MOTION_RESULT_COMM_ERROR;
    }
    tx_or_sdo = CANopen_ReadU32(axis->node_id, 0x607DU, 0x02U,
                                &raw_max, 500U);
    last_profile_diag.hal_status = tx_or_sdo;
    if (tx_or_sdo != HAL_OK)
    {
        axis->safety_gate_ok = false;
        return MOTION_RESULT_COMM_ERROR;
    }
    last_profile_diag.stage = 6U;
    min_position = (int32_t)raw_min;
    max_position = (int32_t)raw_max;
    if (min_position >= max_position || target_position < min_position ||
        target_position > max_position)
    {
        axis->safety_gate_ok = false;
        return MOTION_RESULT_COMM_ERROR;
    }

    last_profile_diag.stage = 7U;
    tx_or_sdo = CANopen_SendRPDO2(axis->rpdo2_cob_id, target_position,
                                    profile_velocity);
    last_profile_diag.hal_status = tx_or_sdo;
    if (tx_or_sdo != HAL_OK)
    {
        axis->safety_gate_ok = false;
        return MOTION_RESULT_COMM_ERROR;
    }
    /* Verify RPDO2 values before triggering movement. A successful SDO
       may initially return the old value while the drive processes RPDO2. */
    uint32_t confirmed_target = 0U;
    uint32_t confirmed_velocity = 0U;

    last_profile_diag.stage = 18U;
    for (uint32_t attempt = 0U; attempt < 5U; ++attempt)
    {
        tx_or_sdo = CANopen_ReadU32(axis->node_id, 0x607AU, 0x00U,
                                    &confirmed_target, 500U);
        last_profile_diag.hal_status = tx_or_sdo;
        if (tx_or_sdo != HAL_OK)
            goto motion_failed;
        if ((int32_t)confirmed_target == target_position)
            break;
        if (attempt == 4U)
            goto motion_failed;
        Motion_ServiceDelay(10U);
    }

    last_profile_diag.stage = 19U;
    for (uint32_t attempt = 0U; attempt < 5U; ++attempt)
    {
        tx_or_sdo = CANopen_ReadU32(axis->node_id, 0x6081U, 0x00U,
                                    &confirmed_velocity, 500U);
        last_profile_diag.hal_status = tx_or_sdo;
        if (tx_or_sdo != HAL_OK)
            goto motion_failed;
        if (confirmed_velocity == profile_velocity)
            break;
        if (attempt == 4U)
            goto motion_failed;
        Motion_ServiceDelay(10U);
    }
    last_profile_diag.stage = 8U;
    tx_or_sdo = CANopen_SendRPDO1(axis->rpdo1_cob_id,
                                  CIA402_CONTROLWORD_NEW_SETPOINT,
                                  axis->current_mode,
                                  axis->drive_submode_0x3202);
    last_profile_diag.hal_status = tx_or_sdo;
    if (tx_or_sdo != HAL_OK)
        goto motion_failed;

    last_profile_diag.stage = 9U;
    result = Motion_WaitStatuswordBit(axis, CIA402_STATUSWORD_SETPOINT_ACK,
                                       1U, timeout_ms);
    if (result != MOTION_RESULT_OK)
        goto motion_failed;

    last_profile_diag.stage = 10U;
    tx_or_sdo = CANopen_SendRPDO1(axis->rpdo1_cob_id,
                                  CIA402_CONTROLWORD_ENABLE_OPERATION,
                                  axis->current_mode,
                                  axis->drive_submode_0x3202);
    last_profile_diag.hal_status = tx_or_sdo;
    if (tx_or_sdo != HAL_OK)
    {
        result = MOTION_RESULT_COMM_ERROR;
        goto motion_failed;
    }

    last_profile_diag.stage = 11U;
    result = Motion_WaitStatuswordBit(axis, CIA402_STATUSWORD_SETPOINT_ACK,
                                       0U, timeout_ms);
    if (result != MOTION_RESULT_OK)
        goto motion_failed;
    last_profile_diag.stage = 12U;
    result = Motion_WaitStatuswordBit(axis, CIA402_STATUSWORD_TARGET_REACHED,
                                       0U, timeout_ms);
    if (result != MOTION_RESULT_OK)
        goto motion_failed;
    last_profile_diag.stage = 13U;
    result = Motion_WaitStatuswordBit(axis, CIA402_STATUSWORD_TARGET_REACHED,
                                       1U, timeout_ms);
    if (result != MOTION_RESULT_OK)
        goto motion_failed;

    /* Bit 10 can precede settled encoder/velocity feedback. Require three
     * consecutive valid samples within a bounded settling interval. */
    const uint32_t settle_budget = (timeout_ms < 500U) ? timeout_ms : 500U;
    const uint32_t settle_start = HAL_GetTick();
    uint16_t settle_sw = 0U;
    while (last_profile_diag.samples_ok < 3U)
    {
        CAN_Driver_ServiceRx();
        if (!Motion_IsPermitted(axis)) { result=MOTION_RESULT_COMM_ERROR; goto motion_failed; }
        uint32_t elapsed = HAL_GetTick() - settle_start;
        if (elapsed >= settle_budget)
        {
            last_profile_diag.stage = 16U;
            result = MOTION_RESULT_COMM_ERROR;
            goto motion_failed;
        }
        uint32_t remaining = settle_budget - elapsed;
        last_profile_diag.stage = 14U;
        tx_or_sdo = CANopen_ReadU32(axis->node_id, 0x6064U, 0x00U,
                                    &raw_position, remaining < 50U ? remaining : 50U);
        last_profile_diag.hal_status = tx_or_sdo;
        if (tx_or_sdo != HAL_OK)
        {
            result = MOTION_RESULT_COMM_ERROR;
            goto motion_failed;
        }
        int64_t err = (int64_t)target_position - (int64_t)(int32_t)raw_position;
        last_profile_diag.position_error = (int32_t)err;
        if ((int32_t)raw_position < min_position || (int32_t)raw_position > max_position ||
            ((axis == &axis_x || axis == &axis_z) &&
             !Motion_BenchWindowContains(axis, (int32_t)raw_position)))
        {
            last_profile_diag.stage = 16U;
            result = MOTION_RESULT_COMM_ERROR;
            goto motion_failed;
        }
        elapsed = HAL_GetTick() - settle_start;
        if (elapsed >= settle_budget)
        {
            last_profile_diag.stage = 16U;
            result = MOTION_RESULT_COMM_ERROR;
            goto motion_failed;
        }
        remaining = settle_budget - elapsed;
        last_profile_diag.stage = 15U;
        tx_or_sdo = CANopen_ReadU32(axis->node_id, 0x606CU, 0x00U,
                                    &raw_velocity, remaining < 50U ? remaining : 50U);
        last_profile_diag.hal_status = tx_or_sdo;
        if (tx_or_sdo != HAL_OK)
        {
            result = MOTION_RESULT_COMM_ERROR;
            goto motion_failed;
        }
        last_profile_diag.velocity = (int32_t)raw_velocity;
        last_profile_diag.stage = 16U;
        elapsed = HAL_GetTick() - settle_start;
        if (elapsed >= settle_budget)
        {
            result = MOTION_RESULT_COMM_ERROR;
            goto motion_failed;
        }
        remaining = settle_budget - elapsed;
        tx_or_sdo = CANopen_ReadStatusword(axis->node_id, &settle_sw,
                                         remaining < 50U ? remaining : 50U);
        last_profile_diag.hal_status = tx_or_sdo;
        if (tx_or_sdo != HAL_OK)
        {
            result = MOTION_RESULT_COMM_ERROR;
            goto motion_failed;
        }
        axis->statusword = settle_sw;
        axis->cia402_state = CIA402_DecodeState(settle_sw);
        if (axis->cia402_state != CIA402_STATE_OPERATION_ENABLED)
        {
            result = MOTION_RESULT_DRIVE_FAULT;
            goto motion_failed;
        }
        if ((HAL_GetTick() - settle_start) >= settle_budget)
        {
            result = MOTION_RESULT_COMM_ERROR;
            goto motion_failed;
        }
        int64_t vel = (int64_t)(int32_t)raw_velocity;
        if (err >= -2 && err <= 2 && vel >= -1 && vel <= 1 &&
            (settle_sw & CIA402_STATUSWORD_TARGET_REACHED) != 0U)
            last_profile_diag.samples_ok++;
        else
            last_profile_diag.samples_ok = 0U;
        if (last_profile_diag.samples_ok < 3U)
            Motion_ServiceDelay(20U);
    }
    last_profile_diag.stage = 17U;
    return MOTION_RESULT_OK;

motion_failed:
    /* Keep failure-stage diagnostics intact across the existing stop attempt. */
    (void)Motion_HaltAxis(axis);
    axis->safety_gate_ok = false;
    Motion_AuthFault(axis);
    return result;
}
motion_result_t Motion_ProfilePositionTimed(
    axis_t *axis,
    int32_t target_position,
    uint32_t profile_velocity,
    uint32_t timeout_ms,
    motion_timing_result_t *timing)
{
    (void)axis; (void)target_position; (void)profile_velocity; (void)timeout_ms;
    if (timing != NULL) {
        memset(timing, 0, sizeof(*timing));
        timing->result = MOTION_RESULT_COMM_ERROR;
    }
    return MOTION_RESULT_COMM_ERROR;
}
