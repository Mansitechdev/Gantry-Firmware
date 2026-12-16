/* can_driver.c — CAN hardware transport, timestamped RX queues and transmit authorization. Depends on HAL, axis state, motion authorization and SYNC gate. */
#include "can_driver.h"
#include "app_config.h"
#include "axis.h"
#include "motion_control.h"
#include "lab_motion_limits.h"
#include "canopen_sync.h"
#include <string.h>
/*
 * Temporary isolated bxCAN loopback test.
 * Must remain 0 for normal Diagnostic/Motion firmware.
 */
#define CAN_LOOPBACK_TEST 0U
extern axis_t axis_x;
extern axis_t axis_z;
extern CAN_HandleTypeDef hcan1;
static can_driver_tx_diag_t tx_last_failure = {0};
static bool tx_failure_valid = false;

bool CAN_Driver_GetLastTxFailure(
    can_driver_tx_diag_t *diag)
{
    if (diag == NULL)
        return false;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    bool valid = tx_failure_valid;

    if (valid)
        *diag = tx_last_failure;

    __set_PRIMASK(primask);

    return valid;
}
static void CAN_Driver_RecordTxFailure(
    CAN_HandleTypeDef *hcan,
    const CAN_TxHeaderTypeDef *header,
    uint32_t free_mb,
    bool policy_ok,
    HAL_StatusTypeDef status)
{
    if (tx_last_failure.failure_count != UINT32_MAX)
        ++tx_last_failure.failure_count;
    tx_last_failure.timestamp = HAL_GetTick();
    tx_last_failure.cob_id = header->StdId;
    tx_last_failure.dlc = header->DLC;
    tx_last_failure.free_mb = free_mb;
    tx_last_failure.herr = HAL_CAN_GetError(hcan);
    tx_last_failure.can_state = (uint32_t)hcan->State;
    tx_last_failure.policy_ok = policy_ok ? 1U : 0U;
    tx_last_failure.hal_status = (uint32_t)status;
    tx_failure_valid = true;
}
static volatile uint32_t rx_head = 0U;
static volatile uint32_t rx_tail = 0U;
static volatile uint32_t rx_dropped_count = 0U;

static can_driver_rx_frame_t rx_ring[CAN_DRIVER_RX_RING_SIZE];


static can_driver_rx_frame_t sdo_ring[CAN_DRIVER_SDO_RING_SIZE];
static volatile uint32_t sdo_head = 0U;
static volatile uint32_t sdo_tail = 0U;

bool CAN_Driver_PopRxTimestamped(can_driver_rx_frame_t *frame)
{
    if (frame == NULL)
    {
        return false;
    }

    if (rx_tail == rx_head)
    {
        return false;
    }

    *frame = rx_ring[rx_tail];

    rx_tail = (rx_tail + 1U) % CAN_DRIVER_RX_RING_SIZE;

    return true;
}
bool CAN_Driver_PopSDOResponse(can_driver_rx_frame_t *frame)
{
    if (frame == NULL)
    {
        return false;
    }

    if (sdo_tail == sdo_head)
    {
        return false;
    }

    *frame = sdo_ring[sdo_tail];

    sdo_tail =
        (sdo_tail + 1U) %
        CAN_DRIVER_SDO_RING_SIZE;

    return true;
}
uint32_t CAN_Driver_RxPending(
    CAN_HandleTypeDef *hcan)
{
    (void)hcan;

    uint32_t head = rx_head;
    uint32_t tail = rx_tail;

    if (head >= tail)
    {
        return head - tail;
    }

    return CAN_DRIVER_RX_RING_SIZE - tail + head;
}
uint32_t CAN_Driver_GetRxDroppedCount(void)
{
    return rx_dropped_count;
}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance != CAN1)
    {
        return;
    }

    uint32_t timestamp = DWT->CYCCNT;
    uint32_t tick = HAL_GetTick();

    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    if (HAL_CAN_GetRxMessage(
            hcan,
            CAN_RX_FIFO0,
            &header,
            data) != HAL_OK)
    {
        return;
    }
    /* Route SDO responses to the dedicated SDO queue */
    if ((header.IDE == CAN_ID_STD) &&
        (header.StdId >= 0x580U) &&
        (header.StdId <= 0x5FFU))
    {
        uint32_t next_sdo_head =
            (sdo_head + 1U) % CAN_DRIVER_SDO_RING_SIZE;

        if (next_sdo_head == sdo_tail)
        {
            rx_dropped_count++;
            return;
        }

        sdo_ring[sdo_head].header = header;

        for (uint32_t i = 0U; i < 8U; i++)
        {
            sdo_ring[sdo_head].data[i] = data[i];
        }

        sdo_ring[sdo_head].dwt_timestamp = timestamp;
        sdo_ring[sdo_head].rx_tick_ms = tick;

        sdo_head = next_sdo_head;

        return;
    }
    uint32_t next_head =
        (rx_head + 1U) % CAN_DRIVER_RX_RING_SIZE;
    if (next_head == rx_tail)
    {
        rx_dropped_count++;
        return;
    }
    rx_ring[rx_head].header = header;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        rx_ring[rx_head].data[i] = data[i];
    }
    rx_ring[rx_head].dwt_timestamp = timestamp;
    rx_ring[rx_head].rx_tick_ms = tick;
    rx_head = next_head;
}
HAL_StatusTypeDef CAN_Driver_Start(CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef filter = {0};
    rx_head = 0U;
    rx_tail = 0U;
    rx_dropped_count = 0U;
    sdo_head = 0U;
    sdo_tail = 0U;
    /*
     * Preserve the exact filter behavior previously used in main.c:
     * accept all standard CAN frames into FIFO0.
     */
    filter.FilterActivation = CAN_FILTER_ENABLE;
    filter.FilterBank = 0;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterIdHigh = 0x0000;
    filter.FilterIdLow = 0x0000;
    filter.FilterMaskIdHigh = 0x0000;
    filter.FilterMaskIdLow = 0x0000;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    if (HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (HAL_CAN_Start(hcan) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (HAL_CAN_ActivateNotification(
            hcan,
            CAN_IT_RX_FIFO0_MSG_PENDING |
            CAN_IT_TX_MAILBOX_EMPTY |
            CAN_IT_ERROR |
            CAN_IT_BUSOFF |
            CAN_IT_ERROR_PASSIVE |
            CAN_IT_ERROR_WARNING |
            CAN_IT_LAST_ERROR_CODE) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return HAL_OK;
}
/* All CAN writes from the application must pass this single policy boundary.
 * WARNING: calls directly to HAL_CAN_AddTxMessage bypass this policy. */
static uint32_t CAN_Driver_LE32(const uint8_t *d)
{
    return (uint32_t)d[0] | ((uint32_t)d[1] << 8) |
           ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
}
static bool CAN_Driver_PowerStageOff(const axis_t *a)
{
    return (a->statusword & 0x0010U) == 0U &&
           (a->cia402_state == CIA402_STATE_SWITCH_ON_DISABLED ||
            a->cia402_state == CIA402_STATE_READY_TO_SWITCH_ON);
}
static bool CAN_Driver_ConfigAllowed(const axis_t *a, const uint8_t *d)
{
    /* R4: scoped writes, not arbitrary SDO downloads. The transaction owner
     * must obtain fresh disabled-state feedback before opening this scope. */
    if (!a->config_write_active || a->safety_gate_ok ||
        Motion_GetAuthState(a) != MOTION_AUTH_DISABLED ||
        !CAN_Driver_PowerStageOff(a) ||
        (a->nmt_state != 0x05U && a->nmt_state != 0x7FU)) return false;
    uint16_t index = (uint16_t)d[1] | ((uint16_t)d[2] << 8);
    uint32_t value = CAN_Driver_LE32(d + 4);
    if (d[0] == 0x23U) {
        if (index == 0x60FFU && d[3] == 0U) return value == 0U;
        if (index == 0x607AU && d[3] == 0U)
            return a->bench_window_valid && a->bench_reference_validated &&
                   (int32_t)value == a->actual_position &&
                   (int32_t)value >= a->bench_min && (int32_t)value <= a->bench_max;
        if (index == 0x607DU && (d[3] == 1U || d[3] == 2U))
            return a->bench_window_valid && a->bench_reference_validated &&
                   a->bench_min < a->bench_max &&
                   a->actual_position >= a->bench_min && a->actual_position <= a->bench_max &&
                   (int32_t)value == (d[3] == 1U ? a->bench_min : a->bench_max);
    }
    /* These are reserved for the later PDO/SYNC configuration owner. */
    if (d[0] != 0x2FU || d[5] != 0U || d[6] != 0U || d[7] != 0U ||
        a->nmt_state != 0x7FU) return false;
    if (index == 0x60C2U) return d[3] == 1U ? (d[4] == 10U || d[4] == 20U) :
                                  d[3] == 2U && d[4] == 0xFDU;
    if (d[3] != 2U) return false;
    if (index == 0x1400U) return d[4] == 255U; /* RPDO1 stays asynchronous. */
    return (index == 0x1401U || index == 0x1800U || index == 0x1801U) &&
           (d[4] == 1U || d[4] == 255U);
}
static bool CAN_Driver_IsAllowed(const CAN_TxHeaderTypeDef *h, const uint8_t *d)
{
    if (h == NULL || d == NULL || h->IDE != CAN_ID_STD || h->RTR != CAN_RTR_DATA)
        return false;
    const uint32_t id = h->StdId;
    /* R6: SYNC has its own global scheduler authorization; no motion gate. */
    if (id == CANOPEN_SYNC_COB_ID)
        return h->DLC == 0U && CANopen_SYNC_IsEnabled() &&
               !CANopen_SYNC_HasTxFault() && !CANopen_SYNC_GetState()->tx_pending;
    if (id == APP_SDO_REQUEST_COB_ID(APP_X_NODE_ID) || id == APP_SDO_REQUEST_COB_ID(APP_Z_NODE_ID)) {
        if (h->DLC != 8U) return false;
        /* R1: expedited SDO upload only. */
        if (d[0] == 0x40U) return CAN_Driver_LE32(d + 4) == 0U;
        return CAN_Driver_ConfigAllowed(id == APP_SDO_REQUEST_COB_ID(APP_X_NODE_ID) ? &axis_x : &axis_z, d);
    }
    /* R3: addressed start/pre-op, never broadcast or reset. Do not remove
     * the PDO stopping path by entering pre-op with a live power stage. */
    if (id == 0U) {
        if (h->DLC != 2U || (d[1] != APP_X_NODE_ID && d[1] != APP_Z_NODE_ID)) return false;
        const axis_t *a = d[1] == APP_X_NODE_ID ? &axis_x : &axis_z;
        if (d[0] == 0x01U) return true;
        return d[0] == 0x80U && CAN_Driver_PowerStageOff(a) &&
               Motion_GetAuthState(a) == MOTION_AUTH_DISABLED && !a->safety_gate_ok;
    }
    const axis_t *a = NULL;
    if (id == AXIS_RPDO1_COB_ID(APP_X_NODE_ID) || id == AXIS_RPDO2_COB_ID(APP_X_NODE_ID)) a = &axis_x;
    else if (id == AXIS_RPDO1_COB_ID(APP_Z_NODE_ID) || id == AXIS_RPDO2_COB_ID(APP_Z_NODE_ID)) a = &axis_z;
    else return false;
    motion_auth_state_t auth = Motion_GetAuthState(a);
    if (id == a->rpdo1_cob_id && h->DLC == 7U) {
        uint16_t cw = (uint16_t)d[0] | ((uint16_t)d[1] << 8);
        uint32_t submode = CAN_Driver_LE32(d + 3);
        if (submode != a->drive_submode_0x3202) return false;
        bool same_mode = a->current_mode != 0 && (int8_t)d[2] == a->current_mode;
        /* R2: stop access is independent of arm/auth/gate. Halt carries
         * Enable Operation bits, so it must not enable an inactive drive. */
        if (same_mode && (cw == 0x0006U || cw == 0x0002U)) return true;
        if (same_mode && cw == 0x010FU &&
            a->cia402_state == CIA402_STATE_OPERATION_ENABLED) return true;
        if (same_mode && (cw == 0x0000U || cw == 0x0080U))
            return a->fault_reset_active && !Motion_IsSystemArmed() &&
                   auth == MOTION_AUTH_FAULT && !a->safety_gate_ok &&
                   a->cia402_state == CIA402_STATE_FAULT && (a->statusword & 0x0010U) == 0U;
        /* R5: verified initialization may select PP or CSP on Shutdown.
         * All subsequent controlwords must match the verified mode. */
        if (CANopen_SYNC_IsEnabled() || CANopen_SYNC_GetState()->tx_pending ||
            CANopen_SYNC_GetState()->pending_target || !Motion_IsPermitted(a) || !a->prepared ||
            a->nmt_state != 0x05U || (int8_t)d[2] != a->requested_mode ||
            (a->requested_mode != 1 &&
             !(a->requested_mode == 8 && a->csp_pdo_verified && !CANopen_SYNC_HasTxFault())) ||
            (a->requested_mode == 1 && a->csp_pdo_verified))
            return false;
        if (auth == MOTION_AUTH_INITIALIZING && !a->safety_gate_ok) {
            if (cw == 0x0006U) return CAN_Driver_PowerStageOff(a);
            if (!same_mode) return false;
            if (cw == 0x0007U) return a->cia402_state == CIA402_STATE_READY_TO_SWITCH_ON;
            return cw == 0x000FU && a->cia402_state == CIA402_STATE_SWITCHED_ON &&
                   Motion_IsEnableSequenceActive(a);
        }
        return a->requested_mode == 1 && same_mode && a->safety_gate_ok &&
               (auth == MOTION_AUTH_READY || auth == MOTION_AUTH_MOVING) &&
               a->cia402_state == CIA402_STATE_OPERATION_ENABLED &&
               (cw == 0x001FU || cw == 0x000FU);
    }
    if (id == a->rpdo2_cob_id && h->DLC == 8U) {
        int32_t target = (int32_t)CAN_Driver_LE32(d);
        uint32_t velocity = CAN_Driver_LE32(d + 4);
        if (a->current_mode == 8 && a->requested_mode == 8) {
            const canopen_sync_state_t *s = CANopen_SYNC_GetState();
            uint8_t bit = a == &axis_x ? 1U : 2U;
            int32_t prev = (s->target_history_mask & bit) ?
                s->last_confirmed_target[bit == 1U ? 0U : 1U] : a->csp_initial_target;
            int64_t delta = (int64_t)target - prev;
            return a->csp_pdo_verified && s->enabled && s->target_gated &&
                !CANopen_SYNC_HasTxFault() && (s->required_targets & bit) &&
                !s->pending_target && !s->tx_pending && !(s->confirmed_targets & bit) &&
                Motion_IsPermitted(a) && a->prepared && a->safety_gate_ok &&
                a->nmt_state == 0x05U && a->cia402_state == CIA402_STATE_OPERATION_ENABLED &&
                (auth == MOTION_AUTH_READY || auth == MOTION_AUTH_MOVING) &&
                a->bench_window_valid && a->bench_reference_validated &&
                target >= a->bench_min && target <= a->bench_max &&
                delta >= -1 && delta <= 1 && velocity <= MOTION_LAB_MAX_VELOCITY;
        }
        return !a->csp_pdo_verified && !CANopen_SYNC_IsEnabled() && Motion_IsPermitted(a) && a->prepared && a->safety_gate_ok &&
               a->nmt_state == 0x05U && a->current_mode == 1 && a->requested_mode == 1 &&
               a->cia402_state == CIA402_STATE_OPERATION_ENABLED &&
               (auth == MOTION_AUTH_READY || auth == MOTION_AUTH_MOVING) &&
               a->bench_window_valid && a->bench_reference_validated &&
               target >= a->bench_min && target <= a->bench_max &&
               velocity > 0U && velocity <= MOTION_LAB_MAX_VELOCITY;
    }
    return false;
}
__attribute__((weak)) void CAN_Driver_ServiceRx(void) {}
HAL_StatusTypeDef CAN_Driver_Transmit(
    CAN_HandleTypeDef *hcan,
    CAN_TxHeaderTypeDef *tx_header,
    uint8_t *data,
    uint32_t *mailbox)
{
    HAL_StatusTypeDef status;
    uint32_t primask;
    /* Validate all pointers before accessing them. */
    if ((hcan == NULL) ||
        (tx_header == NULL) ||
        (data == NULL) ||
        (mailbox == NULL))
    {
        return HAL_ERROR;
    }
#if CAN_LOOPBACK_TEST == 1U
    /*
     * Experimental transmissions are permitted only
     * in internal loopback mode.
     *
     * Fail closed if the CAN controller is in normal mode.
     */
    if (hcan->Init.Mode != CAN_MODE_LOOPBACK)
    {
        return HAL_ERROR;
    }
#endif
    /* Never wait with interrupts masked or inside an ISR. Recheck both the
     * policy and mailbox availability atomically at the actual enqueue. */
    const bool may_wait = __get_IPSR() == 0U && __get_PRIMASK() == 0U &&
                          __get_BASEPRI() == 0U;
    const uint32_t start = HAL_GetTick();
    uint32_t attempts = 0U;
    for (;;) {
        if (may_wait) CAN_Driver_ServiceRx();
        primask = __get_PRIMASK();
        __disable_irq();
        uint32_t free_mb = HAL_CAN_GetTxMailboxesFreeLevel(hcan);
        if (!CAN_Driver_IsAllowed(tx_header, data) ||
            !CANopen_SYNC_GateAllowsTx(tx_header, data)) {
            CAN_Driver_RecordTxFailure(hcan, tx_header, free_mb, false, HAL_ERROR);
            __set_PRIMASK(primask);
            return HAL_ERROR;
        }
        /* Logical reservation: leave one mailbox available for the timer
         * ISR while SYNC is active. The check and enqueue are atomic. */
        uint32_t reserve = CANopen_SYNC_IsEnabled() &&
            tx_header->StdId != CANOPEN_SYNC_COB_ID ? 1U : 0U;
        if (free_mb > reserve) {
            status = HAL_CAN_AddTxMessage(hcan, tx_header, data, mailbox);
            if (status != HAL_OK)
                CAN_Driver_RecordTxFailure(hcan, tx_header, free_mb, true, status);
            __set_PRIMASK(primask);
            return status;
        }
        /* Iteration cap is a secondary escape if SysTick is not advancing. */
        if (!may_wait || (uint32_t)(HAL_GetTick() - start) >= CAN_DRIVER_TX_WAIT_MS || ++attempts >= 100000U) {
            status = may_wait ? HAL_TIMEOUT : HAL_BUSY;
            CAN_Driver_RecordTxFailure(hcan, tx_header, free_mb, true, status);
            __set_PRIMASK(primask);
            return status;
        }
        __set_PRIMASK(primask);
    }
}
HAL_StatusTypeDef CAN_Driver_Receive(
    CAN_HandleTypeDef *hcan,
    CAN_RxHeaderTypeDef *rx_header,
    uint8_t *data)
{
    (void)hcan;

    if ((rx_header == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }
    can_driver_rx_frame_t frame;
    if (!CAN_Driver_PopRxTimestamped(&frame))
    {
        return HAL_ERROR;
    }
    *rx_header = frame.header;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        data[i] = frame.data[i];
    }
    return HAL_OK;
}
