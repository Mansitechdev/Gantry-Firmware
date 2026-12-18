/* canopen_sync.c — Timer-driven SYNC and target mailbox ownership; tracks TX completion and first scheduler fault. Depends on HAL and CAN driver. Does not authorize physical motion. */
#include "app_config.h"
#include "axis.h"
#include "canopen_sync.h"
#include "can_driver.h"

extern CAN_HandleTypeDef hcan1;


/* =========================================================
 * CANopen SYNC state
 *
 * Firmware always boots with SYNC disabled.
 * =========================================================
 */

static canopen_sync_state_t sync_state;
/* Latched until an explicit, verified reset while stopped. */
static volatile bool sync_tx_fault = false;
/* Tick when a SYNC frame was submitted to CAN hardware. */
static volatile uint32_t sync_tx_start_ms = 0U;
/* Prevent repeated abort requests for the same SYNC. */
static volatile bool sync_abort_requested = false;
static volatile bool target_abort_requested = false;
static volatile uint8_t target_submission = 0U;
static volatile bool sync_submission = false;
static int32_t pending_position;

/* A free mailbox is not sufficient: its previous completion IRQ may still
 * be pending. At the start of a gated transaction all ownership is idle. */
static bool ControllerIdle(void)
{
    return HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 3U &&
        !__HAL_CAN_GET_FLAG(&hcan1, CAN_FLAG_RQCP0) &&
        !__HAL_CAN_GET_FLAG(&hcan1, CAN_FLAG_RQCP1) &&
        !__HAL_CAN_GET_FLAG(&hcan1, CAN_FLAG_RQCP2);
}

/* Caller holds interrupt exclusion (or is the equal-priority CAN/TIM ISR).
 * Cancel further SYNC before requesting abort of any outstanding target.
 * Abort requests do not certify physical stop or removal of drive buffers. */
static void LatchFaultDetail(sync_diag_t detail)
{
    if (sync_state.fault_detail==SYNC_DIAG_NONE) sync_state.fault_detail=detail;
}

static void FailGated(sync_diag_t detail)
{
    LatchFaultDetail(detail);
    sync_tx_fault = true;
    sync_state.enabled = false;
    sync_state.confirmed_targets = 0U;
    if (sync_state.pending_target && !target_abort_requested) {
        target_abort_requested = true;
        (void)HAL_CAN_AbortTxRequest(&hcan1, sync_state.target_mailbox);
    }
    if (sync_state.tx_pending && !sync_abort_requested) {
        sync_abort_requested = true;
        (void)HAL_CAN_AbortTxRequest(&hcan1, sync_state.tx_mailbox);
    }
}

/* =========================================================
 * Initialization
 * =========================================================
 */

void CANopen_SYNC_Init(void)
{
    sync_state.enabled = false;

    sync_state.period_ms = CANOPEN_SYNC_DEFAULT_MS;
    sync_state.timer_ticks = 0U;

    sync_state.cycle_count = 0U;
    sync_state.completed_cycle_count = 0U;
    sync_state.target_gated = false;
    sync_state.required_targets = 0U;
    sync_state.target_history_mask = 0U;
    sync_state.confirmed_targets = 0U;
    sync_state.pending_target = 0U;
    sync_state.target_mailbox = 0U;
    target_abort_requested = false;
    target_submission = 0U;
    sync_submission = false;

    sync_state.scheduled_ts = 0U;
    sync_state.tx_complete_ts = 0U;

    sync_state.tx_mailbox = 0U;
    sync_state.tx_pending = false;

    sync_abort_requested = false;

    sync_tx_fault = false;
    sync_state.fault_detail = SYNC_DIAG_NONE;
}


/* =========================================================
 * Start
 *
 * This does NOT immediately transmit SYNC.
 * It only arms the hardware-timer scheduler.
 * =========================================================
 */

/* Gated start: TIM6 runs free, so the first tick after Start can come at any
 * time in the next 1 ms. At a 1 ms period that left too little time for the
 * first target (17 Dec: Z, cycle 1, sync_fault 4). Ignore that first partial
 * tick so the first deadline is
 * between period_ms and period_ms + 1 ms after Start. */
static volatile bool gated_start_partial_tick = false;

static HAL_StatusTypeDef Start(uint32_t period_ms, uint8_t mask)
{
    if (period_ms == 0U || period_ms > 1000U)
    {
        return HAL_ERROR;
    }

    /* A latched fault requires an explicit stopped-state reset. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (sync_tx_fault || sync_state.tx_pending || sync_state.pending_target || sync_state.enabled ||
        hcan1.State != HAL_CAN_STATE_LISTENING ||
        (HAL_CAN_GetError(&hcan1) & HAL_CAN_ERROR_BOF) != 0U ||
        !ControllerIdle())
    {
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }

    sync_state.period_ms = period_ms;
    sync_state.timer_ticks = 0U;
    sync_state.cycle_count = 0U;
    sync_state.completed_cycle_count = 0U;
    sync_state.target_gated = false;
    sync_state.required_targets = 0U;
    sync_state.target_history_mask = 0U;
    sync_state.confirmed_targets = 0U;
    sync_state.pending_target = 0U;
    sync_state.target_mailbox = 0U;
    target_abort_requested = false;
    target_submission = 0U;
    sync_submission = false;
    sync_state.scheduled_ts = 0U;
    sync_state.tx_complete_ts = 0U;
    sync_state.tx_mailbox = 0U;
    /* No pending TX exists, as checked above. Do NOT clear sync_tx_fault. */
    sync_abort_requested = false;
    sync_state.target_gated = mask != 0U;
    sync_state.required_targets = mask;
    gated_start_partial_tick = mask != 0U;
    sync_state.enabled = true;

    __set_PRIMASK(primask);
    return HAL_OK;
}


HAL_StatusTypeDef CANopen_SYNC_Start(uint32_t period_ms)
{
    return Start(period_ms, 0U);
}

HAL_StatusTypeDef CANopen_SYNC_StartTargetGated(uint8_t axis_mask)
{
    if (axis_mask == 0U || (axis_mask & ~3U) != 0U) return HAL_ERROR;
    return Start(CSP_CYCLE_PERIOD_MS, axis_mask);
}

HAL_StatusTypeDef CANopen_SYNC_QueueTarget(uint8_t axis_bit, int32_t position,
                                          uint32_t profile_velocity)
{
    if (axis_bit != 1U && axis_bit != 2U) return HAL_ERROR;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!sync_state.enabled || !sync_state.target_gated || sync_tx_fault ||
        sync_state.tx_pending || sync_state.pending_target ||
        !(sync_state.required_targets & axis_bit) ||
        (sync_state.confirmed_targets & axis_bit) || !ControllerIdle()) {
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }
    CAN_TxHeaderTypeDef h = {0};
    h.StdId = axis_bit == 1U ? AXIS_RPDO2_COB_ID(APP_X_NODE_ID) : AXIS_RPDO2_COB_ID(APP_Z_NODE_ID);
    h.IDE = CAN_ID_STD; h.RTR = CAN_RTR_DATA; h.DLC = 8U;
    uint8_t data[8];
    for (unsigned i = 0; i < 4U; ++i) {
        data[i] = (uint8_t)((uint32_t)position >> (8U*i));
        data[i+4U] = (uint8_t)(profile_velocity >> (8U*i));
    }
    uint32_t mailbox = 0U;
    target_submission = axis_bit;
    /* Target authorization remains in the production CAN policy. */
    HAL_StatusTypeDef status = CAN_Driver_Transmit(&hcan1, &h, data, &mailbox);
    target_submission = 0U;
    if (status == HAL_OK && (mailbox == CAN_TX_MAILBOX0 || mailbox == CAN_TX_MAILBOX1 || mailbox == CAN_TX_MAILBOX2)) {
        sync_state.target_mailbox = mailbox;
        pending_position = position;
        sync_state.pending_target = axis_bit;
        target_abort_requested = false;
    } else {
        FailGated(SYNC_DIAG_TARGET_SUBMIT);
        if (status == HAL_OK) status = HAL_ERROR;
    }
    __set_PRIMASK(primask);
    return status;
}

bool CANopen_SYNC_GateAllowsTx(const CAN_TxHeaderTypeDef *h, const uint8_t *d)
{
    if (!sync_state.target_gated || !sync_state.enabled) return true;
    if (h->StdId == CANOPEN_SYNC_COB_ID) return sync_submission;
    if ((h->StdId == AXIS_RPDO2_COB_ID(APP_X_NODE_ID) && target_submission == 1U) ||
        (h->StdId == AXIS_RPDO2_COB_ID(APP_Z_NODE_ID) && target_submission == 2U)) return true;
    /* This is called ONLY after the existing R2 policy approves the stop. */
    if ((h->StdId == AXIS_RPDO1_COB_ID(APP_X_NODE_ID) || h->StdId == AXIS_RPDO1_COB_ID(APP_Z_NODE_ID)) && h->DLC == 7U) {
        uint16_t cw = (uint16_t)d[0] | ((uint16_t)d[1] << 8);
        if (cw == 0x0002U || cw == 0x0006U || cw == 0x010FU) {
            FailGated(SYNC_DIAG_STOP_REQUEST);
            return true;
        }
    }
    return false;
}

/* =========================================================
 * Stop
 * =========================================================
 */

void CANopen_SYNC_Stop(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (sync_state.target_gated && sync_state.enabled) FailGated(SYNC_DIAG_STOP_REQUEST);
    sync_state.enabled = false;
    sync_state.timer_ticks = 0U;
    __set_PRIMASK(primask);

    /*
     * Do not clear tx_pending here.
     * A previously submitted CAN frame may still
     * be awaiting completion or abort.
     */
}

HAL_StatusTypeDef CANopen_SYNC_FinishTargetGated(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!sync_state.enabled || !sync_state.target_gated || sync_tx_fault ||
        sync_state.pending_target || sync_state.tx_pending || sync_state.confirmed_targets ||
        sync_state.completed_cycle_count == 0U ||
        sync_state.completed_cycle_count != sync_state.cycle_count ||
        hcan1.State != HAL_CAN_STATE_LISTENING ||
        (HAL_CAN_GetError(&hcan1) & HAL_CAN_ERROR_BOF) != 0U || !ControllerIdle()) {
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }
    sync_state.enabled = false;
    sync_state.timer_ticks = 0U;
    sync_state.target_gated = false;
    sync_state.required_targets = 0U;
    sync_state.target_history_mask = 0U;
    __set_PRIMASK(primask);
    return HAL_OK;
}

HAL_StatusTypeDef CANopen_SYNC_ResetFault(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    /* Never discard a live mailbox or hide a bus-off condition. The HAL
     * bus-off flag may be sticky: a controlled CAN recovery is then needed. */
    if (sync_state.enabled || sync_state.tx_pending || sync_state.pending_target ||
        hcan1.State != HAL_CAN_STATE_LISTENING ||
        (HAL_CAN_GetError(&hcan1) & HAL_CAN_ERROR_BOF) != 0U ||
        !ControllerIdle()) {
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }
    sync_tx_fault = false;
    sync_state.fault_detail = SYNC_DIAG_NONE;
    sync_abort_requested = false;
    sync_state.target_gated = false;
    sync_state.required_targets = 0U;
    sync_state.target_history_mask = 0U;
    sync_state.confirmed_targets = 0U;
    target_abort_requested = false;
    sync_state.timer_ticks = 0U;
    __set_PRIMASK(primask);
    return HAL_OK;
}

/* =========================================================
 * SYNC transmit
 *
 * Standard CANopen SYNC:
 * COB-ID = 0x080
 * DLC    = 0
 * =========================================================
 */


static HAL_StatusTypeDef CANopen_SYNC_Send(void)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0};
    uint32_t mailbox = 0U;
    HAL_StatusTypeDef status;
    uint32_t primask;

    /*
     * Protect the pending-state check, CAN submission,
     * and mailbox assignment from interrupt preemption.
     */
    primask = __get_PRIMASK();
    __disable_irq();

    if (!sync_state.enabled || sync_tx_fault)
    {
        __set_PRIMASK(primask);
        return HAL_ERROR;
    }

    if (sync_state.tx_pending)
    {
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }

    header.StdId = CANOPEN_SYNC_COB_ID;
    header.ExtId = 0U;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 0U;
    header.TransmitGlobalTime = DISABLE;

    sync_submission = true;
    status = CAN_Driver_Transmit(
        &hcan1,
        &header,
        data,
        &mailbox
    );
    sync_submission = false;
    if (status == HAL_OK)
    {
        sync_state.tx_mailbox = mailbox;
        sync_tx_start_ms = HAL_GetTick();
        sync_abort_requested = false;
        sync_state.tx_pending = true;
    }
    /* Restore the previous interrupt state. */
    __set_PRIMASK(primask);

    return status;
}


/* =========================================================
 * Cycle counter
 * =========================================================
 */

bool CANopen_SYNC_GetCompletedCycle(canopen_sync_cycle_t *cycle)
{
    if (cycle == 0) return false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool ok = sync_state.enabled && !sync_tx_fault && !sync_state.tx_pending &&
        sync_state.cycle_count != 0U &&
        sync_state.completed_cycle_count == sync_state.cycle_count;
    if (ok) {
        cycle->cycle = sync_state.completed_cycle_count;
        cycle->period_ms = sync_state.period_ms;
        cycle->scheduled_dwt = sync_state.scheduled_ts;
        cycle->completed_dwt = sync_state.tx_complete_ts;
    }
    __set_PRIMASK(primask);
    return ok;
}

bool CANopen_SYNC_FeedbackIsCurrent(const canopen_sync_cycle_t *c,
                                    uint32_t rx, uint32_t now,
                                    uint32_t clocks_per_ms)
{
    if (c == 0 || c->cycle == 0U || c->period_ms == 0U || clocks_per_ms == 0U)
        return false;
    uint64_t wide_window = (uint64_t)c->period_ms * clocks_per_ms;
    if (wide_window > UINT32_MAX / 2U) return false;
    uint32_t window = (uint32_t)wide_window;
    uint32_t elapsed = now - c->scheduled_dwt;
    uint32_t completed = c->completed_dwt - c->scheduled_dwt;
    uint32_t arrival = rx - c->scheduled_dwt;
    /* Conservative: reject frames preceding the TX-complete callback, even
     * if delayed IRQ servicing may make a genuine response look early. */
    return completed < window && elapsed < window && arrival >= completed &&
        arrival <= elapsed && (uint32_t)(now - rx) < window;
}

uint32_t CANopen_SYNC_GetCycleCount(void)
{
    return sync_state.cycle_count;
}


/* =========================================================
 * Enabled state
 * =========================================================
 */

bool CANopen_SYNC_IsEnabled(void)
{
    return sync_state.enabled;
}


/* =========================================================
 * Hardware timer hook
 *
 * TIM6 currently provides a 1 ms tick.
 * A 20 ms SYNC period therefore occurs every 20 ticks.
 * =========================================================
 */


void CANopen_SYNC_TimerTick(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!sync_state.enabled)
    {
        __set_PRIMASK(primask);
        return;
    }

    if (gated_start_partial_tick)
    {
        gated_start_partial_tick = false;
        __set_PRIMASK(primask);
        return;
    }

    sync_state.timer_ticks++;

    if (sync_state.timer_ticks < sync_state.period_ms)
    {
        __set_PRIMASK(primask);
        return;
    }

    sync_state.timer_ticks = 0U;

    /*
     * Previous SYNC has not completed.
     * Stop scheduling rather than overwrite its timestamp.
     */
    if (sync_state.target_gated && (sync_state.tx_pending || sync_state.pending_target ||
        sync_state.confirmed_targets != sync_state.required_targets || !ControllerIdle())) {
        FailGated(sync_state.tx_pending ? SYNC_DIAG_DEADLINE_SYNC_PENDING :
                  sync_state.pending_target ? SYNC_DIAG_DEADLINE_TARGET_PENDING :
                  sync_state.confirmed_targets != sync_state.required_targets ?
                    SYNC_DIAG_DEADLINE_TARGET_MISSING : SYNC_DIAG_DEADLINE_CONTROLLER_BUSY);
        __set_PRIMASK(primask);
        return;
    }
    if (sync_state.tx_pending)
    {
        LatchFaultDetail(SYNC_DIAG_DEADLINE_SYNC_PENDING);
        sync_tx_fault = true;
        sync_state.enabled = false;
        __set_PRIMASK(primask);
        return;
    }

    /*
     * Timestamp when this SYNC was scheduled.
     * This is not the actual bus transmission time.
     */
    sync_state.scheduled_ts = DWT->CYCCNT;

    HAL_StatusTypeDef status = CANopen_SYNC_Send();

    if (status == HAL_OK)
    {
        /*
         * Successfully submitted to the CAN controller.
         * Bus transmission completion is tracked separately.
         */
        sync_state.cycle_count++;
        sync_state.confirmed_targets = 0U;
    }
    else
    {
        if (sync_state.target_gated) FailGated(SYNC_DIAG_SYNC_SUBMIT);
        else { LatchFaultDetail(SYNC_DIAG_SYNC_SUBMIT); sync_tx_fault = true; sync_state.enabled = false; }
    }
    __set_PRIMASK(primask);
}



/* =========================================================
 * CAN TX-complete hook
 *
 * Called from the HAL CAN mailbox-complete callbacks.
 * =========================================================
 */

void CANopen_SYNC_OnTxComplete(uint32_t mailbox)
{
    if (sync_state.pending_target && mailbox == sync_state.target_mailbox) {
        if (sync_state.enabled && sync_state.target_gated && !sync_tx_fault) {
            sync_state.last_confirmed_target[sync_state.pending_target == 1U ? 0U : 1U] = pending_position;
            sync_state.target_history_mask |= sync_state.pending_target;
            sync_state.confirmed_targets |= sync_state.pending_target;
        }
        sync_state.pending_target = 0U;
        return;
    }
    if (!sync_state.tx_pending)
    {
        return;
    }

    /*
     * Ignore completions belonging to SDO/PDO/etc.
     */
    if (mailbox != sync_state.tx_mailbox)
    {
        return;
    }
    /*
     * Closer STM32-side approximation of the point
     * where the SYNC frame completed transmission.
     */
    /* A late TX-complete after stop, timeout, or error is not a valid
       completion for timing statistics. It only releases mailbox ownership. */
    if (sync_state.enabled && !sync_tx_fault)
    {
        sync_state.tx_complete_ts = DWT->CYCCNT;
        sync_state.completed_cycle_count = sync_state.cycle_count;
    }
    sync_state.tx_pending = false;
}

void CANopen_SYNC_OnTxAbort(uint32_t mailbox)
{
    if (sync_state.pending_target && mailbox == sync_state.target_mailbox) {
        sync_state.pending_target = 0U;
        FailGated(SYNC_DIAG_TARGET_ABORT);
        return;
    }
    /*
     * Ignore aborts belonging to SDO or other
     * transmissions.
     */
    if (!sync_state.tx_pending)
    {
        return;
    }

    if (mailbox != sync_state.tx_mailbox)
    {
        return;
    }

    /* The pending SYNC was aborted. */
    LatchFaultDetail(SYNC_DIAG_SYNC_ABORT);
    sync_tx_fault = true;
    sync_state.enabled = false;
    sync_state.tx_pending = false;
}


void CANopen_SYNC_OnCanError(uint32_t error_code)
{
    uint32_t mailbox_errors = 0U;

    /* HAL reports a terminal ALST/TERR for the matching mailbox after
     * clearing its completion flag. Bus-off leaves ownership unresolved. */
    if (sync_state.pending_target) {
        uint32_t target_errors = sync_state.target_mailbox == CAN_TX_MAILBOX0 ?
            (HAL_CAN_ERROR_TX_ALST0 | HAL_CAN_ERROR_TX_TERR0) :
            sync_state.target_mailbox == CAN_TX_MAILBOX1 ?
            (HAL_CAN_ERROR_TX_ALST1 | HAL_CAN_ERROR_TX_TERR1) :
            (HAL_CAN_ERROR_TX_ALST2 | HAL_CAN_ERROR_TX_TERR2);
        if ((error_code & target_errors) != 0U) {
            sync_state.pending_target = 0U;
            FailGated(SYNC_DIAG_TARGET_CAN_ERROR);
        }
    }
    if (sync_state.target_gated && sync_state.enabled && (error_code & HAL_CAN_ERROR_BOF))
        FailGated(SYNC_DIAG_BUS_OFF);
    /* A bus-off between SYNC frames is also a scheduler fault. */
    if ((error_code & HAL_CAN_ERROR_BOF) != 0U) {
        LatchFaultDetail(SYNC_DIAG_BUS_OFF);
        sync_tx_fault = true;
        sync_state.enabled = false;
    }
    if (!sync_state.tx_pending)
    {
        return;
    }

    /*
     * Identify errors belonging to the mailbox
     * currently assigned to SYNC.
     */
    switch (sync_state.tx_mailbox)
    {
        case CAN_TX_MAILBOX0:
            mailbox_errors =
                HAL_CAN_ERROR_TX_ALST0 |
                HAL_CAN_ERROR_TX_TERR0;
            break;

        case CAN_TX_MAILBOX1:
            mailbox_errors =
                HAL_CAN_ERROR_TX_ALST1 |
                HAL_CAN_ERROR_TX_TERR1;
            break;

        case CAN_TX_MAILBOX2:
            mailbox_errors =
                HAL_CAN_ERROR_TX_ALST2 |
                HAL_CAN_ERROR_TX_TERR2;
            break;

        default:
            LatchFaultDetail(SYNC_DIAG_INVALID_MAILBOX);
            sync_tx_fault = true;
            sync_state.enabled = false;
            return;
    }

    /*
     * A matching mailbox TX error or controller
     * bus-off condition invalidates the SYNC cycle.
     */
    if ((error_code &
         (mailbox_errors | HAL_CAN_ERROR_BOF)) != 0U)
    {
        LatchFaultDetail(SYNC_DIAG_SYNC_CAN_ERROR);
        sync_tx_fault = true;
        sync_state.enabled = false;

        /*
         * Keep tx_pending set until the mailbox
         * completion/abort or explicit recovery.
         */
    }
}



/* =========================================================
 * Read-only state access
 * =========================================================
 */

const canopen_sync_state_t *CANopen_SYNC_GetState(void)
{
    return &sync_state;
}


bool CANopen_SYNC_HasTxFault(void)
{
    return sync_tx_fault;
}


void CANopen_SYNC_CheckTimeout(void)
{
    /* Check and latch under the same interrupt exclusion as completion.
     * Do not turn a frame that has just completed into a false timeout. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (sync_state.tx_pending &&
        (uint32_t)(HAL_GetTick() - sync_tx_start_ms) >= sync_state.period_ms) {
        LatchFaultDetail(SYNC_DIAG_SYNC_TIMEOUT);
        sync_tx_fault = true;
        sync_state.enabled = false;
        if (!sync_abort_requested) {
            sync_abort_requested = true;
            (void)HAL_CAN_AbortTxRequest(&hcan1, sync_state.tx_mailbox);
        }
        /* Only the completion/abort callback releases tx_pending. */
    }
    __set_PRIMASK(primask);
}
