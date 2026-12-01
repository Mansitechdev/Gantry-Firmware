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
/* Latched until SYNC is explicitly reinitialized or restarted. */
static volatile bool sync_tx_fault = false;
/* Tick when a SYNC frame was submitted to CAN hardware. */
static volatile uint32_t sync_tx_start_ms = 0U;
/* Prevent repeated abort requests for the same SYNC. */
static volatile bool sync_abort_requested = false;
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

    sync_state.scheduled_ts = 0U;
    sync_state.tx_complete_ts = 0U;

    sync_state.tx_mailbox = 0U;
    sync_state.tx_pending = false;

    sync_abort_requested = false;

    sync_tx_fault = false;
}


/* =========================================================
 * Start
 *
 * This does NOT immediately transmit SYNC.
 * It only arms the hardware-timer scheduler.
 * =========================================================
 */

HAL_StatusTypeDef CANopen_SYNC_Start(uint32_t period_ms)
{
    if (period_ms == 0U)
    {
        return HAL_ERROR;
    }

    /* Explicitly fail closed after any latched SYNC fault. A fresh firmware
       initialization after a reviewed recovery is required to clear it. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (sync_tx_fault || sync_state.tx_pending || sync_state.enabled)
    {
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }

    sync_state.period_ms = period_ms;
    sync_state.timer_ticks = 0U;
    sync_state.cycle_count = 0U;
    sync_state.scheduled_ts = 0U;
    sync_state.tx_complete_ts = 0U;
    sync_state.tx_mailbox = 0U;
    /* No pending TX exists, as checked above. Do NOT clear sync_tx_fault. */
    sync_abort_requested = false;
    sync_state.enabled = true;

    __set_PRIMASK(primask);
    return HAL_OK;
}


/* =========================================================
 * Stop
 * =========================================================
 */

void CANopen_SYNC_Stop(void)
{
    sync_state.enabled = false;
    sync_state.timer_ticks = 0U;

    /*
     * Do not clear tx_pending here.
     * A previously submitted CAN frame may still
     * be awaiting completion or abort.
     */
}

/* =========================================================
 * SYNC transmit
 *
 * Standard CANopen SYNC:
 * COB-ID = 0x080
 * DLC    = 0
 * =========================================================
 */


HAL_StatusTypeDef CANopen_SYNC_Send(void)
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

    status = CAN_Driver_Transmit(
        &hcan1,
        &header,
        data,
        &mailbox
    );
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
    if (!sync_state.enabled)
    {
        return;
    }

    sync_state.timer_ticks++;

    if (sync_state.timer_ticks < sync_state.period_ms)
    {
        return;
    }

    sync_state.timer_ticks = 0U;

    /*
     * Previous SYNC has not completed.
     * Stop scheduling rather than overwrite its timestamp.
     */
    if (sync_state.tx_pending)
    {
        sync_tx_fault = true;
        sync_state.enabled = false;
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
    }
    else
    {
        sync_tx_fault = true;
        sync_state.enabled = false;
    }
}



/* =========================================================
 * CAN TX-complete hook
 *
 * Called from the HAL CAN mailbox-complete callbacks.
 * =========================================================
 */

void CANopen_SYNC_OnTxComplete(uint32_t mailbox)
{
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
    }
    sync_state.tx_pending = false;
}

void CANopen_SYNC_OnTxAbort(uint32_t mailbox)
{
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
    sync_tx_fault = true;
    sync_state.enabled = false;
    sync_state.tx_pending = false;
}


void CANopen_SYNC_OnCanError(uint32_t error_code)
{
    uint32_t mailbox_errors = 0U;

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
    if (!sync_state.tx_pending)
    {
        return;
    }

    uint32_t now_ms = HAL_GetTick();

    if ((uint32_t)(now_ms - sync_tx_start_ms) <
        sync_state.period_ms)
    {
        return;
    }

    /* The SYNC completion deadline has expired. */
    sync_tx_fault = true;
    sync_state.enabled = false;

    /*
     * Request cancellation only once.
     * HAL_OK does not guarantee the frame was cancelled.
     */
    if (!sync_abort_requested)
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        if (sync_state.tx_pending &&
            !sync_abort_requested)
        {
            sync_abort_requested = true;

            (void)HAL_CAN_AbortTxRequest(
                &hcan1,
                sync_state.tx_mailbox
            );
        }

        __set_PRIMASK(primask);
    }

    /*
     * Keep tx_pending set until a completion/abort
     * callback or explicit verified recovery.
     */
}

