/* canopen_sync.h — Timer-driven SYNC and target mailbox ownership; tracks TX completion and first scheduler fault. Depends on HAL and CAN driver. Does not authorize physical motion. */
#ifndef CANOPEN_SYNC_H
#define CANOPEN_SYNC_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include "app_config.h"

/* Standard CANopen SYNC COB-ID */
#define CANOPEN_SYNC_COB_ID        0x080U


/* First latched scheduler fault, diagnostic only. Numeric IDs are stable. */
typedef enum {
    SYNC_DIAG_NONE=0,
    SYNC_DIAG_TARGET_SUBMIT=1,
    SYNC_DIAG_STOP_REQUEST=2,
    SYNC_DIAG_DEADLINE_SYNC_PENDING=3,
    SYNC_DIAG_DEADLINE_TARGET_PENDING=4,
    SYNC_DIAG_DEADLINE_TARGET_MISSING=5,
    SYNC_DIAG_DEADLINE_CONTROLLER_BUSY=6,
    SYNC_DIAG_SYNC_SUBMIT=7,
    SYNC_DIAG_TARGET_ABORT=8,
    SYNC_DIAG_SYNC_ABORT=9,
    SYNC_DIAG_TARGET_CAN_ERROR=10,
    SYNC_DIAG_BUS_OFF=11,
    SYNC_DIAG_INVALID_MAILBOX=12,
    SYNC_DIAG_SYNC_CAN_ERROR=13,
    SYNC_DIAG_SYNC_TIMEOUT=14
} sync_diag_t;

typedef struct
{
    volatile bool enabled;
    volatile sync_diag_t fault_detail;

    volatile uint32_t period_ms;
    volatile uint32_t timer_ticks;

    volatile uint32_t cycle_count; /* submitted, not completed */
    volatile uint32_t completed_cycle_count;
    /* Internal target-gated transport used by the CSP production adapter. */
    volatile bool target_gated;
    volatile uint8_t required_targets;
    volatile uint8_t confirmed_targets;
    volatile uint8_t pending_target;
    volatile uint32_t target_mailbox;
    volatile uint8_t target_history_mask;
    volatile int32_t last_confirmed_target[2];

    /*
     * DWT timestamps.
     *
     * scheduled_ts:
     * timestamp when the hardware-timer scheduler says
     * this SYNC cycle should be generated.
     *
     * tx_complete_ts:
     * timestamp taken later from CAN TX-complete callback.
     */
    volatile uint32_t scheduled_ts;
    volatile uint32_t tx_complete_ts;

    /*
     * Mailbox used for the most recently queued SYNC.
     * Needed so TX-complete callbacks can distinguish
     * SYNC from unrelated CAN traffic.
     */
    volatile uint32_t tx_mailbox;

    volatile bool tx_pending;

} canopen_sync_state_t;


/* Public control API */
/* Initialize stopped scheduler, timestamps and fault latch before scheduling; no inputs or return. */
void CANopen_SYNC_Init(void);

/* Request ungated scheduler at period_ms; HAL status. Caller must enforce disabled-drive diagnostic prerequisites. */
HAL_StatusTypeDef CANopen_SYNC_Start(uint32_t period_ms);

/* Stop scheduling without discarding live mailbox ownership; no inputs or return. Not physical drive disable. */
void CANopen_SYNC_Stop(void);
/* Clean transport completion only; does not disable a drive or certify standstill. */
/* Finish clean gated schedule only with idle transport and completed cycles; HAL status. Does not disable axes. */
HAL_StatusTypeDef CANopen_SYNC_FinishTargetGated(void);
/* Explicit reset: stopped, no pending frame, all mailboxes idle, no bus-off. */
/* Clear latch only with stopped, idle CAN, no pending frames or bus-off; HAL status. Caller also checks drives off. */
HAL_StatusTypeDef CANopen_SYNC_ResetFault(void);

/* Internal transport for the CSP adapter. It does NOT authorize mode 8,
 * bypass the CAN policy, or prove that a particular drive consumed an RPDO.
 * One target frame at a time; all required TXOK callbacks before each SYNC. */
/* Start compile-time period with selected axis bits 1/2; returns HAL status. Caller owns motion/session preflight. */
HAL_StatusTypeDef CANopen_SYNC_StartTargetGated(uint8_t axis_mask);
/* Queue selected axis target/velocity through guarded CAN path; HAL status. Requires active gated schedule and idle mailbox; waits for callback separately. */
HAL_StatusTypeDef CANopen_SYNC_QueueTarget(uint8_t axis_bit, int32_t position,
                                          uint32_t profile_velocity);
/* Called by the CAN driver inside its enqueue critical section, AFTER R1-R6.
 * Reject unrelated traffic during gated cycles; an already-authorized stop
 * cancels the gated schedule before enqueue. */
/* Check already policy-approved header/data against current scheduler scope; true permits submission. Called under enqueue interrupt exclusion. */
bool CANopen_SYNC_GateAllowsTx(const CAN_TxHeaderTypeDef *header,
                              const uint8_t *data);

/* Coherent completed-cycle snapshot; queued SYNC is not evidence. */
typedef struct {
    uint32_t cycle, period_ms, scheduled_dwt, completed_dwt;
} canopen_sync_cycle_t;
/* Copy coherent completed-cycle snapshot to output; true only if a valid completed cycle is available. */
bool CANopen_SYNC_GetCompletedCycle(canopen_sync_cycle_t *cycle);
/* Conservative arrival-time association, not a drive-provided cycle ID. */
/* Check cycle, RX/now DWT cycles and clocks per ms against current-period timing window; true if temporally associated. */
bool CANopen_SYNC_FeedbackIsCurrent(const canopen_sync_cycle_t *cycle,
                                    uint32_t rx_dwt, uint32_t now_dwt,
                                    uint32_t clocks_per_ms);

/* Return submitted SYNC count, not TX-completed count. */
uint32_t CANopen_SYNC_GetCycleCount(void);

/* Return current scheduler-enabled flag, not drive enable state. */
bool CANopen_SYNC_IsEnabled(void);
/* Return latched scheduler TX fault; does not clear it. */
bool CANopen_SYNC_HasTxFault(void);

/*
 * Hardware callback hooks.
 *
 * Do NOT call these from the main polling loop.
 */
/* Advance scheduler on TIM6 tick; conditionally submit SYNC. ISR only; no arguments or result. */
void CANopen_SYNC_TimerTick(void);

/* Process HAL mailbox TX completion for owned target/SYNC; ISR context. Ignores unrelated callbacks. */
void CANopen_SYNC_OnTxComplete(uint32_t mailbox);

/* Process HAL mailbox abort for owned target/SYNC; ISR context. No automatic retry. */
void CANopen_SYNC_OnTxAbort(uint32_t mailbox);

/* Classify HAL CAN error bits and latch relevant scheduler fault; callback context. */
void CANopen_SYNC_OnCanError(uint32_t error_code);

/* Check pending SYNC timeout and request abort if necessary; cooperative call, no return. */
void CANopen_SYNC_CheckTimeout(void);
/* Read-only access for later RAM logger */
/* Return scheduler-owned live state for observation; fields may change in interrupts. */
const canopen_sync_state_t *CANopen_SYNC_GetState(void);

#endif /* CANOPEN_SYNC_H */
