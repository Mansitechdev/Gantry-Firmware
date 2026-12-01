#ifndef CANOPEN_SYNC_H
#define CANOPEN_SYNC_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* Standard CANopen SYNC COB-ID */
#define CANOPEN_SYNC_COB_ID        0x080U

/* Initial Stage 2b test period */
#define CANOPEN_SYNC_DEFAULT_MS    20U

typedef struct
{
    volatile bool enabled;

    volatile uint32_t period_ms;
    volatile uint32_t timer_ticks;

    volatile uint32_t cycle_count;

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
void CANopen_SYNC_Init(void);

HAL_StatusTypeDef CANopen_SYNC_Start(uint32_t period_ms);

void CANopen_SYNC_Stop(void);

HAL_StatusTypeDef CANopen_SYNC_Send(void);

uint32_t CANopen_SYNC_GetCycleCount(void);

bool CANopen_SYNC_IsEnabled(void);
bool CANopen_SYNC_HasTxFault(void);

/*
 * Hardware callback hooks.
 *
 * Do NOT call these from the main polling loop.
 */
void CANopen_SYNC_TimerTick(void);

void CANopen_SYNC_OnTxComplete(uint32_t mailbox);

void CANopen_SYNC_OnTxAbort(uint32_t mailbox);

void CANopen_SYNC_OnCanError(uint32_t error_code);

void CANopen_SYNC_CheckTimeout(void);
/* Read-only access for later RAM logger */
const canopen_sync_state_t *CANopen_SYNC_GetState(void);

#endif /* CANOPEN_SYNC_H */
