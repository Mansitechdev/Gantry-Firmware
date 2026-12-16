/* timing_log.h — Fixed-capacity RAM timing samples and capture state. Depends on application capacity; no UART or CAN operations. */
#ifndef TIMING_LOG_H
#define TIMING_LOG_H

#include <stdint.h>
#include <stdbool.h>
#include "app_config.h"

#define TIMING_LOG_TARGET_X 1U
#define TIMING_LOG_TARGET_Z 2U

typedef struct
{
    uint32_t cycle;
    uint32_t sync_request_dwt;
    uint32_t sync_tx_complete_dwt;

    uint32_t x1_tpdo2_rx_dwt;
    uint32_t x2_tpdo2_rx_dwt;

    int32_t x1_position;
    int32_t x2_position;

    uint8_t flags;
    /* Valid only for axes in target_valid_mask. X/Z, not X1/X2. */
    uint8_t target_valid_mask;
    int32_t x_target;
    int32_t z_target;
} timing_log_entry_t;

/* Reset RAM capture count and running flag before use. */
void TimingLog_Init(void);

/* Clear logical sample count and enable capture; overwrites previous capture on record. */
void TimingLog_Start(void);

/* Stop recording while retaining records; no arguments or result. */
void TimingLog_Stop(void);

/* Return capture-running flag. */
bool TimingLog_IsRunning(void);

/* Stop and clear logical count; existing RAM bytes are not erased. */
void TimingLog_Clear(void);

/* Return retained sample count. */
uint32_t TimingLog_GetCount(void);

/* Append supplied sample to active buffer if valid and capacity remains; true on record, false otherwise. */
bool TimingLog_Record(
    const timing_log_entry_t *entry);

/* Return a pointer to retained sample at index, or NULL if out of range; read after capture stops. */
const timing_log_entry_t *TimingLog_GetEntry(
    uint32_t index);

#endif
