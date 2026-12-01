#ifndef TIMING_LOG_H
#define TIMING_LOG_H

#include <stdint.h>
#include <stdbool.h>

#define TIMING_LOG_CAPACITY 2048U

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
} timing_log_entry_t;

void TimingLog_Init(void);

void TimingLog_Start(void);

void TimingLog_Stop(void);

bool TimingLog_IsRunning(void);

void TimingLog_Clear(void);

uint32_t TimingLog_GetCount(void);

bool TimingLog_Record(
    const timing_log_entry_t *entry);

const timing_log_entry_t *TimingLog_GetEntry(
    uint32_t index);

#endif
