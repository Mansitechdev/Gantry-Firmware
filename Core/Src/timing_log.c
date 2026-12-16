/* timing_log.c — Fixed-capacity RAM timing samples and capture state. Depends on application capacity; no UART or CAN operations. */
#include "timing_log.h"
#include <stddef.h>

static timing_log_entry_t timing_log[TIMING_LOG_CAPACITY];

static volatile uint32_t timing_log_count = 0U;
static volatile bool timing_log_running = false;

void TimingLog_Init(void)
{
    timing_log_count = 0U;
    timing_log_running = false;
}

void TimingLog_Start(void)
{
    timing_log_count = 0U;
    timing_log_running = true;
}

void TimingLog_Stop(void)
{
    timing_log_running = false;
}

bool TimingLog_IsRunning(void)
{
    return timing_log_running;
}

void TimingLog_Clear(void)
{
    timing_log_running = false;
    timing_log_count = 0U;
}

uint32_t TimingLog_GetCount(void)
{
    return timing_log_count;
}

bool TimingLog_Record(
    const timing_log_entry_t *entry)
{
    if (entry == NULL ||
        (entry->target_valid_mask & ~(TIMING_LOG_TARGET_X | TIMING_LOG_TARGET_Z)) != 0U)
    {
        return false;
    }

    if (!timing_log_running)
    {
        return false;
    }

    if (timing_log_count >= TIMING_LOG_CAPACITY)
    {
        timing_log_running = false;
        return false;
    }

    timing_log[timing_log_count] = *entry;
    if ((entry->target_valid_mask & TIMING_LOG_TARGET_X) == 0U)
        timing_log[timing_log_count].x_target = 0;
    if ((entry->target_valid_mask & TIMING_LOG_TARGET_Z) == 0U)
        timing_log[timing_log_count].z_target = 0;
    timing_log_count++;

    return true;
}

const timing_log_entry_t *TimingLog_GetEntry(
    uint32_t index)
{
    if (index >= timing_log_count)
    {
        return NULL;
    }

    return &timing_log[index];
}
