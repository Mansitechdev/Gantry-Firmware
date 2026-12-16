/* sync_group.h — Legacy X1/X2 synchronization-group health/state model. Retained separately from current X/Z CSP exchange; depends on axis state. */
#ifndef SYNC_GROUP_H
#define SYNC_GROUP_H

#include "axis.h"

#include <stdint.h>
#include <stdbool.h>

/* =========================================================
 * Synchronization group state
 * =========================================================
 */

typedef enum
{
    SYNC_GROUP_STATE_UNINITIALIZED = 0,
    SYNC_GROUP_STATE_NOT_READY,
    SYNC_GROUP_STATE_READY,
    SYNC_GROUP_STATE_ACTIVE,
    SYNC_GROUP_STATE_ABORTED
} sync_group_state_t;


/* =========================================================
 * Synchronization group fault / status flags
 * =========================================================
 */

#define SYNC_GROUP_FLAG_NONE               0x00000000UL

#define SYNC_GROUP_FLAG_X1_MISSING         (1UL << 0)
#define SYNC_GROUP_FLAG_X2_MISSING         (1UL << 1)

#define SYNC_GROUP_FLAG_X1_HEARTBEAT_STALE (1UL << 2)
#define SYNC_GROUP_FLAG_X2_HEARTBEAT_STALE (1UL << 3)

#define SYNC_GROUP_FLAG_X1_FEEDBACK_STALE  (1UL << 4)
#define SYNC_GROUP_FLAG_X2_FEEDBACK_STALE  (1UL << 5)

#define SYNC_GROUP_FLAG_X1_FEEDBACK_INVALID (1UL << 6)
#define SYNC_GROUP_FLAG_X2_FEEDBACK_INVALID (1UL << 7)

#define SYNC_GROUP_FLAG_X1_STATE_INVALID   (1UL << 8)
#define SYNC_GROUP_FLAG_X2_STATE_INVALID   (1UL << 9)

#define SYNC_GROUP_FLAG_X1_FAULT           (1UL << 10)
#define SYNC_GROUP_FLAG_X2_FAULT           (1UL << 11)

/* SYNC scheduler/transmission failure */
#define SYNC_GROUP_FLAG_SYNC_TX_FAILED     (1UL << 12)


/* Convert group state to a diagnostic string; no state change. */
const char *SyncGroup_StateToString(
    sync_group_state_t state);
typedef struct
{
    axis_t *x1;
    axis_t *x2;

    uint32_t cycle_number;

    int32_t x1_position;
    int32_t x2_position;

    uint32_t x1_tpdo_timestamp;
    uint32_t x2_tpdo_timestamp;

    uint32_t x1_feedback_age_ms;
    uint32_t x2_feedback_age_ms;

    int32_t feedback_skew_cycles;

    uint32_t heartbeat_timeout_ms;
    uint32_t feedback_timeout_ms;

    sync_group_state_t state;

    uint32_t flags;

} sync_group_t;


/* =========================================================
 * Public interface
 * =========================================================
 */

/* Initialize caller-owned legacy group with two axes and heartbeat/feedback timeouts ms. */
void SyncGroup_Init(
    sync_group_t *group,
    axis_t *x1,
    axis_t *x2,
    uint32_t heartbeat_timeout_ms,
    uint32_t feedback_timeout_ms);

/* Refresh group state/flags from cached axes at now ms; no motion authorization. */
void SyncGroup_Update(
    sync_group_t *group,
    uint32_t now_ms);

/* Evaluate legacy group readiness using supplied time; true if ready. */
bool SyncGroup_CanStart(
    sync_group_t *group,
    uint32_t now_ms);

/* Update legacy state for a start request at now ms; no direct drive enable. */
void SyncGroup_Start(
    sync_group_t *group,
    uint32_t now_ms);

/* Set legacy group inactive according to existing state logic; no physical stop claim. */
void SyncGroup_Stop(
    sync_group_t *group);

/* Latch legacy group aborted state and fault flags; no physical stop claim. */
void SyncGroup_Abort(
    sync_group_t *group,
    uint32_t flags);

/* Return cached legacy group health result. */
bool SyncGroup_IsHealthy(
    const sync_group_t *group);

/* Update caller-owned legacy cycle counter for group. */
void SyncGroup_SetCycleNumber(
    sync_group_t *group,
    uint32_t cycle_number);

#endif
