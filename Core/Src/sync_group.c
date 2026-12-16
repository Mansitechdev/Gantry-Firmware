/* sync_group.c — Legacy X1/X2 synchronization-group health/state model. Retained separately from current X/Z CSP exchange; depends on axis state. */
#include "sync_group.h"
#include <stddef.h>
/* =========================================================
 * Internal helpers
 * =========================================================
 */

static bool SyncGroup_IsAxisStateAllowed(
    const axis_t *axis)
{
    if (axis == NULL)
    {
        return false;
    }

    switch (axis->cia402_state)
    {
        case CIA402_STATE_SWITCH_ON_DISABLED:
        case CIA402_STATE_READY_TO_SWITCH_ON:
        case CIA402_STATE_SWITCHED_ON:
        case CIA402_STATE_OPERATION_ENABLED:
            return true;

        default:
            return false;
    }
}


static bool SyncGroup_IsAxisFaulted(
    const axis_t *axis)
{
    if (axis == NULL)
    {
        return true;
    }

    return
        (axis->cia402_state == CIA402_STATE_FAULT) ||
        (axis->cia402_state == CIA402_STATE_FAULT_REACTION_ACTIVE);
}


static bool SyncGroup_IsHeartbeatFresh(
    const axis_t *axis,
    uint32_t now_ms,
    uint32_t timeout_ms)
{
    if (axis == NULL)
    {
        return false;
    }

    if (axis->heartbeat_last_seen_ms == 0U)
    {
        return false;
    }

    return
        ((uint32_t)(now_ms -
                    axis->heartbeat_last_seen_ms)
         <= timeout_ms);
}


static bool SyncGroup_IsFeedbackValid(
    const axis_t *axis)
{
    if (axis == NULL)
    {
        return false;
    }

    /*
     * TPDO2 carries Actual Position.
     * A non-zero interrupt timestamp means that at least
     * one valid TPDO2 has been received.
     */
    return (axis->tpdo2_rx_dwt != 0U);
}


static bool SyncGroup_IsFeedbackFresh(
    const axis_t *axis,
    uint32_t now_ms,
    uint32_t timeout_ms)
{
    if (axis == NULL)
    {
        return false;
    }

    if (axis->tpdo2_last_seen_ms == 0U)
    {
        return false;
    }

    return
        ((uint32_t)(now_ms -
        		axis->tpdo2_last_seen_ms)
         <= timeout_ms);
}


/* =========================================================
 * Public functions
 * =========================================================
 */

void SyncGroup_Init(
    sync_group_t *group,
    axis_t *x1,
    axis_t *x2,
    uint32_t heartbeat_timeout_ms,
    uint32_t feedback_timeout_ms)
{
    if (group == NULL)
    {
        return;
    }

    group->x1 = x1;
    group->x2 = x2;

    group->cycle_number = 0U;

    group->x1_position = 0;
    group->x2_position = 0;

    group->x1_tpdo_timestamp = 0U;
    group->x2_tpdo_timestamp = 0U;

    group->x1_feedback_age_ms = 0U;
    group->x2_feedback_age_ms = 0U;

    group->feedback_skew_cycles = 0;

    group->heartbeat_timeout_ms =
        heartbeat_timeout_ms;

    group->feedback_timeout_ms =
        feedback_timeout_ms;

    group->state =
        SYNC_GROUP_STATE_NOT_READY;

    group->flags =
        SYNC_GROUP_FLAG_NONE;
}


void SyncGroup_Update(
    sync_group_t *group,
    uint32_t now_ms)
{
    if (group == NULL)
    {
        return;
    }

    uint32_t flags =
        SYNC_GROUP_FLAG_NONE;


    /* -----------------------------------------------------
     * Axis existence
     * -----------------------------------------------------
     */

    if ((group->x1 == NULL) ||
        (group->x1->node_id == 0U))
    {
        flags |= SYNC_GROUP_FLAG_X1_MISSING;
    }

    if ((group->x2 == NULL) ||
        (group->x2->node_id == 0U))
    {
        flags |= SYNC_GROUP_FLAG_X2_MISSING;
    }


    /* -----------------------------------------------------
     * X1 checks
     * -----------------------------------------------------
     */

    if ((flags & SYNC_GROUP_FLAG_X1_MISSING) == 0U)
    {
        group->x1_position =
            group->x1->actual_position;

        group->x1_tpdo_timestamp =
            group->x1->tpdo2_rx_dwt;

        if (group->x1->tpdo2_last_seen_ms != 0U)
        {
            group->x1_feedback_age_ms =
                (uint32_t)(
                    now_ms - group->x1->tpdo2_last_seen_ms);
        }
        else
        {
            group->x1_feedback_age_ms =
                UINT32_MAX;
        }

        if (!SyncGroup_IsHeartbeatFresh(
                group->x1,
                now_ms,
                group->heartbeat_timeout_ms))
        {
            flags |=
                SYNC_GROUP_FLAG_X1_HEARTBEAT_STALE;
        }

        if (!SyncGroup_IsFeedbackValid(group->x1))
        {
            flags |=
                SYNC_GROUP_FLAG_X1_FEEDBACK_INVALID;
        }

        if (!SyncGroup_IsFeedbackFresh(
                group->x1,
                now_ms,
                group->feedback_timeout_ms))
        {
            flags |=
                SYNC_GROUP_FLAG_X1_FEEDBACK_STALE;
        }

        if (SyncGroup_IsAxisFaulted(group->x1))
        {
            flags |=
                SYNC_GROUP_FLAG_X1_FAULT;
        }

        if (!SyncGroup_IsAxisStateAllowed(group->x1))
        {
            flags |=
                SYNC_GROUP_FLAG_X1_STATE_INVALID;
        }
    }


    /* -----------------------------------------------------
     * X2 checks
     * -----------------------------------------------------
     */

    if ((flags & SYNC_GROUP_FLAG_X2_MISSING) == 0U)
    {
        group->x2_position =
            group->x2->actual_position;

        group->x2_tpdo_timestamp =
            group->x2->tpdo2_rx_dwt;

        if (group->x2->tpdo2_last_seen_ms != 0U)
        {
            group->x2_feedback_age_ms =
                (uint32_t)(
                    now_ms -
                    group->x2->tpdo2_last_seen_ms);
        }
        else
        {
            group->x2_feedback_age_ms =
                UINT32_MAX;
        }

        if (!SyncGroup_IsHeartbeatFresh(
                group->x2,
                now_ms,
                group->heartbeat_timeout_ms))
        {
            flags |=
                SYNC_GROUP_FLAG_X2_HEARTBEAT_STALE;
        }

        if (!SyncGroup_IsFeedbackValid(group->x2))
        {
            flags |=
                SYNC_GROUP_FLAG_X2_FEEDBACK_INVALID;
        }

        if (!SyncGroup_IsFeedbackFresh(
                group->x2,
                now_ms,
                group->feedback_timeout_ms))
        {
            flags |=
                SYNC_GROUP_FLAG_X2_FEEDBACK_STALE;
        }

        if (SyncGroup_IsAxisFaulted(group->x2))
        {
            flags |=
                SYNC_GROUP_FLAG_X2_FAULT;
        }

        if (!SyncGroup_IsAxisStateAllowed(group->x2))
        {
            flags |=
                SYNC_GROUP_FLAG_X2_STATE_INVALID;
        }
    }


    /* -----------------------------------------------------
     * X1/X2 TPDO timing skew
     *
     * Signed subtraction remains wrap-safe for short
     * intervals as long as the actual separation is
     * much less than 2^31 DWT cycles.
     * -----------------------------------------------------
     */

    if ((group->x1_tpdo_timestamp != 0U) &&
        (group->x2_tpdo_timestamp != 0U))
    {
        group->feedback_skew_cycles =
            (int32_t)(
                group->x2_tpdo_timestamp -
                group->x1_tpdo_timestamp);
    }
    else
    {
        group->feedback_skew_cycles = 0;
    }

    /*
     * Preserve latched faults after the group has been aborted.
     * Do not overwrite the reason for a previous abort.
     */
    if (group->state == SYNC_GROUP_STATE_ABORTED)
    {
        flags |= group->flags;
    }

    group->flags = flags;



    /* -----------------------------------------------------
     * State handling
     * -----------------------------------------------------
     */

    if (flags == SYNC_GROUP_FLAG_NONE)
    {
        if (group->state !=
            SYNC_GROUP_STATE_ACTIVE)
        {
            group->state =
                SYNC_GROUP_STATE_READY;
        }
    }
    else
    {
        /*
         * If a group was actively synchronizing and one
         * axis disappears / becomes stale / faults,
         * immediately mark the group aborted.
         */
        if (group->state ==
            SYNC_GROUP_STATE_ACTIVE)
        {
            group->state =
                SYNC_GROUP_STATE_ABORTED;
        }
        else if (group->state !=
                 SYNC_GROUP_STATE_ABORTED)
        {
            group->state =
                SYNC_GROUP_STATE_NOT_READY;
        }
    }
}
bool SyncGroup_CanStart(
    sync_group_t *group,
    uint32_t now_ms)
{
    if (group == NULL)
    {
        return false;
    }

    SyncGroup_Update(group, now_ms);

    if ((group->x1 == NULL) ||
        (group->x2 == NULL))
    {
        return false;
    }

    if ((group->x1->cia402_state !=
         CIA402_STATE_OPERATION_ENABLED) ||
        (group->x2->cia402_state !=
         CIA402_STATE_OPERATION_ENABLED))
    {
        return false;
    }
    /* Both axes require validated position references */

    if ((!group->x1->bench_reference_validated) ||
        (!group->x2->bench_reference_validated))
    {
        return false;
    }

    return
        (group->state == SYNC_GROUP_STATE_READY) &&
        (group->flags == SYNC_GROUP_FLAG_NONE);
}
void SyncGroup_Start(
    sync_group_t *group,
    uint32_t now_ms)
{
    if (group == NULL)
    {
        return;
    }

    if (!SyncGroup_CanStart(
            group,
            now_ms))
    {
        return;
    }

    group->cycle_number = 0U;

    group->state =
        SYNC_GROUP_STATE_ACTIVE;
}


void SyncGroup_Stop(
    sync_group_t *group)
{
    if (group == NULL)
    {
        return;
    }

    group->state =
        SYNC_GROUP_STATE_NOT_READY;

    group->cycle_number = 0U;
}


void SyncGroup_Abort(
    sync_group_t *group,
    uint32_t flags)
{
    if (group == NULL)
    {
        return;
    }

    group->flags |= flags;

    group->state =
        SYNC_GROUP_STATE_ABORTED;
}


bool SyncGroup_IsHealthy(
    const sync_group_t *group)
{
    if (group == NULL)
    {
        return false;
    }

    return
        (group->flags ==
         SYNC_GROUP_FLAG_NONE);
}


void SyncGroup_SetCycleNumber(
    sync_group_t *group,
    uint32_t cycle_number)
{
    if (group == NULL)
    {
        return;
    }

    group->cycle_number =
        cycle_number;
}
const char *SyncGroup_StateToString(
    sync_group_state_t state)
{
    switch (state)
    {
        case SYNC_GROUP_STATE_UNINITIALIZED:
            return "UNINITIALIZED";

        case SYNC_GROUP_STATE_NOT_READY:
            return "NOT_READY";

        case SYNC_GROUP_STATE_READY:
            return "READY";

        case SYNC_GROUP_STATE_ACTIVE:
            return "ACTIVE";

        case SYNC_GROUP_STATE_ABORTED:
            return "ABORTED";

        default:
            return "UNKNOWN";
    }
}
