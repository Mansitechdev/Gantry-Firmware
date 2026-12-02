#include "csp_exchange.h"
#include <stddef.h>
/* Conservative host-model budgets, not validated scheduler deadlines.
 * Actual scheduler must separately enforce target-before-SYNC. */
#define CX_TARGET_BUDGET_MS 8U
#define CX_SYNC_BUDGET_MS 12U
#define CX_FEEDBACK_BUDGET_MS 8U
static bool fail(cx_state_t *s) { if (s) s->stage=CX_FAILED; return false; }
static uint8_t first(uint8_t mask) { return (mask & 1U) ? 1U : 2U; }
bool Cx_Begin(cx_state_t *s, uint8_t mask, uint32_t previous_cycle, uint32_t now)
{
    if (!s || !mask || (mask & ~3U)) return fail(s);
    *s=(cx_state_t){.stage=CX_QUEUE,.mask=mask,.remaining=mask,.axis=first(mask),.previous_cycle=previous_cycle,.start_ms=now};
    return true;
}
bool Cx_Poll(cx_state_t *s, uint32_t now, bool healthy)
{
    if (!s || !healthy || s->stage==CX_FAILED) return fail(s);
    if (s->stage==CX_DONE) return true;
    uint32_t elapsed=now-s->start_ms;
    if ((s->stage==CX_QUEUE || s->stage==CX_TX) && elapsed>=CX_TARGET_BUDGET_MS) return fail(s);
    if (s->stage==CX_SYNC && elapsed>=CX_SYNC_BUDGET_MS) return fail(s);
    if (s->stage==CX_FEEDBACK && now-s->sync_ms>=CX_FEEDBACK_BUDGET_MS) return fail(s);
    return true;
}
bool Cx_Queued(cx_state_t *s, uint8_t axis, uint32_t now)
{
    if (!Cx_Poll(s,now,true) || s->stage!=CX_QUEUE || axis!=s->axis) return fail(s);
    s->stage=CX_TX; return true;
}
bool Cx_Confirmed(cx_state_t *s, uint8_t axis, uint32_t now)
{
    if (!Cx_Poll(s,now,true) || s->stage!=CX_TX || axis!=s->axis) return fail(s);
    s->remaining &= (uint8_t)~axis;
    if (s->remaining) { s->axis=first(s->remaining); s->stage=CX_QUEUE; }
    else s->stage=CX_SYNC;
    return true;
}
bool Cx_SyncCompleted(cx_state_t *s, uint32_t cycle, uint32_t now)
{
    if (!Cx_Poll(s,now,true) || s->stage!=CX_SYNC || cycle!=s->previous_cycle+1U) return fail(s);
    s->sync_ms=now; s->stage=CX_FEEDBACK; return true;
}
bool Cx_Feedback(cx_state_t *s, uint32_t cycle, uint8_t fresh_mask, uint32_t now)
{
    if (!Cx_Poll(s,now,true) || s->stage!=CX_FEEDBACK || cycle!=s->previous_cycle+1U) return fail(s);
    if ((fresh_mask & s->mask)!=s->mask) return false;
    s->stage=CX_DONE; return true;
}
