/* csp.c — Fixed-point trajectory generator, feedback checks and transport-independent run loop. Depends on app_config/csp_config and injected transport callbacks. */
#include "csp.h"
#include "csp_config.h"
#include "lab_motion_limits.h"
#include <stddef.h>

static uint64_t magnitude(int64_t v)
{
    return v < 0 ? (uint64_t)(-v) : (uint64_t)v;
}

bool Csp_GeneratorInit(csp_generator_t *g, uint8_t mask,
                       const csp_axis_plan_t plans[2])
{
    if (g == NULL) return false;
    *g = (csp_generator_t){0};
    if (plans == NULL || mask == 0U || (mask & ~3U) != 0U) return false;
    uint64_t longest = 0U;
    for (unsigned i = 0; i < 2; ++i) {
        if ((mask & (1U << i)) == 0U) continue;
        const csp_axis_plan_t *a = &plans[i];
        const int64_t end = (int64_t)a->start + a->delta;
        const uint64_t distance = magnitude(a->delta);
        if (a->minimum >= a->maximum || a->start < a->minimum ||
            a->start > a->maximum || end < a->minimum || end > a->maximum ||
            distance > MOTION_LAB_MAX_DELTA) return false;
        g->axis[i] = *a;
        if (distance > longest) longest = distance;
    }
    /* Both axes share the same number of cycles. The integer tenths
     * accumulator never advances by more than three tenths per cycle. */
    const uint64_t numerator =
        longest * CSP_SCALE * CSP_BASELINE_PERIOD_MS;
    const uint64_t denominator =
        CSP_STEP_MAX_TENTHS * CSP_CYCLE_PERIOD_MS;

    g->cycles = (uint32_t)(
        (numerator + denominator - 1U) / denominator);
    if (g->cycles == 0U) g->cycles = 1U;
    g->next_cycle = 1U;
    g->mask = mask;
    g->initialized = true;
    return true;
}

bool Csp_GeneratorNext(csp_generator_t *g, csp_point_t *point)
{
    if (g == NULL || point == NULL || !g->initialized ||
        g->next_cycle > g->cycles) return false;
    *point = (csp_point_t){0};
    point->cycle = g->next_cycle;
    for (unsigned i = 0; i < 2; ++i) {
        if ((g->mask & (1U << i)) == 0U) continue;
        const csp_axis_plan_t *a = &g->axis[i];
        const int64_t step = (int64_t)a->delta * CSP_SCALE * point->cycle /
                             g->cycles;
        point->position_tenths[i] = (int64_t)a->start * CSP_SCALE + step;
        /* Quantize displacement toward start, not absolute coordinates.
         * Integer drive targets can change by one unit; the fractional
         * trajectory itself is capped at 0.3 units per cycle. */
        point->target[i] = (int32_t)((int64_t)a->start + step / CSP_SCALE);
    }
    ++g->next_cycle;
    return true;
}

csp_check_t Csp_CheckFeedback(csp_check_t *latch,
                             const csp_generator_t *g,
                             const csp_point_t *point,
                             const csp_feedback_t feedback[2],
                             const csp_feedback_limits_t *limits,
                             bool sync_ok)
{
    if (latch == NULL) return CSP_CHECK_INVALID;
    if (*latch != CSP_CHECK_OK) return *latch;
    if (g == NULL || !g->initialized || point == NULL || feedback == NULL ||
        limits == NULL || point->cycle == 0U || point->cycle > g->cycles ||
        point->cycle >= g->next_cycle || limits->max_age_ms == 0U)
        return *latch = CSP_CHECK_INVALID;
    if (!sync_ok) return *latch = CSP_CHECK_SYNC;
    int64_t error[2] = {0, 0};
    for (unsigned i = 0; i < 2; ++i) {
        if ((g->mask & (1U << i)) == 0U) continue;
        const csp_feedback_t *f = &feedback[i];
        const csp_axis_plan_t *a = &g->axis[i];
        if (!f->valid || f->cycle != point->cycle || f->age_ms > limits->max_age_ms)
            return *latch = CSP_CHECK_STALE;
        if (!f->drive_ok) return *latch = CSP_CHECK_DRIVE;
        if (f->position < a->minimum || f->position > a->maximum ||
            point->target[i] < a->minimum || point->target[i] > a->maximum)
            return *latch = CSP_CHECK_WINDOW;
        error[i] = (int64_t)point->target[i] - f->position;
        if (magnitude(error[i]) > limits->max_follow_error)
            return *latch = CSP_CHECK_FOLLOWING;
    }
    if (g->mask == (CSP_AXIS_X | CSP_AXIS_Z) &&
        magnitude(error[0] - error[1]) > limits->max_axis_error_difference)
        return *latch = CSP_CHECK_SKEW;
    return CSP_CHECK_OK;
}

static csp_desk_run_report_t run(uint8_t mask, const csp_axis_plan_t plans[2],
                                 const csp_feedback_limits_t *limits,
                                 const csp_desk_transport_t *t, uint32_t hold)
{
    csp_desk_run_report_t r = { .reason = CSP_CHECK_INVALID };
    csp_generator_t g;
    if (t == NULL || t->cancelled == NULL || t->exchange == NULL ||
        t->record == NULL || t->abort == NULL || limits == NULL ||
        limits->max_age_ms == 0U || !Csp_GeneratorInit(&g, mask, plans)) return r;
    r.reason = CSP_CHECK_OK;
    const uint32_t total=g.cycles+2U*hold;
    csp_generator_t check=g;
    check.cycles=total;
    for (uint32_t cycle=1U; cycle<=total; ++cycle) {
        csp_point_t point={0};
        if (cycle>hold && cycle<=hold+g.cycles) {
            if (!Csp_GeneratorNext(&g,&point)) { r.reason=CSP_CHECK_INVALID; break; }
        } else {
            for (unsigned i=0;i<2;++i) if (mask & (1U<<i)) {
                point.target[i]=g.axis[i].start+(cycle<=hold?0:g.axis[i].delta);
                point.position_tenths[i]=(int64_t)point.target[i]*CSP_SCALE;
            }
        }
        point.cycle=cycle;
        check.next_cycle=cycle+1U;
        csp_feedback_t f[2] = {0};
        bool sync_ok = false;
        if (t->cancelled(t->context)) { r.reason = CSP_CHECK_CANCELLED; break; }
        ++r.attempted_cycles;
        if (!t->exchange(t->context, mask, &point, f, &sync_ok)) {
            r.reason = t->cancelled(t->context) ? CSP_CHECK_CANCELLED : CSP_CHECK_TRANSPORT; break;
        }
        if (t->cancelled(t->context)) { r.reason = CSP_CHECK_CANCELLED; break; }
        /* Only current, valid feedback contributes to observed metrics. */
        int64_t error[2]={0,0};
        uint8_t valid=0U;
        for (unsigned i=0;i<2;++i) if ((mask & (1U<<i)) && sync_ok &&
            f[i].valid && f[i].cycle==point.cycle && f[i].age_ms<=limits->max_age_ms) {
            valid|=(uint8_t)(1U<<i);
            r.final_position[i]=f[i].position;
            error[i]=(int64_t)point.target[i]-f[i].position;
            uint32_t m=(uint32_t)magnitude(error[i]);
            if (m>r.max_follow_error[i]) r.max_follow_error[i]=m;
        }
        r.final_valid_mask=valid;
        if (valid==3U) {
            uint64_t m=magnitude(error[0]-error[1]);
            uint32_t bounded=m>UINT32_MAX?UINT32_MAX:(uint32_t)m;
            if (bounded>r.max_axis_error_difference) r.max_axis_error_difference=bounded;
        }
        if (Csp_CheckFeedback(&r.reason, &check, &point, f, limits, sync_ok) != CSP_CHECK_OK) break;
        if (!t->record(t->context, mask, &point, f)) {
            r.reason = t->cancelled(t->context) ? CSP_CHECK_CANCELLED : CSP_CHECK_LOG; break;
        }
        ++r.accepted_cycles;
    }
    if (r.reason != CSP_CHECK_OK) {
        r.abort_requested = true;
        t->abort(t->context, mask, r.reason);
    }
    return r;
}

csp_desk_run_report_t Csp_RunDesk(uint8_t mask, const csp_axis_plan_t plans[2],
                                 const csp_feedback_limits_t *limits,
                                 const csp_desk_transport_t *t)
{
    return run(mask,plans,limits,t,0U);
}
csp_desk_run_report_t Csp_RunHeldDesk(uint8_t mask, const csp_axis_plan_t plans[2],
                                     const csp_feedback_limits_t *limits,
                                     const csp_desk_transport_t *t)
{
    return run(mask,plans,limits,t,CSP_HOLD_CYCLES);
}
