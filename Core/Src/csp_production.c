#include "csp_production.h"
#include "csp_exchange.h"
#include "canopen_sync.h"
#include "canopen_pdo.h"
#include "can_driver.h"
#include "motion_control.h"
#include "lab_motion_limits.h"
#include "timing_log.h"
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

extern axis_t axis_x, axis_z;
static axis_t *const axes[2] = { &axis_x, &axis_z };
#define CSP_FEEDBACK_MAX_AGE_MS 20U
#define CSP_FOLLOW_MAX 20U
#define CSP_AXIS_ERROR_MAX 10U
#define CSP_POLL_ITERATIONS_MAX 1000000U

static bool delta_token(const char **p, int32_t *delta)
{
    const char *s = *p;
    if (*s != ' ' && *s != '\t') return false;
    while (*s == ' ' || *s == '\t') ++s;
    if (!isdigit((unsigned char)*s) && *s != '+' && *s != '-') return false;
    char *end;
    long v = strtol(s, &end, 10);
    if (end == s || v < -MOTION_LAB_MAX_DELTA || v > MOTION_LAB_MAX_DELTA ||
        (*end && *end != ' ' && *end != '\t')) return false;
    *delta = (int32_t)v;
    *p = end;
    return true;
}

bool CspProduction_Parse(const char *s, uint8_t *mask, int32_t delta[2])
{
    if (!s || !mask || !delta || strncmp(s, "csp ", 4U)) return false;
    s += 4;
    while (*s == ' ' || *s == '\t') ++s;
    uint8_t m;
    if (!strncmp(s, "xz", 2U)) { m=3U; s+=2; }
    else if (*s=='x') { m=1U; ++s; }
    else if (*s=='z') { m=2U; ++s; }
    else return false;
    int32_t d[2]={0};
    if (!delta_token(&s, &d[m==2U ? 1U : 0U])) return false;
    if (m==3U && !delta_token(&s, &d[1])) return false;
    while (*s==' ' || *s=='\t') ++s;
    if (*s) return false;
    *mask=m; delta[0]=d[0]; delta[1]=d[1];
    return true;
}

static bool power_off(const axis_t *a)
{
    return !(a->statusword & 0x0010U) &&
        (a->cia402_state==CIA402_STATE_SWITCH_ON_DISABLED ||
         a->cia402_state==CIA402_STATE_READY_TO_SWITCH_ON);
}

bool CspProduction_Healthy(uint8_t mask, uint32_t hb_timeout, bool gate_required)
{
    if (!mask || (mask & ~3U) || !hb_timeout || !Motion_IsSystemArmed() ||
        CANopen_SYNC_HasTxFault()) return false;
    uint32_t now=HAL_GetTick();
    const canopen_sync_state_t *sync=CANopen_SYNC_GetState();
    if (gate_required && (!sync->enabled || !sync->target_gated ||
                         sync->required_targets!=mask)) return false;
    for (unsigned i=0;i<2;++i) {
        const axis_t *a=axes[i];
        if (!a->csp_pdo_verified || a->nmt_state!=0x05U ||
            !a->heartbeat_last_seen_ms || now-a->heartbeat_last_seen_ms>hb_timeout)
            return false;
        if (!(mask & (1U<<i))) {
            if (!power_off(a) || a->safety_gate_ok) return false;
            continue;
        }
        if (!Motion_IsPermitted(a) || Motion_GetAuthState(a)!=MOTION_AUTH_READY ||
            !a->prepared || a->current_mode!=8 || a->requested_mode!=8 ||
            a->cia402_state!=CIA402_STATE_OPERATION_ENABLED || (a->statusword & 0x0008U) ||
            a->safety_gate_ok!=gate_required || !a->bench_window_valid ||
            !a->bench_reference_validated || a->actual_position<a->bench_min ||
            a->actual_position>a->bench_max) return false;
    }
    return true;
}

typedef struct {
    const csp_production_hooks_t *hooks;
    csp_production_report_t *report;
    uint8_t mask;
    timing_log_entry_t sample;
} run_context_t;

static bool cancelled(void *context)
{
    run_context_t *c=context;
    return c->hooks->cancelled(c->hooks->context);
}

static bool healthy(run_context_t *c)
{
    return !cancelled(c) && c->hooks->session_ok(c->hooks->context) &&
        CspProduction_Healthy(c->mask, c->hooks->heartbeat_timeout_ms, true);
}

/* Both timestamps must be from after the same completed SYNC, not cached
 * values from a preceding cycle. The driver has no explicit cycle ID. */
static uint8_t feedback_snapshot(run_context_t *c, const canopen_sync_cycle_t *cycle,
                                 csp_feedback_t f[2])
{
    uint32_t now=DWT->CYCCNT, ms=HAL_GetTick();
    uint8_t mask=0U;
    for (unsigned i=0;i<2;++i) if (c->mask & (1U<<i)) {
        const axis_t *a=axes[i];
        uint32_t age1=ms-a->tpdo1_last_seen_ms, age2=ms-a->tpdo2_last_seen_ms;
        if (!a->tpdo1_valid || !a->tpdo2_valid || age1>CSP_FEEDBACK_MAX_AGE_MS ||
            age2>CSP_FEEDBACK_MAX_AGE_MS ||
            !CANopen_SYNC_FeedbackIsCurrent(cycle,a->tpdo1_rx_dwt,now,c->hooks->clocks_per_ms) ||
            !CANopen_SYNC_FeedbackIsCurrent(cycle,a->tpdo2_rx_dwt,now,c->hooks->clocks_per_ms)) continue;
        f[i]=(csp_feedback_t){.cycle=cycle->cycle,.age_ms=age1>age2?age1:age2,
            .position=a->actual_position,.valid=true,
            .drive_ok=a->current_mode==8 && a->cia402_state==CIA402_STATE_OPERATION_ENABLED &&
                      !(a->statusword & 0x0008U)};
        if (i==0U) { c->sample.x1_tpdo2_rx_dwt=a->tpdo2_rx_dwt; c->sample.x1_position=a->actual_position; }
        else { c->sample.x2_tpdo2_rx_dwt=a->tpdo2_rx_dwt; c->sample.x2_position=a->actual_position; }
        mask|=(uint8_t)(1U<<i);
    }
    return mask;
}

static bool exchange(void *context, uint8_t mask, const csp_point_t *point,
                     csp_feedback_t f[2], bool *sync_ok)
{
    run_context_t *c=context;
    cx_state_t phase;
    canopen_sync_cycle_t cycle={0};
    *sync_ok=false;
    c->sample=(timing_log_entry_t){0};
    if (!point || !point->cycle || mask!=c->mask ||
        !Cx_Begin(&phase,mask,point->cycle-1U,HAL_GetTick())) return false;
    const canopen_sync_state_t *s=CANopen_SYNC_GetState();
    for (uint32_t iteration=0U;iteration<CSP_POLL_ITERATIONS_MAX;++iteration) {
        CAN_Driver_ServiceRx(); /* drains RX and services the existing timeout/health policy */
        uint32_t ms=HAL_GetTick();
        if (!Cx_Poll(&phase,ms,healthy(c))) return false;
        /* Snapshot the ISR-owned state atomically. Never infer confirmation
         * from enqueue success or allow a later SYNC to confirm an old cycle. */
        uint32_t irq=__get_PRIMASK(); __disable_irq();
        uint32_t submitted=s->cycle_count, completed=s->completed_cycle_count;
        uint8_t confirmed=s->confirmed_targets, pending=s->pending_target;
        __set_PRIMASK(irq);
        if (phase.stage==CX_QUEUE || phase.stage==CX_TX) {
            if (submitted!=phase.previous_cycle || completed!=phase.previous_cycle) return false;
            uint8_t bit=phase.axis;
            if (phase.stage==CX_QUEUE) {
                if (pending || (confirmed & bit) || !Cx_Queued(&phase,bit,ms) ||
                    CANopen_SYNC_QueueTarget(bit,point->target[bit==1U?0U:1U],0U)!=HAL_OK)
                    return false;
            } else if (confirmed & bit) {
                if (pending || !Cx_Confirmed(&phase,bit,ms)) return false;
            }
        } else if (phase.stage==CX_SYNC) {
            if (submitted>point->cycle || completed>point->cycle) return false;
            if (CANopen_SYNC_GetCompletedCycle(&cycle) && cycle.cycle!=phase.previous_cycle) {
                if (!Cx_SyncCompleted(&phase,cycle.cycle,ms)) return false;
                c->sample.cycle=cycle.cycle;
                c->sample.sync_request_dwt=cycle.scheduled_dwt;
                c->sample.sync_tx_complete_dwt=cycle.completed_dwt;
                c->sample.target_valid_mask=mask;
                c->sample.x_target=point->target[0]; c->sample.z_target=point->target[1];
            }
        } else if (phase.stage==CX_FEEDBACK) {
            if (submitted!=point->cycle || completed!=point->cycle) return false;
            uint8_t fresh=feedback_snapshot(c,&cycle,f);
            if (Cx_Feedback(&phase,cycle.cycle,fresh,HAL_GetTick())) {
                canopen_sync_cycle_t confirm={0};
                if (!healthy(c) || !CANopen_SYNC_GetCompletedCycle(&confirm) ||
                    confirm.cycle!=cycle.cycle || confirm.scheduled_dwt!=cycle.scheduled_dwt ||
                    confirm.completed_dwt!=cycle.completed_dwt) return false;
                *sync_ok=true; return true;
            }
            if (phase.stage==CX_FAILED) return false;
        } else return false;
    }
    return false; /* secondary escape if the timebase stops */
}

static bool record(void *context, uint8_t mask, const csp_point_t *p,
                   const csp_feedback_t f[2])
{
    run_context_t *c=context;
    (void)f;
    return mask==c->mask && c->sample.cycle==p->cycle && healthy(c) &&
        TimingLog_Record(&c->sample);
}

/* An accepted RPDO is only an enqueue, not proof of stopping. Try both
 * selected axes even if the first request fails. Main does separate readback. */
static void shutdown(run_context_t *c, bool fault)
{
    if (fault) CANopen_SYNC_Stop();
    for (unsigned i=0;i<2;++i) axes[i]->safety_gate_ok=false;
    for (unsigned i=0;i<2;++i) if (c->mask & (1U<<i)) {
        axis_t *a=axes[i]; uint8_t bit=(uint8_t)(1U<<i);
        if (fault) Motion_AuthFault(a); else Motion_AuthDisable(a);
        a->bench_window_valid=false; a->bench_reference_validated=false;
        c->report->shutdown_attempted_mask |= bit;
        if (a->current_mode!=0 && CANopen_SendRPDO1(a->rpdo1_cob_id,0x0006U,
                        a->current_mode,a->drive_submode_0x3202)==HAL_OK)
            c->report->shutdown_enqueued_mask |= bit;
        else Motion_AuthFault(a);
    }
    TimingLog_Stop();
}

static void abort_run(void *context, uint8_t mask, csp_check_t reason)
{
    run_context_t *c=context;
    (void)mask; (void)reason;
    shutdown(c,true);
}

csp_production_report_t CspProduction_Run(uint8_t mask,
    const csp_axis_plan_t plans[2], const csp_production_hooks_t *hooks)
{
    csp_production_report_t r={.run={.reason=CSP_CHECK_INVALID}};
    csp_generator_t generator;
    if (!hooks || !hooks->session_ok || !hooks->cancelled || !hooks->clocks_per_ms ||
        !Csp_GeneratorInit(&generator,mask,plans) || generator.cycles+100U>TIMING_LOG_CAPACITY ||
        CANopen_SYNC_IsEnabled() || CANopen_SYNC_GetState()->tx_pending ||
        CANopen_SYNC_GetState()->pending_target || TimingLog_IsRunning() ||
        !hooks->session_ok(hooks->context) ||
        !CspProduction_Healthy(mask,hooks->heartbeat_timeout_ms,false)) return r;
    for (unsigned i=0;i<2;++i) if (mask & (1U<<i)) {
        axis_t *a=axes[i];
        if (plans[i].start!=a->actual_position || plans[i].start!=a->csp_initial_target ||
            plans[i].minimum!=a->bench_min || plans[i].maximum!=a->bench_max) return r;
    }
    run_context_t c={.hooks=hooks,.report=&r,.mask=mask};
    if (cancelled(&c)) { r.run.reason=CSP_CHECK_CANCELLED; r.run.abort_requested=true; shutdown(&c,true); return r; }
    for (unsigned i=0;i<2;++i) if (mask & (1U<<i)) {
        axes[i]->tpdo1_valid=axes[i]->tpdo2_valid=false;
        axes[i]->safety_gate_ok=true;
    }
    TimingLog_Start();
    if (CANopen_SYNC_StartTargetGated(mask)!=HAL_OK) {
        r.run.reason=CSP_CHECK_TRANSPORT; r.run.abort_requested=true; shutdown(&c,true); return r;
    }
    r.started=true;
    const csp_feedback_limits_t limits={CSP_FEEDBACK_MAX_AGE_MS,CSP_FOLLOW_MAX,CSP_AXIS_ERROR_MAX};
    const csp_desk_transport_t transport={.context=&c,.cancelled=cancelled,
        .exchange=exchange,.record=record,.abort=abort_run};
    r.run=Csp_RunHeldDesk(mask,plans,&limits,&transport);
    if (r.run.reason==CSP_CHECK_OK) {
        if (healthy(&c) && CANopen_SYNC_FinishTargetGated()==HAL_OK) {
            r.clean_finished=true;
            /* Do not leave an enabled CSP drive indefinitely without SYNC.
             * Z must be mechanically supported before any bench enable. */
            shutdown(&c,false);
            if (r.shutdown_enqueued_mask!=mask) r.run.reason=CSP_CHECK_TRANSPORT;
        } else {
            r.run.reason=CSP_CHECK_TRANSPORT; r.run.abort_requested=true;
            shutdown(&c,true);
        }
    }
    return r;
}
