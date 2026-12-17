/* csp_production.c — Production CSP preparation, target-gated exchanges, shutdown requests and first-failure reporting. Depends on motion, PDO, SDO, SYNC, logging and application session hooks. */
#include "csp_production.h"
#include "app_config.h"
#include "csp_config.h"
#include "csp_exchange.h"
#include "canopen_sync.h"
#include "canopen_pdo.h"
#include "canopen_sdo.h"
#include "can_driver.h"
#include "motion_control.h"
#include "lab_motion_limits.h"
#include "timing_log.h"
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

extern axis_t axis_x, axis_z;
static axis_t *const axes[2] = { &axis_x, &axis_z };

/* Record the first observation only, before abort/shutdown can change it. */
static void diagnostic(csp_production_report_t *r, csp_diag_t detail,
                       uint8_t axis, uint32_t cycle)
{
    if (r->detail!=CSP_DIAG_NONE) return;
    r->detail=detail; r->detail_axis=axis; r->detail_cycle=cycle;
    r->sync_fault=CANopen_SYNC_GetState()->fault_detail;
}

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

csp_stop_observation_t CspProduction_ObserveStop(void *context,
    bool (*session_valid)(void *),
    bool (*read)(void *, axis_t *, int32_t *, int32_t *),
    void (*pause)(void *))
{
    csp_stop_observation_t r={0};
    uint32_t start=HAL_GetTick();
    if (!session_valid || !read || !pause) return r;
    /* Recheck BOTH axes on each pass. Never reuse an earlier off observation
     * as the final proof. No motion or shutdown frames are sent here. */
    for (unsigned round=0; round<100U; ++round) {
        r.observed_mask=0U; r.read_mask=0U;
        for (unsigned i=0;i<2;++i) {
            if (!session_valid(context) || HAL_GetTick()-start>=CSP_STOP_REVIEW_BUDGET_MS) goto failed;
            axis_t *a=axes[i]; int32_t p=0,v=0;
            ++r.attempts[i];
            if (read(context,a,&p,&v)) {
                r.read_mask|=(uint8_t)(1U<<i);
                r.statusword[i]=a->statusword; r.velocity[i]=v;
                if (power_off(a) && v>=-1 && v<=1 && a->nmt_state==5U)
                    r.observed_mask|=(uint8_t)(1U<<i);
            }
        }
        if (!session_valid(context) || HAL_GetTick()-start>=CSP_STOP_REVIEW_BUDGET_MS) goto failed;
        if (r.observed_mask==3U) break;
        pause(context);
    }
    r.elapsed_ms=HAL_GetTick()-start;
    return r;
failed:
    r.observed_mask=0U;
    r.elapsed_ms=HAL_GetTick()-start;
    return r;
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

static bool healthy(run_context_t *c, uint32_t cycle)
{
    csp_diag_t detail=CSP_DIAG_NONE;
    if (cancelled(c)) detail=CSP_DIAG_CANCELLED;
    else if (!c->hooks->session_ok(c->hooks->context)) detail=CSP_DIAG_SESSION;
    else if (!CspProduction_Healthy(c->mask, c->hooks->heartbeat_timeout_ms, true))
        detail=CSP_DIAG_CACHED_HEALTH;
    if (detail==CSP_DIAG_NONE) return true;
    diagnostic(c->report,detail,0U,cycle);
    return false;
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
#define CX_FAIL(code, axis_bit) do { \
    diagnostic(c->report, (code), (axis_bit), point ? point->cycle : 0U); \
    return false; \
} while (0)
    c->sample=(timing_log_entry_t){0};
    if (!point || !point->cycle || mask!=c->mask ||
        !Cx_Begin(&phase,mask,point->cycle-1U,HAL_GetTick())) CX_FAIL(CSP_DIAG_EXCHANGE_BEGIN,0U);
    const canopen_sync_state_t *s=CANopen_SYNC_GetState();
    for (uint32_t iteration=0U;iteration<CSP_POLL_ITERATIONS_MAX;++iteration) {
        CAN_Driver_ServiceRx(); /* drains RX and services the existing timeout/health policy */
        uint32_t ms=HAL_GetTick();
        const cx_stage_t prior=phase.stage;
        const bool ok=healthy(c,point->cycle);
        if (!Cx_Poll(&phase,ms,ok)) {
            CX_FAIL(!ok ? CSP_DIAG_CACHED_HEALTH :
                prior==CX_QUEUE || prior==CX_TX ? CSP_DIAG_TARGET_DEADLINE :
                prior==CX_SYNC ? CSP_DIAG_SYNC_DEADLINE :
                prior==CX_FEEDBACK ? CSP_DIAG_FEEDBACK_DEADLINE : CSP_DIAG_EXCHANGE_STATE,
                prior==CX_QUEUE || prior==CX_TX ? phase.axis : 0U);
        }
        /* Snapshot the ISR-owned state atomically. Never infer confirmation
         * from enqueue success or allow a later SYNC to confirm an old cycle. */
        uint32_t irq=__get_PRIMASK(); __disable_irq();
        uint32_t submitted=s->cycle_count, completed=s->completed_cycle_count;
        uint8_t confirmed=s->confirmed_targets, pending=s->pending_target;
        /* The gated timer can submit SYNC immediately after the final
         * target TXOK, before this loop observes confirmed_targets. The
         * timer clears that mask only after a successful gated submission.
         * Accept that stronger proof only for the exact expected cycle,
         * final queued axis, intact gate and matching confirmed positions.
         * No target is requeued and no scheduler deadline is relaxed. */
        bool gated_advance=phase.stage==CX_TX && phase.remaining==phase.axis &&
            submitted==point->cycle &&
            ((completed==phase.previous_cycle && s->tx_pending) ||
             (completed==point->cycle && !s->tx_pending)) &&
            !pending && !confirmed && s->enabled && s->target_gated &&
            s->required_targets==mask && !CANopen_SYNC_HasTxFault() &&
            (s->target_history_mask & mask)==mask &&
            (!(mask & 1U) || s->last_confirmed_target[0]==point->target[0]) &&
            (!(mask & 2U) || s->last_confirmed_target[1]==point->target[1]);
        __set_PRIMASK(irq);
        if (gated_advance) {
            if (!Cx_Confirmed(&phase,phase.axis,ms)) CX_FAIL(CSP_DIAG_TARGET_CONFIRM,phase.axis);
            ++c->report->late_confirm_cycles;
        }
        if (phase.stage==CX_QUEUE || phase.stage==CX_TX) {
            if (submitted!=phase.previous_cycle || completed!=phase.previous_cycle) CX_FAIL(CSP_DIAG_TARGET_CYCLE,phase.axis);
            uint8_t bit=phase.axis;
            if (phase.stage==CX_QUEUE) {
                if (pending) CX_FAIL(CSP_DIAG_TARGET_PENDING,bit);
                if (confirmed & bit) CX_FAIL(CSP_DIAG_TARGET_DUPLICATE,bit);
                if (!Cx_Queued(&phase,bit,ms)) CX_FAIL(CSP_DIAG_TARGET_PHASE,bit);
                if (CANopen_SYNC_QueueTarget(bit,point->target[bit==1U?0U:1U],0U)!=HAL_OK)
                    CX_FAIL(CSP_DIAG_TARGET_QUEUE,bit);
            } else if (confirmed & bit) {
                if (pending || !Cx_Confirmed(&phase,bit,ms)) CX_FAIL(CSP_DIAG_TARGET_CONFIRM,bit);
            }
        } else if (phase.stage==CX_SYNC) {
            if (submitted>point->cycle || completed>point->cycle) CX_FAIL(CSP_DIAG_SYNC_CYCLE,0U);
            if (CANopen_SYNC_GetCompletedCycle(&cycle) && cycle.cycle!=phase.previous_cycle) {
                if (!Cx_SyncCompleted(&phase,cycle.cycle,ms)) CX_FAIL(CSP_DIAG_SYNC_PHASE,0U);
                c->sample.cycle=cycle.cycle;
                c->sample.sync_request_dwt=cycle.scheduled_dwt;
                c->sample.sync_tx_complete_dwt=cycle.completed_dwt;
                c->sample.target_valid_mask=mask;
                c->sample.x_target=point->target[0]; c->sample.z_target=point->target[1];
            }
        } else if (phase.stage==CX_FEEDBACK) {
            if (submitted!=point->cycle || completed!=point->cycle) CX_FAIL(CSP_DIAG_FEEDBACK_CYCLE,0U);
            uint8_t fresh=feedback_snapshot(c,&cycle,f);
            if (Cx_Feedback(&phase,cycle.cycle,fresh,HAL_GetTick())) {
                canopen_sync_cycle_t confirm={0};
                if (!healthy(c,point->cycle) || !CANopen_SYNC_GetCompletedCycle(&confirm) ||
                    confirm.cycle!=cycle.cycle || confirm.scheduled_dwt!=cycle.scheduled_dwt ||
                    confirm.completed_dwt!=cycle.completed_dwt) CX_FAIL(CSP_DIAG_CYCLE_RECHECK,0U);
                *sync_ok=true; return true;
            }
            if (phase.stage==CX_FAILED) CX_FAIL(CSP_DIAG_FEEDBACK_PHASE,0U);
        } else CX_FAIL(CSP_DIAG_EXCHANGE_STATE,0U);
    }
    CX_FAIL(CSP_DIAG_POLL_CAP,0U); /* secondary escape if timebase stops */
#undef CX_FAIL
}

static bool record(void *context, uint8_t mask, const csp_point_t *p,
                   const csp_feedback_t f[2])
{
    run_context_t *c=context;
    (void)f;
    return mask==c->mask && c->sample.cycle==p->cycle && healthy(c,p->cycle) &&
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
    (void)mask;
    if (reason==CSP_CHECK_INVALID || reason==CSP_CHECK_TRANSPORT)
        diagnostic(c->report,CSP_DIAG_RUN_REFUSED,0U,0U);
    shutdown(c,true);
}

csp_production_report_t CspProduction_Run(uint8_t mask,
    const csp_axis_plan_t plans[2], const csp_production_hooks_t *hooks)
{
    csp_production_report_t r={.run={.reason=CSP_CHECK_INVALID}};
    csp_generator_t generator;
#define RUN_REFUSE_IF(condition, code, bit) do { if (condition) { \
    diagnostic(&r,(code),(bit),0U); return r; \
} } while (0)
    RUN_REFUSE_IF(!hooks || !hooks->session_ok || !hooks->cancelled || !hooks->clocks_per_ms,CSP_DIAG_ARGUMENT,0U);
    RUN_REFUSE_IF(!Csp_GeneratorInit(&generator,mask,plans),CSP_DIAG_PLAN,0U);
    RUN_REFUSE_IF(generator.cycles+CSP_TOTAL_HOLD_CYCLES>TIMING_LOG_CAPACITY,CSP_DIAG_LOG_CAPACITY,0U);
    RUN_REFUSE_IF(CANopen_SYNC_IsEnabled() || CANopen_SYNC_GetState()->tx_pending ||
        CANopen_SYNC_GetState()->pending_target,CSP_DIAG_SYNC_BUSY,0U);
    RUN_REFUSE_IF(TimingLog_IsRunning(),CSP_DIAG_LOG_BUSY,0U);
    RUN_REFUSE_IF(!hooks->session_ok(hooks->context),CSP_DIAG_SESSION,0U);
    RUN_REFUSE_IF(!CspProduction_Healthy(mask,hooks->heartbeat_timeout_ms,false),CSP_DIAG_CACHED_HEALTH,0U);
    for (unsigned i=0;i<2;++i) if (mask & (1U<<i)) {
        axis_t *a=axes[i];
        RUN_REFUSE_IF(plans[i].start!=a->actual_position,CSP_DIAG_START_POSITION,(uint8_t)(1U<<i));
        RUN_REFUSE_IF(plans[i].start!=a->csp_initial_target,CSP_DIAG_TARGET_MISMATCH,(uint8_t)(1U<<i));
        RUN_REFUSE_IF(plans[i].minimum!=a->bench_min || plans[i].maximum!=a->bench_max,CSP_DIAG_LIMITS_MISMATCH,(uint8_t)(1U<<i));
    }
#undef RUN_REFUSE_IF
    run_context_t c={.hooks=hooks,.report=&r,.mask=mask};
    if (cancelled(&c)) { diagnostic(&r,CSP_DIAG_CANCELLED,0U,0U); r.run.reason=CSP_CHECK_CANCELLED; r.run.abort_requested=true; shutdown(&c,true); return r; }
    for (unsigned i=0;i<2;++i) if (mask & (1U<<i)) {
        axes[i]->tpdo1_valid=axes[i]->tpdo2_valid=false;
        axes[i]->safety_gate_ok=true;
    }
    TimingLog_Start();
    csp_diag_t start_detail=CSP_DIAG_NONE;
    if (!hooks->session_ok(hooks->context)) start_detail=CSP_DIAG_SESSION;
    else if (cancelled(&c)) start_detail=CSP_DIAG_CANCELLED;
    else if (CANopen_SYNC_StartTargetGated(mask)!=HAL_OK) start_detail=CSP_DIAG_SYNC_START;
    if (start_detail!=CSP_DIAG_NONE) {
        diagnostic(&r,start_detail,0U,0U);
        r.run.reason=CSP_CHECK_TRANSPORT; r.run.abort_requested=true; shutdown(&c,true); return r;
    }
    r.started=true;
    const csp_feedback_limits_t limits={CSP_FEEDBACK_MAX_AGE_MS,CSP_FOLLOW_MAX,CSP_AXIS_ERROR_MAX};
    const csp_desk_transport_t transport={.context=&c,.cancelled=cancelled,
        .exchange=exchange,.record=record,.abort=abort_run};
    r.run=Csp_RunHeldDesk(mask,plans,&limits,&transport);
    if (r.run.reason==CSP_CHECK_OK) {
        if (healthy(&c,0U) && CANopen_SYNC_FinishTargetGated()==HAL_OK) {
            r.clean_finished=true;
            /* Do not leave an enabled CSP drive indefinitely without SYNC.
             * Z must be mechanically supported before any bench enable. */
            shutdown(&c,false);
            if (r.shutdown_enqueued_mask!=mask) {
                diagnostic(&r,CSP_DIAG_SHUTDOWN,0U,0U);
                r.run.reason=CSP_CHECK_TRANSPORT;
            }
        } else {
            diagnostic(&r,CSP_DIAG_SYNC_FINISH,0U,0U);
            r.run.reason=CSP_CHECK_TRANSPORT; r.run.abort_requested=true;
            shutdown(&c,true);
        }
    }
    return r;
}

/* The command owns only axes for which it has attempted initialization.
 * Do not automatically remove torque from an unexpected, unrelated axis. */
static bool startup_ok(const csp_production_hooks_t *h, uint32_t began,
                       csp_production_report_t *r)
{
    const canopen_sync_state_t *s=CANopen_SYNC_GetState();
    csp_diag_t d=CSP_DIAG_NONE;
    if ((uint32_t)(HAL_GetTick()-began)>=CSP_STARTUP_REVIEW_BUDGET_MS) d=CSP_DIAG_START_BUDGET;
    else if (!h->session_ok(h->context)) d=CSP_DIAG_SESSION;
    else if (h->cancelled(h->context)) d=CSP_DIAG_CANCELLED;
    else if (!Motion_IsSystemArmed()) d=CSP_DIAG_DISARMED;
    else if (s->enabled || s->tx_pending || s->pending_target) d=CSP_DIAG_SYNC_BUSY;
    else if (CANopen_SYNC_HasTxFault()) d=CSP_DIAG_SYNC_FAULT;
    else if (TimingLog_IsRunning()) d=CSP_DIAG_LOG_BUSY;
    if (d==CSP_DIAG_NONE) return true;
    diagnostic(r,d,0U,0U);
    return false;
}

csp_production_report_t CspProduction_PrepareAndRun(uint8_t mask,
    const int32_t delta[2], const csp_production_hooks_t *hooks)
{
    csp_production_report_t r={.run={.reason=CSP_CHECK_INVALID}};
    csp_axis_plan_t plans[2]={0};
    csp_generator_t test;
    uint32_t began=HAL_GetTick();
    if (!delta || !mask || (mask & ~3U) || !hooks || !hooks->read_drive ||
        !hooks->session_ok || !hooks->cancelled || !hooks->heartbeat_timeout_ms ||
        !hooks->clocks_per_ms) { diagnostic(&r,CSP_DIAG_ARGUMENT,0U,0U); return r; }
    if (!startup_ok(hooks,began,&r)) return r;
#define REFUSE_IF(condition, code, bit) do { if (condition) { \
    diagnostic(&r,(code),(bit),0U); goto refused; \
} } while (0)

    /* No actuation until BOTH drives have fresh disabled-state evidence and
     * the entire trajectory is known to fit the selected reference windows. */
    for (unsigned i=0;i<2;++i) {
        axis_t *a=axes[i]; uint8_t bit=(uint8_t)(1U<<i); int32_t p=0,v=0;
        REFUSE_IF(!hooks->read_drive(hooks->context,a,&p,&v),CSP_DIAG_READ_DRIVE,bit);
        REFUSE_IF(!power_off(a),CSP_DIAG_POWER_OFF,bit);
        REFUSE_IF(v < -1 || v > 1,CSP_DIAG_NOT_STATIONARY,bit);
        if (!startup_ok(hooks,began,&r)) goto refused;
        r.initial_off_mask|=bit;
        REFUSE_IF(!a->csp_pdo_verified,CSP_DIAG_PDO,bit);
        REFUSE_IF(a->nmt_state!=0x05U,CSP_DIAG_NMT,bit);
        REFUSE_IF(!a->heartbeat_last_seen_ms ||
            HAL_GetTick()-a->heartbeat_last_seen_ms>hooks->heartbeat_timeout_ms,CSP_DIAG_HEARTBEAT,bit);
        REFUSE_IF(Motion_GetAuthState(a)!=MOTION_AUTH_DISABLED || a->safety_gate_ok,CSP_DIAG_AUTH,bit);
        if (mask & bit) {
            REFUSE_IF(!Motion_IsPermitted(a) || !a->bench_reference_validated || !a->bench_window_valid,CSP_DIAG_REFERENCE,bit);
            plans[i]=(csp_axis_plan_t){p,a->bench_min,a->bench_max,delta[i]};
        }
    }
    REFUSE_IF(!Csp_GeneratorInit(&test,mask,plans),CSP_DIAG_PLAN,0U);
    REFUSE_IF(test.cycles+CSP_TOTAL_HOLD_CYCLES>TIMING_LOG_CAPACITY,CSP_DIAG_LOG_CAPACITY,0U);

    /* The enable step and cyclic run are one command. Record ownership
     * BEFORE calling enable, because a failed enable may have sent 0x0F. */
    for (unsigned i=0;i<2;++i) if (mask & (1U<<i)) {
        axis_t *a=axes[i];
        if (!startup_ok(hooks,began,&r)) goto refused;
        r.enable_attempted_mask|=(uint8_t)(1U<<i);
        REFUSE_IF(Motion_EnableAxis(a,8,a->drive_submode_0x3202,CSP_STARTUP_REVIEW_BUDGET_MS)!=MOTION_RESULT_OK,CSP_DIAG_ENABLE,(uint8_t)(1U<<i));
        if (!startup_ok(hooks,began,&r)) goto refused;
    }

    /* Recheck the first axis too, after the last axis has initialized. Do
     * not silently regenerate a trajectory from a changed starting point. */
    for (unsigned i=0;i<2;++i) {
        axis_t *a=axes[i]; int32_t p=0,v=0;
        uint8_t bit=(uint8_t)(1U<<i);
        REFUSE_IF(!hooks->read_drive(hooks->context,a,&p,&v),CSP_DIAG_READ_DRIVE,bit);
        REFUSE_IF(v < -1 || v > 1,CSP_DIAG_NOT_STATIONARY,bit);
        if (!startup_ok(hooks,began,&r)) goto refused;
        if (!(mask & bit)) { REFUSE_IF(!power_off(a),CSP_DIAG_POWER_OFF,bit); continue; }
        uint32_t target=0,min=0,max=0;
        REFUSE_IF(CANopen_ReadU32(a->node_id,0x607AU,0U,&target,200U)!=HAL_OK ||
            CANopen_ReadU32(a->node_id,0x607DU,1U,&min,200U)!=HAL_OK ||
            CANopen_ReadU32(a->node_id,0x607DU,2U,&max,200U)!=HAL_OK,CSP_DIAG_READ_TARGET_LIMITS,bit);
        if (!startup_ok(hooks,began,&r)) goto refused;
        REFUSE_IF(p!=plans[i].start,CSP_DIAG_START_POSITION,bit);
        REFUSE_IF((int32_t)target!=p || a->csp_initial_target!=p,CSP_DIAG_TARGET_MISMATCH,bit);
        REFUSE_IF((int32_t)min!=plans[i].minimum || (int32_t)max!=plans[i].maximum,CSP_DIAG_LIMITS_MISMATCH,bit);
    }
    if (!startup_ok(hooks,began,&r)) goto refused;
    REFUSE_IF(!CspProduction_Healthy(mask,hooks->heartbeat_timeout_ms,false),CSP_DIAG_CACHED_HEALTH,0U);
#undef REFUSE_IF
    {
        const uint8_t owned=r.enable_attempted_mask, initial=r.initial_off_mask;
        r=CspProduction_Run(mask,plans,hooks);
        r.enable_attempted_mask=owned; r.initial_off_mask=initial;
    }
    /* The lower-level runner can refuse before it owns the scheduler. In
     * that case the command must still request shutdown for attempted axes. */
    if ((r.enable_attempted_mask & ~r.shutdown_attempted_mask)!=0U) goto refused;
    return r;
refused:
    diagnostic(&r,CSP_DIAG_RUN_REFUSED,0U,0U);
    if (r.run.reason==CSP_CHECK_INVALID) {
        if (hooks->cancelled(hooks->context)) r.run.reason=CSP_CHECK_CANCELLED;
        else if ((uint32_t)(HAL_GetTick()-began)>=CSP_STARTUP_REVIEW_BUDGET_MS)
            r.run.reason=CSP_CHECK_TRANSPORT;
    }
    if ((r.enable_attempted_mask & ~r.shutdown_attempted_mask)!=0U) {
        if (r.run.reason==CSP_CHECK_OK) r.run.reason=CSP_CHECK_TRANSPORT;
        run_context_t c={.hooks=hooks,.report=&r,
            .mask=(uint8_t)(r.enable_attempted_mask & ~r.shutdown_attempted_mask)};
        r.run.abort_requested=true;
        shutdown(&c,true);
    }
    return r;
}
