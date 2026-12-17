#include "csp_config.h"
/* Exercise the actual production adapter, held runner, deadline state machine,
 * timing logger and gated transport together. The bus, HAL clock, axis state
 * and shutdown enqueue are deterministic stubs, NOT physical drive evidence. */
#include "csp_production.h"
#include "canopen_sync.h"
#include "can_driver.h"
#include "canopen_pdo.h"
#include "canopen_sdo.h"
#include "motion_control.h"
#include "timing_log.h"
#include <stdio.h>
#include <string.h>
#include <limits.h>

#define EXPECTED_RAMP_CYCLES (100U / CSP_CYCLE_PERIOD_MS)
#define EXPECTED_CYCLES     (EXPECTED_RAMP_CYCLES + CSP_TOTAL_HOLD_CYCLES)
#define EXPECTED_PAIRED_TARGETS (2U * EXPECTED_CYCLES)


axis_t axis_x,axis_z;
static axis_t *const axes[]={&axis_x,&axis_z};
static motion_auth_state_t auth[2];
static bool armed, session, cancelled, order_ok;
static uint8_t expected_mask, sent_targets, pending_bit, shutdown_mask, stop_failed_mask;
static uint8_t suppress_tx_mask, suppress_feedback_mask, stale_feedback_mask;
static uint32_t clock_us, next_timer, pending_mailbox, pending_since, feedback_due;
static unsigned sync_sent, targets_sent, stop_attempts, feedback_count, pass, fail;
static unsigned cancel_at_target, session_fail_at_sync, suppress_z_after_feedback;
static int32_t target[2];
static bool sync_pending;
static unsigned race_mode, race_hits;
static uint8_t enable_mask, fail_enable_mask, cancel_enable_mask, drift_enable_mask, stale_target_mask;
static uint8_t fresh_read_mask, fail_read_mask;
static unsigned enable_calls, session_calls, session_fail_at_call;
static uint32_t enable_delay_us;
CAN_HandleTypeDef hcan1;
DWT_Type mock_dwt;
uint32_t test_completion_flags;

static void verdict(const char *label,bool ok)
{
    printf("%s: %s\n",ok?"PASS":"FAIL",label); if(ok) ++pass; else ++fail;
}
uint32_t HAL_GetTick(void) { return clock_us/1000U; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) {}
void __set_PRIMASK(uint32_t p) { (void)p; }
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *h) { return h->ErrorCode; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h)
{ (void)h; return (pending_bit || sync_pending)?2U:3U; }
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h,uint32_t m)
{ (void)h; (void)m; return HAL_OK; }

bool Motion_IsSystemArmed(void) { return armed; }
static unsigned idx(const axis_t *a) { return a==&axis_x?0U:1U; }
bool Motion_IsPermitted(const axis_t *a)
{ return armed && a->bench_window_valid && a->bench_reference_validated && auth[idx(a)]!=MOTION_AUTH_FAULT; }
motion_auth_state_t Motion_GetAuthState(const axis_t *a) { return auth[idx(a)]; }
void Motion_AuthFault(axis_t *a) { auth[idx(a)]=MOTION_AUTH_FAULT; a->prepared=false; a->safety_gate_ok=false; }
void Motion_AuthDisable(axis_t *a) { if(auth[idx(a)]!=MOTION_AUTH_FAULT) auth[idx(a)]=MOTION_AUTH_DISABLED; a->prepared=false; a->safety_gate_ok=false; }

/* The orchestration tests exercise the real production lifecycle, with
 * the existing separately tested motion enable function represented by a
 * fake drive boundary. A failed enable can have energized its drive. */
static bool read_drive(void *ctx,axis_t *a,int32_t *p,int32_t *v)
{
    (void)ctx; uint8_t bit=(uint8_t)(1U<<idx(a));
    if (fail_read_mask & bit) return false;
    fresh_read_mask|=bit; *p=a->actual_position; *v=0; return true;
}
motion_result_t Motion_EnableAxis(axis_t *a,int8_t mode,uint32_t submode,uint32_t timeout)
{
    (void)submode; (void)timeout;
    uint8_t bit=(uint8_t)(1U<<idx(a));
    if (fresh_read_mask!=3U || !armed || !session || mode!=8 ||
        auth[idx(a)]!=MOTION_AUTH_DISABLED || CANopen_SYNC_IsEnabled()) order_ok=false;
    ++enable_calls; enable_mask|=bit;
    a->current_mode=a->requested_mode=8; a->prepared=true;
    a->statusword=0x8637U; a->cia402_state=CIA402_STATE_OPERATION_ENABLED;
    a->csp_initial_target=a->actual_position; target[idx(a)]=a->actual_position;
    auth[idx(a)]=MOTION_AUTH_READY;
    if (drift_enable_mask&bit) ++a->actual_position;
    if (stale_target_mask&bit) --target[idx(a)];
    if (cancel_enable_mask&bit) cancelled=true;
    clock_us+=enable_delay_us;
    if (fail_enable_mask&bit) { Motion_AuthFault(a); return MOTION_RESULT_COMM_ERROR; }
    return MOTION_RESULT_OK;
}
HAL_StatusTypeDef CANopen_ReadU32(uint8_t node,uint16_t index,uint8_t sub,uint32_t *value,uint32_t timeout)
{
    (void)timeout;
    unsigned i=node==1U?0U:1U;
    if ((node!=1U && node!=3U) || !value) return HAL_ERROR;
    if (index==0x607AU && sub==0U) *value=(uint32_t)target[i];
    else if (index==0x607DU && sub==1U) *value=(uint32_t)axes[i]->bench_min;
    else if (index==0x607DU && sub==2U) *value=(uint32_t)axes[i]->bench_max;
    else return HAL_ERROR;
    return HAL_OK;
}

static int32_t le32(const uint8_t *d)
{ return (int32_t)((uint32_t)d[0]|((uint32_t)d[1]<<8)|((uint32_t)d[2]<<16)|((uint32_t)d[3]<<24)); }
HAL_StatusTypeDef CAN_Driver_Transmit(CAN_HandleTypeDef *h,CAN_TxHeaderTypeDef *hdr,uint8_t *d,uint32_t *mb)
{
    (void)h;
    if (!CANopen_SYNC_GateAllowsTx(hdr,d) || pending_bit || sync_pending) return HAL_ERROR;
    *mb=CAN_TX_MAILBOX0; pending_mailbox=*mb; pending_since=clock_us;
    if (hdr->StdId==0x80U) {
        if (sent_targets!=expected_mask) order_ok=false;
        sent_targets=0U; sync_pending=true; ++sync_sent;
    } else {
        uint8_t bit=hdr->StdId==0x301U?1U:hdr->StdId==0x303U?2U:0U;
        uint8_t next=(expected_mask & 1U) && !(sent_targets & 1U)?1U:2U;
        if (!bit || bit!=next || (sent_targets&bit) || !(expected_mask&bit)) order_ok=false;
        pending_bit=bit; target[bit==1U?0U:1U]=le32(d); ++targets_sent;
        if (cancel_at_target && targets_sent==cancel_at_target) cancelled=true;
    }
    return HAL_OK;
}
HAL_StatusTypeDef CANopen_SendRPDO1(uint16_t cob_id,uint16_t cw,int8_t mode,uint32_t sub)
{
    (void)sub;
    if (CANopen_SYNC_IsEnabled() || cw!=0x0006U || mode!=8 ||
        axis_x.safety_gate_ok || axis_z.safety_gate_ok) order_ok=false;
    ++stop_attempts;
    uint8_t bit=cob_id==0x201U?1U:2U;
    shutdown_mask|=bit;
    return (stop_failed_mask&bit)?HAL_ERROR:HAL_OK;
}
/* 100 us simulated bus service quantum. Confirm mailbox before a later
 * SYNC; produce both feedback frames only after SYNC TXOK. */
void CAN_Driver_ServiceRx(void)
{
    /* At 1 ms, delay main-loop polling so the final target TXOK and
     * the following TIM6 deadline occur before the next snapshot. */
    bool race=race_mode && !race_hits && sync_sent==1U && pending_bit &&
        !(pending_bit&suppress_tx_mask) &&
        (race_mode==5U || (uint8_t)(sent_targets|pending_bit)==expected_mask);
    if (race) clock_us=next_timer-100U;
    clock_us+=100U; mock_dwt.CYCCNT=clock_us;
    if (pending_bit && !(pending_bit&suppress_tx_mask) && clock_us>pending_since) {
        uint8_t bit=pending_bit; pending_bit=0U; sent_targets|=bit;
        CANopen_SYNC_OnTxComplete(pending_mailbox);
    }
    if (sync_pending && clock_us>pending_since) {
        sync_pending=false;
        CANopen_SYNC_OnTxComplete(pending_mailbox);
        feedback_due=clock_us+100U;
    }
    if (feedback_due && clock_us>=feedback_due) {
        feedback_due=0U; ++feedback_count;
        for (unsigned i=0;i<2;++i) if ((expected_mask&(1U<<i)) && !(suppress_feedback_mask&(1U<<i))) {
            axis_t *a=axes[i]; a->actual_position=target[i];
            a->tpdo1_valid=a->tpdo2_valid=true;
            a->tpdo1_last_seen_ms=a->tpdo2_last_seen_ms=HAL_GetTick();
            a->tpdo1_rx_dwt=a->tpdo2_rx_dwt=(stale_feedback_mask&(1U<<i))?clock_us-500U:clock_us;
        }
        if (session_fail_at_sync && sync_sent>=session_fail_at_sync) session=false;
        if (suppress_z_after_feedback && feedback_count>=suppress_z_after_feedback) suppress_tx_mask=2U;
    }
    if (clock_us>=next_timer) { next_timer+=1000U; CANopen_SYNC_TimerTick(); }
    if (race && race_mode==5U) ++race_hits; /* first target only; gate must refuse */
    if (race && sync_pending) {
        if (race_mode!=5U) ++race_hits;
        /* Mode 2: even SYNC TXOK occurs before the main-loop snapshot. */
        if (race_mode==2U) {
            clock_us+=100U; mock_dwt.CYCCNT=clock_us;
            sync_pending=false;
            CANopen_SYNC_OnTxComplete(pending_mailbox);
            feedback_due=clock_us+100U;
        }
        if (race_mode==3U) suppress_feedback_mask=expected_mask;
        if (race_mode==4U) cancelled=true;
    }
    CANopen_SYNC_CheckTimeout();
}
static bool session_ok(void *ctx)
{
    (void)ctx; ++session_calls;
    if (session_fail_at_call && session_calls>=session_fail_at_call) session=false;
    return session;
}
static bool cancel(void *ctx) { (void)ctx; return cancelled; }
static const csp_production_hooks_t hooks={.session_ok=session_ok,.cancelled=cancel,.heartbeat_timeout_ms=25000U,.clocks_per_ms=1000U,.read_drive=read_drive};
static const csp_axis_plan_t plans[2]={{157,57,247,3},{130,10,170,-3}};
static void init(uint8_t mask)
{
    CANopen_SYNC_Init(); TimingLog_Init();
    clock_us=1000U; mock_dwt.CYCCNT=clock_us; next_timer=2000U;
    hcan1=(CAN_HandleTypeDef){.State=HAL_CAN_STATE_LISTENING};
    test_completion_flags=0; expected_mask=mask; pending_bit=0; sent_targets=0;
    pending_mailbox=pending_since=feedback_due=0; sync_pending=false;
    stop_failed_mask=suppress_tx_mask=suppress_feedback_mask=stale_feedback_mask=shutdown_mask=0U;
    targets_sent=sync_sent=feedback_count=stop_attempts=cancel_at_target=session_fail_at_sync=0U;
    suppress_z_after_feedback=0U;
    race_mode=race_hits=0U;
    armed=session=order_ok=true; cancelled=false;
    enable_mask=fail_enable_mask=cancel_enable_mask=drift_enable_mask=stale_target_mask=0U;
    fresh_read_mask=fail_read_mask=0U; enable_calls=0U; enable_delay_us=0U;
    session_calls=session_fail_at_call=0U;
    axis_x=(axis_t)AXIS_INIT(1U); axis_z=(axis_t)AXIS_INIT(3U);
    for (unsigned i=0;i<2;++i) {
        axis_t *a=axes[i]; bool active=mask&(1U<<i);
        a->nmt_state=5U; a->heartbeat_last_seen_ms=1U; a->csp_pdo_verified=true;
        a->statusword=active?0x8637U:0x0621U;
        a->cia402_state=active?CIA402_STATE_OPERATION_ENABLED:CIA402_STATE_READY_TO_SWITCH_ON;
        a->current_mode=a->requested_mode=active?8:1; a->prepared=active;
        a->actual_position=a->csp_initial_target=plans[i].start;
        a->bench_min=plans[i].minimum; a->bench_max=plans[i].maximum;
        a->bench_window_valid=a->bench_reference_validated=active;
        auth[i]=active?MOTION_AUTH_READY:MOTION_AUTH_DISABLED;
        target[i]=a->actual_position;
    }
}
static void init_disabled(uint8_t mask)
{
    init(mask);
    for (unsigned i=0;i<2;++i) {
        axes[i]->statusword=0x0621U;
        axes[i]->cia402_state=CIA402_STATE_READY_TO_SWITCH_ON;
        axes[i]->current_mode=axes[i]->requested_mode=1;
        axes[i]->prepared=false; auth[i]=MOTION_AUTH_DISABLED;
    }
}
static bool stopped(const csp_production_report_t *r,uint8_t mask)
{
    return !CANopen_SYNC_IsEnabled() && !axis_x.safety_gate_ok && !axis_z.safety_gate_ok &&
        r->shutdown_attempted_mask==mask && shutdown_mask==mask && !TimingLog_IsRunning();
}
static unsigned obs_round, obs_case;
static bool obs_session(void *ctx) { (void)ctx; return !(obs_case==4U && obs_round>0U); }
static void obs_pause(void *ctx) { (void)ctx; ++obs_round; clock_us+=10000U; }
static bool obs_read(void *ctx, axis_t *a, int32_t *p, int32_t *v)
{
    (void)ctx; *p=a->actual_position; *v=0;
    bool x=a==&axis_x;
    if (obs_case==2U && x) return false;
    if (obs_case==3U && x) *v=2;
    bool off=!(x && ((obs_case==1U && obs_round<2U) || obs_case==5U || (obs_case==4U && obs_round==0U)));
    if (obs_case==6U && !x && obs_round>0U) off=false;
    if (obs_case==6U && x && obs_round==0U) off=false;
    a->statusword=off?0x1621U:0x8637U;
    a->cia402_state=off?CIA402_STATE_READY_TO_SWITCH_ON:CIA402_STATE_OPERATION_ENABLED;
    return true;
}
static csp_stop_observation_t observe(unsigned scenario)
{
    init_disabled(1); obs_case=scenario; obs_round=0;
    return CspProduction_ObserveStop(NULL,obs_session,obs_read,obs_pause);
}
int main(void)
{
    uint8_t mask; int32_t delta[2];
    verdict("C12 production parser accepts exact signed paired command",CspProduction_Parse("csp xz +3 -3",&mask,delta)&&mask==3&&delta[0]==3&&delta[1]==-3);
    verdict("C12 production parser accepts single Z",CspProduction_Parse("csp z -250",&mask,delta)&&mask==2&&delta[0]==0&&delta[1]==-250);
    verdict("C12 production parser rejects missing, extra, malformed and out-of-range values",
        !CspProduction_Parse("csp xz 1",&mask,delta)&&!CspProduction_Parse("csp x 1 2",&mask,delta)&&
        !CspProduction_Parse("csp xx 1",&mask,delta)&&!CspProduction_Parse("csp z 251",&mask,delta)&&
        !CspProduction_Parse("csp x 999999999999999999999999",&mask,delta)&&!CspProduction_Parse("csp x 2junk",&mask,delta));
    init(3); csp_production_report_t r=CspProduction_Run(3,plans,&hooks);
    verdict("C12 actual paired adapter: ordered targets, expected completed cycles, fresh feedback, exact endpoints",
        r.run.reason==CSP_CHECK_OK&&r.started&&r.clean_finished&&r.run.attempted_cycles==EXPECTED_CYCLES&&
        r.run.accepted_cycles==EXPECTED_CYCLES&&sync_sent==EXPECTED_CYCLES&&targets_sent==EXPECTED_PAIRED_TARGETS&&feedback_count==EXPECTED_CYCLES&&order_ok&&
        r.run.final_valid_mask==3&&r.run.final_position[0]==160&&r.run.final_position[1]==127);
    verdict("C12 paired clean finish shuts down both axes without latching transport fault",
        stopped(&r,3)&&r.shutdown_enqueued_mask==3&&!CANopen_SYNC_HasTxFault()&&auth[0]==MOTION_AUTH_DISABLED&&auth[1]==MOTION_AUTH_DISABLED);
    const timing_log_entry_t *last=TimingLog_GetEntry(EXPECTED_CYCLES - 1U);
    verdict("C12 actual adapter records target-bearing timing log",TimingLog_GetCount()==EXPECTED_CYCLES&&last&&last->cycle==EXPECTED_CYCLES&&last->target_valid_mask==3&&last->x_target==160&&last->z_target==127);
    init(2); r=CspProduction_Run(2,plans,&hooks);
    verdict("C12 actual single-Z adapter leaves X out of target and shutdown masks",r.run.reason==CSP_CHECK_OK&&sync_sent==EXPECTED_CYCLES&&targets_sent==EXPECTED_CYCLES&&order_ok&&stopped(&r,2));
#if CSP_CYCLE_PERIOD_MS == 1U
    for (uint8_t m=1U;m<=3U;++m) {
        for (unsigned mode=1U;mode<=2U;++mode) {
            init(m); race_mode=mode; r=CspProduction_Run(m,plans,&hooks);
            printf("Race mask=%u mode=%u hits=%u detail=%u cycle=%lu sync_fault=%u accepted=%lu\n",m,mode,race_hits,(unsigned)r.detail,(unsigned long)r.detail_cycle,(unsigned)r.sync_fault,(unsigned long)r.run.accepted_cycles);
            verdict("Final target TXOK and SYNC interrupt before snapshot",
                race_hits==1U && r.late_confirm_cycles==1U && r.run.reason==CSP_CHECK_OK && r.clean_finished &&
                r.run.accepted_cycles==EXPECTED_CYCLES && sync_sent==EXPECTED_CYCLES &&
                targets_sent==EXPECTED_CYCLES*(m==3U?2U:1U) && order_ok &&
                stopped(&r,m) && !CANopen_SYNC_HasTxFault());
        }
    }
    init(2); race_mode=3U; r=CspProduction_Run(2,plans,&hooks);
    verdict("Raced SYNC does not bypass missing current feedback",
        race_hits==1U && r.run.reason==CSP_CHECK_TRANSPORT &&
        r.run.accepted_cycles==1U && stopped(&r,2) && CANopen_SYNC_HasTxFault());
    init(2); race_mode=4U; r=CspProduction_Run(2,plans,&hooks);
    verdict("Raced SYNC does not bypass cancellation",
        race_hits==1U && r.run.reason==CSP_CHECK_CANCELLED &&
        r.run.accepted_cycles==1U && stopped(&r,2) && CANopen_SYNC_HasTxFault());
    init(3); race_mode=5U; r=CspProduction_Run(3,plans,&hooks);
    verdict("First target alone cannot authorize paired SYNC",
        race_hits==1U && r.run.reason==CSP_CHECK_TRANSPORT &&
        r.run.accepted_cycles==1U && sync_sent==1U && r.late_confirm_cycles==0U &&
        r.sync_fault==SYNC_DIAG_DEADLINE_TARGET_MISSING && stopped(&r,3));
#endif
    init(3); suppress_tx_mask=2; r=CspProduction_Run(3,plans,&hooks);
    verdict("C12 missing Z TXOK aborts before any SYNC",r.run.reason==CSP_CHECK_TRANSPORT&&sync_sent==0&&targets_sent==2&&stopped(&r,3)&&r.run.abort_requested&&CANopen_SYNC_HasTxFault());
    init(3); suppress_feedback_mask=2; r=CspProduction_Run(3,plans,&hooks);
    verdict("C12 missing current Z feedback aborts after first SYNC without new targets",r.run.reason==CSP_CHECK_TRANSPORT&&sync_sent==1&&targets_sent==2&&stopped(&r,3)&&r.run.accepted_cycles==0);
    init(3); stale_feedback_mask=1; r=CspProduction_Run(3,plans,&hooks);
    verdict("C12 pre-SYNC cached timestamp rejected by actual adapter",r.run.reason==CSP_CHECK_TRANSPORT&&sync_sent==1&&targets_sent==2&&stopped(&r,3));
    init(3); cancel_at_target=1; r=CspProduction_Run(3,plans,&hooks);
    verdict("C12 cancellation inside exchange stops before further targets",r.run.reason==CSP_CHECK_CANCELLED&&targets_sent==1&&sync_sent==0&&stopped(&r,3)&&r.run.abort_requested);
    init(3); session_fail_at_sync=1; r=CspProduction_Run(3,plans,&hooks);
    verdict("C12 session change aborts before accepting feedback",r.run.reason==CSP_CHECK_TRANSPORT&&sync_sent==1&&r.run.accepted_cycles==0&&stopped(&r,3));
    init(3); axis_z.current_mode=1; r=CspProduction_Run(3,plans,&hooks);
    verdict("C12 invalid mode preflight sends no targets",!r.started&&r.run.reason==CSP_CHECK_INVALID&&targets_sent==0&&sync_sent==0);
    init(1); axis_z.cia402_state=CIA402_STATE_OPERATION_ENABLED; axis_z.statusword=0x8637U; r=CspProduction_Run(1,plans,&hooks);
    verdict("C12 powered unselected axis preflight refused",!r.started&&targets_sent==0&&sync_sent==0);
    init(3); axis_x.csp_initial_target=156; r=CspProduction_Run(3,plans,&hooks);
    verdict("C12 stale starting target preflight refused",!r.started&&targets_sent==0&&sync_sent==0);
    init(3); suppress_feedback_mask=2; stop_failed_mask=1; r=CspProduction_Run(3,plans,&hooks);
    verdict("C12 abort reports rejected X shutdown and still attempts Z",stopped(&r,3)&&r.shutdown_enqueued_mask==2&&stop_attempts==2&&auth[0]==MOTION_AUTH_FAULT&&auth[1]==MOTION_AUTH_FAULT&&order_ok);
    init(3); stop_failed_mask=1; r=CspProduction_Run(3,plans,&hooks);
    verdict("C12 clean transport but rejected shutdown is not overall success",r.clean_finished&&r.run.reason==CSP_CHECK_TRANSPORT&&stopped(&r,3)&&r.shutdown_enqueued_mask==2&&auth[0]==MOTION_AUTH_FAULT);
    /* Inject a second-cycle failure: never classify the historical hardware
     * cause from a simulation. This verifies the actual diagnostic path. */
    init(3); suppress_z_after_feedback=1U; r=CspProduction_Run(3,plans,&hooks);
    verdict("Diagnostic identifies second-cycle target failure without retry",
        r.run.reason==CSP_CHECK_TRANSPORT && r.run.accepted_cycles==1U &&
        r.run.attempted_cycles==2U && r.detail_cycle==2U &&
        stopped(&r,3) &&
#if CSP_CYCLE_PERIOD_MS == 10U
        r.detail==CSP_DIAG_TARGET_DEADLINE && r.detail_axis==2U && r.sync_fault==SYNC_DIAG_NONE
#else
        r.detail==CSP_DIAG_CACHED_HEALTH && r.sync_fault==SYNC_DIAG_DEADLINE_TARGET_PENDING
#endif
    );
    init(3); suppress_feedback_mask=2U; r=CspProduction_Run(3,plans,&hooks);
    verdict("Diagnostic distinguishes missing feedback from pending target",
        r.run.reason==CSP_CHECK_TRANSPORT && r.detail_cycle==1U &&
#if CSP_CYCLE_PERIOD_MS == 10U
        r.detail==CSP_DIAG_FEEDBACK_DEADLINE && r.sync_fault==SYNC_DIAG_NONE
#else
        r.detail==CSP_DIAG_CACHED_HEALTH && r.sync_fault==SYNC_DIAG_DEADLINE_TARGET_MISSING
#endif
    );
    init(3); session_fail_at_sync=1; r=CspProduction_Run(3,plans,&hooks);
    verdict("Diagnostic records original session failure before shutdown",
        r.detail==CSP_DIAG_SESSION && r.detail_cycle==1U &&
        r.sync_fault==SYNC_DIAG_NONE && stopped(&r,3));
    init(3); r=CspProduction_Run(3,plans,&hooks);
    verdict("Successful run has no error detail",r.run.reason==CSP_CHECK_OK && r.detail==CSP_DIAG_NONE && r.sync_fault==SYNC_DIAG_NONE && r.late_confirm_cycles==0U);
    /* Readiness: production command owns all enable attempts until shutdown. */
    const int32_t delta_pair[2]={3,-3};
    init_disabled(3); r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("P3 combined paired command verifies both off before enabling, then runs and stops",
        r.initial_off_mask==3U&&r.enable_attempted_mask==3U&&enable_calls==2&&order_ok&&
        r.run.reason==CSP_CHECK_OK&&r.run.accepted_cycles==EXPECTED_CYCLES&&stopped(&r,3));
    init_disabled(1); r=CspProduction_PrepareAndRun(1,delta_pair,&hooks);
    verdict("P3 combined single X command excludes Z from enable and shutdown",
        r.run.reason==CSP_CHECK_OK&&r.enable_attempted_mask==1U&&enable_mask==1U&&
        r.initial_off_mask==3U&&enable_calls==1&&stopped(&r,1)&&order_ok);
    init_disabled(3); const int32_t bad[2]={250,0}; r=CspProduction_PrepareAndRun(3,bad,&hooks);
    verdict("P3 out-of-window endpoint refused before any enable or shutdown",
        !r.started&&r.initial_off_mask==3U&&enable_calls==0&&stop_attempts==0&&targets_sent==0);
    init_disabled(1); axis_z.statusword=0x8637U; axis_z.cia402_state=CIA402_STATE_OPERATION_ENABLED;
    r=CspProduction_PrepareAndRun(1,delta_pair,&hooks);
    verdict("P1 unexpected powered unselected axis refused without removing unowned torque",
        !r.started&&r.initial_off_mask==1U&&enable_calls==0&&stop_attempts==0&&targets_sent==0);
    init_disabled(3); fail_read_mask=2U; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("P3 failed disabled-state read prevents all enable attempts",
        !r.started&&r.initial_off_mask==1U&&enable_calls==0&&stop_attempts==0);
    init_disabled(3); fail_enable_mask=2U; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("P1 failed second enable shuts down both attempted axes, preserves both faults",
        !r.started&&r.enable_attempted_mask==3U&&targets_sent==0&&sync_sent==0&&
        r.run.abort_requested&&stopped(&r,3)&&auth[0]==MOTION_AUTH_FAULT&&auth[1]==MOTION_AUTH_FAULT);
    init_disabled(3); fail_enable_mask=1U; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("P1 failed first enable requests shutdown only for attempted axis",
        !r.started&&r.enable_attempted_mask==1U&&enable_calls==1&&stopped(&r,1)&&targets_sent==0);
    init_disabled(3); stale_target_mask=1U; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("P1 stale post-enable target rejects cyclic start and shuts down both attempted axes",
        !r.started&&r.enable_attempted_mask==3U&&targets_sent==0&&stopped(&r,3));
    init_disabled(3); drift_enable_mask=1U; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("P3 changed starting position is not silently replanned",
        !r.started&&r.enable_attempted_mask==3U&&targets_sent==0&&stopped(&r,3));
    init_disabled(3); cancel_enable_mask=1U; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("P3 startup cancellation prevents second enable and cyclic start",
        !r.started&&r.run.reason==CSP_CHECK_CANCELLED&&r.enable_attempted_mask==1U&&
        enable_calls==1&&targets_sent==0&&stopped(&r,1));
    init_disabled(3); enable_delay_us=CSP_STARTUP_REVIEW_BUDGET_MS*1000U;
    r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("P3 expired cooperative startup budget prevents second enable and cyclic start",
        !r.started&&r.run.reason==CSP_CHECK_TRANSPORT&&r.enable_attempted_mask==1U&&
        enable_calls==1&&targets_sent==0&&stopped(&r,1));
    init_disabled(3);
    /* The thirteenth session check is the lower-level runner's entry check,
     * after the wrapper's paired preflight/enable/readback checks. */
    session_fail_at_call=13U; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("P1 runner entry refusal after both enables still requests both shutdowns",
        !r.started&&r.enable_attempted_mask==3U&&enable_calls==2&&targets_sent==0&&
        sync_sent==0&&r.run.abort_requested&&stopped(&r,3));
    init_disabled(3); stale_target_mask=1U; stop_failed_mask=1U;
    r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("P1 startup refusal reports rejected shutdown and still attempts second axis",
        !r.started&&r.enable_attempted_mask==3U&&stopped(&r,3)&&
        r.shutdown_enqueued_mask==2U&&auth[0]==MOTION_AUTH_FAULT&&auth[1]==MOTION_AUTH_FAULT);
    init_disabled(3); armed=false; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("Diagnostic reports disarmed startup",r.run.reason==CSP_CHECK_INVALID && r.detail==CSP_DIAG_DISARMED && enable_calls==0U);
    init_disabled(3); axis_z.csp_pdo_verified=false; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("Diagnostic reports Z PDO mismatch",r.run.reason==CSP_CHECK_INVALID && r.detail==CSP_DIAG_PDO && r.detail_axis==2U && enable_calls==0U);
    init_disabled(3); fail_read_mask=2U; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("Diagnostic reports failed Z read",r.detail==CSP_DIAG_READ_DRIVE && r.detail_axis==2U && enable_calls==0U);
    init_disabled(3); fail_enable_mask=2U; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("Diagnostic reports second enable failure",r.detail==CSP_DIAG_ENABLE && r.detail_axis==2U && stopped(&r,3));
    init_disabled(3); stale_target_mask=1U; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("Diagnostic reports X target mismatch",r.detail==CSP_DIAG_TARGET_MISMATCH && r.detail_axis==1U && stopped(&r,3));
    init_disabled(3); enable_delay_us=CSP_STARTUP_REVIEW_BUDGET_MS*1000U; r=CspProduction_PrepareAndRun(3,delta_pair,&hooks);
    verdict("Diagnostic reports startup budget expiry",r.run.reason==CSP_CHECK_TRANSPORT && r.detail==CSP_DIAG_START_BUDGET && enable_calls==1U);
    init_disabled(3); r=CspProduction_PrepareAndRun(3,bad,&hooks);
    verdict("Diagnostic reports invalid plan",r.detail==CSP_DIAG_PLAN && enable_calls==0U);
    csp_stop_observation_t stop=observe(0);
    verdict("P4 immediate both-off observation",stop.observed_mask==3U&&stop.attempts[0]==1U&&stop.attempts[1]==1U&&stop_attempts==0);
    stop=observe(1);
    verdict("P4 delayed X shutdown observed without resending",stop.observed_mask==3U&&stop.attempts[0]==3U&&stop.elapsed_ms==20U&&stop_attempts==0);
    stop=observe(2);
    verdict("P4 persistent read failure cannot confirm stop",stop.observed_mask!=3U&&stop.elapsed_ms>=990U&&stop_attempts==0);
    stop=observe(3);
    verdict("P4 nonstationary feedback cannot confirm stop",stop.observed_mask!=3U&&stop.velocity[0]==2&&stop_attempts==0);
    stop=observe(4);
    verdict("P4 session change invalidates observation",stop.observed_mask==0U&&stop_attempts==0);
    stop=observe(5);
    verdict("P4 persistent powered state cannot confirm stop",stop.observed_mask!=3U&&stop.statusword[0]==0x8637U&&stop_attempts==0);
    stop=observe(6);
    verdict("P4 earlier off sample not reused if other axis changes",stop.observed_mask!=3U&&stop_attempts==0);
    printf("CSP production adapter (simulated bus): %u passed, %u failed\n",pass,fail);
    return fail?1:0;
}
