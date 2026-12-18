/* console_commands.c — Command handlers, arming/session epoch, boot counters and verified PDO selection; main-loop RX supervision and diagnostic dispatch. Depends on console, motion, PDO and CSP modules. */
/* Console command dispatch and existing application session supervision.
 * Keep authorization/session state private here: the original CAN RX drain
 * and command handlers share it, with no change to their interlocks. */
#include "console_commands.h"
#include "console_registry.h"
#include "console_reply.h"
#include "app_diagnostics.h"
#include "app_config.h"
#include "console.h"
#include "can_driver.h"
#include "canopen_sdo.h"
#include "canopen_pdo.h"
#include "cia402.h"
#include "axis.h"
#include "motion_control.h"
#include "lab_motion_limits.h"
#include "canopen_sync.h"
#include "sync_group.h"
#include "canopen_nmt.h"
#include "pdo_mode.h"
#include "timing_log.h"
#include "csp_production.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

extern UART_HandleTypeDef huart3;
extern axis_t axis_x, axis_z;
extern sync_group_t sync_group;

static bool motion_armed = false;
static volatile uint8_t csp_active_mask;
static bool csp_starting;
static uint32_t csp_start_tick;
static uint32_t last_logged_cycle = 0U;
uint8_t Console_ActiveCspMask(void)
{
    return csp_active_mask;
}

static console_error_t Console_PrintScaling(uint8_t node_id)
{
    static const struct
    {
        uint16_t index;
        uint8_t subindex;
        const char *name;
    } objects[] =
    {
        {0x6091, 0x01, "Gear ratio numerator"},
        {0x6091, 0x02, "Gear ratio denominator"},
        {0x6092, 0x01, "Feed constant numerator"},
        {0x6092, 0x02, "Feed constant denominator"},
        {0x608F, 0x01, "Encoder increments"},
        {0x608F, 0x02, "Encoder revolutions"},
        {0x6064, 0x00, "Actual position"},
        {0x6062, 0x00, "Position demand"},
        {0x607A, 0x00, "Target position"},
        {0x6081, 0x00, "Profile velocity"},
        {0x6083, 0x00, "Profile acceleration"},
        {0x60FF, 0x00, "Target velocity"},
        {0x607D, 0x01, "Minimum position limit"},
        {0x607D, 0x02, "Maximum position limit"},
        {0x6065, 0x00, "Following error window"},
        {0x6066, 0x00, "Following error timeout"},
        {0x605A, 0x00, "Quick-stop option"},
        {0x605B, 0x00, "Shutdown option"},
		{0x605C, 0x00, "Disable operation option"},
		{0x605D, 0x00, "Halt option"},

		/* Read-only torque capability and configuration diagnostics. */
		{0x6502, 0x00, "Supported drive modes"},
		{0x3202, 0x00, "Drive submode"},
		{0x6071, 0x00, "Target torque"},
		{0x6072, 0x00, "Maximum torque"},
		{0x6073, 0x00, "Maximum current"},
		{0x6076, 0x00, "Motor rated torque"},
		{0x6077, 0x00, "Actual torque"},
		{0x6080, 0x00, "Maximum motor speed"},
		{0x6087, 0x00, "Torque slope"},
		{0x60B2, 0x00, "Torque offset"}
    };

    char msg[120];
    bool all_ok=true;

    for (uint32_t i = 0;
         i < sizeof(objects) / sizeof(objects[0]);
         i++)
    {
        int len = snprintf(
            msg,
            sizeof(msg),
            "Node %u | %s | 0x%04X:%02X\r\n",
            node_id,
            objects[i].name,
            objects[i].index,
            objects[i].subindex
        );

        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)msg,
            len,
            HAL_MAX_DELAY
        );

        HAL_StatusTypeDef status =
            CANopen_SDO_ReadAndPrint(
                node_id,
                objects[i].index,
                objects[i].subindex,
                500
            );

        if (status != HAL_OK)
        {
            all_ok=false;
            const char *error =
                (status == HAL_TIMEOUT)
                ? "SDO TIMEOUT\r\n"
                : "SDO READ FAILED / ABORT\r\n";

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)error,
                strlen(error),
                HAL_MAX_DELAY
            );
        }
    }
    return all_ok ? CONSOLE_OK : CONSOLE_ERR_READ;
}
void TimingLog_TryRecordCurrentCycle(void)
{
    if (!TimingLog_IsRunning()) return;
    canopen_sync_cycle_t cycle = {0};
    if (!CANopen_SYNC_GetCompletedCycle(&cycle) || cycle.cycle == last_logged_cycle)
        return;
    uint32_t now = DWT->CYCCNT;
    uint32_t clocks_per_ms = SystemCoreClock / 1000U;
    uint32_t now_ms = HAL_GetTick();
    if (!axis_x.tpdo1_valid || !axis_z.tpdo1_valid || !axis_x.tpdo2_valid || !axis_z.tpdo2_valid ||
        (uint32_t)(now_ms-axis_x.tpdo1_last_seen_ms)>cycle.period_ms ||
        (uint32_t)(now_ms-axis_z.tpdo1_last_seen_ms)>cycle.period_ms ||
        (uint32_t)(now_ms-axis_x.tpdo2_last_seen_ms)>cycle.period_ms ||
        (uint32_t)(now_ms-axis_z.tpdo2_last_seen_ms)>cycle.period_ms) return;
    /* Diagnostic capture only: both position and status frames must be
     * observed in the completed cycle's conservative timestamp window. */
    if (!CANopen_SYNC_FeedbackIsCurrent(&cycle, axis_x.tpdo1_rx_dwt, now, clocks_per_ms) ||
        !CANopen_SYNC_FeedbackIsCurrent(&cycle, axis_z.tpdo1_rx_dwt, now, clocks_per_ms) ||
        !CANopen_SYNC_FeedbackIsCurrent(&cycle, axis_x.tpdo2_rx_dwt, now, clocks_per_ms) ||
        !CANopen_SYNC_FeedbackIsCurrent(&cycle, axis_z.tpdo2_rx_dwt, now, clocks_per_ms)) return;
    timing_log_entry_t entry = {0};
    entry.cycle = cycle.cycle;
    entry.sync_request_dwt = cycle.scheduled_dwt;
    entry.sync_tx_complete_dwt = cycle.completed_dwt;
    entry.x1_tpdo2_rx_dwt = axis_x.tpdo2_rx_dwt;
    entry.x2_tpdo2_rx_dwt = axis_z.tpdo2_rx_dwt;
    entry.x1_position = axis_x.actual_position;
    entry.x2_position = axis_z.actual_position;
    /* Do not record a snapshot if the scheduler crossed a cycle boundary. */
    canopen_sync_cycle_t confirm = {0};
    if (!CANopen_SYNC_GetCompletedCycle(&confirm) || confirm.cycle != cycle.cycle ||
        confirm.scheduled_dwt != cycle.scheduled_dwt) return;
    if (TimingLog_Record(&entry)) last_logged_cycle = cycle.cycle;
}
bool Motion_IsSystemArmed(void)
{
    /* During the combined CSP startup, prevent additional authorization
     * after cancellation or expiry. This is a cooperative software guard,
     * not a guarantee of physical stopping within the budget. */
    return motion_armed && (!csp_starting || (!Console_CancelRequested() &&
        (CANopen_SYNC_IsEnabled() ||
         (uint32_t)(HAL_GetTick()-csp_start_tick)<CSP_STARTUP_REVIEW_BUDGET_MS)));
}

static bool Motion_TargetWithinDriveLimits(
    uint8_t node_id,
    int32_t target)
{
    uint32_t raw_min = 0U;
    uint32_t raw_max = 0U;
    int32_t min_position;
    int32_t max_position;

    if (CANopen_ReadU32(
            node_id, 0x607D, 0x01,
            &raw_min, 500U) != HAL_OK)
        return false;

    if (CANopen_ReadU32(
            node_id, 0x607D, 0x02,
            &raw_max, 500U) != HAL_OK)
        return false;

    min_position = (int32_t)raw_min;
    max_position = (int32_t)raw_max;

    /* Reject missing, invalid or inconsistent limits. */
    if (min_position >= max_position)
        return false;

    return (target >= min_position) &&
           (target <= max_position);
}

static bool Motion_CalculateBoundedTarget(
    int32_t current_position,
    int32_t delta,
    int32_t *target_position)
{
    if (target_position == NULL)
        return false;

    /* Reject zero and displacement beyond the configured bound. */
    if ((delta == 0) ||
        ((int64_t)delta < -(int64_t)MOTION_LAB_MAX_DELTA) ||
        ((int64_t)delta >  (int64_t)MOTION_LAB_MAX_DELTA))
        return false;

    /* Use 64-bit arithmetic to prevent signed overflow. */
    int64_t target =
        (int64_t)current_position + (int64_t)delta;

    if ((target < INT32_MIN) || (target > INT32_MAX))
        return false;

    *target_position = (int32_t)target;

    return true;
}
/* A reference command is an operator assertion of physically checked clearance,
 * not homing. Never infer clearance from encoder data. */
static uint32_t boot_count[2];
static uint32_t boot_epoch;
static pdo_mode_t verified_pdo_mode=PDO_MODE_UNKNOWN;
static void Console_SetVerifiedPdoMode(pdo_mode_t mode)
{
    verified_pdo_mode=mode;
    axis_x.csp_pdo_verified=axis_z.csp_pdo_verified=(mode==PDO_MODE_CSP);
}
static uint32_t Console_SessionEpoch(void) { return boot_epoch; }
static const char *Console_PdoModeName(void)
{
    return verified_pdo_mode==PDO_MODE_PP ? "PP" : verified_pdo_mode==PDO_MODE_CSP ? "CSP" : "UNKNOWN";
}
static bool Console_HbFresh(const axis_t *a)
{
    return a->heartbeat_last_seen_ms != 0U &&
        (uint32_t)(HAL_GetTick()-a->heartbeat_last_seen_ms) <= CONSOLE_HEARTBEAT_TIMEOUT_MS;
}
static bool Console_ReadDrive(axis_t *a, int32_t *position, int32_t *velocity)
{
    uint16_t sw=0U; uint8_t mode=0U; uint32_t sub=0U, pos=0U, vel=0U;
    uint32_t epoch=boot_epoch;
    if (CANopen_ReadStatusword(a->node_id,&sw,CONSOLE_DRIVE_READ_TIMEOUT_MS)!=HAL_OK ||
        CANopen_ReadU8(a->node_id,0x6061U,0U,&mode,CONSOLE_DRIVE_READ_TIMEOUT_MS)!=HAL_OK ||
        CANopen_ReadU32(a->node_id,0x3202U,0U,&sub,CONSOLE_DRIVE_READ_TIMEOUT_MS)!=HAL_OK ||
        CANopen_ReadU32(a->node_id,0x6064U,0U,&pos,CONSOLE_DRIVE_READ_TIMEOUT_MS)!=HAL_OK ||
        CANopen_ReadU32(a->node_id,0x606CU,0U,&vel,CONSOLE_DRIVE_READ_TIMEOUT_MS)!=HAL_OK) return false;
    CAN_Driver_ServiceRx();
    if (epoch!=boot_epoch) return false;
    a->statusword=sw; a->cia402_state=CIA402_DecodeState(sw);
    a->current_mode=(int8_t)mode; a->drive_submode_0x3202=sub;
    a->actual_position=(int32_t)pos; *position=(int32_t)pos; *velocity=(int32_t)vel;
    return true;
}
static bool Console_PowerOff(const axis_t *a)
{
    return (a->statusword & 0x0010U)==0U &&
        (a->cia402_state==CIA402_STATE_SWITCH_ON_DISABLED ||
         a->cia402_state==CIA402_STATE_READY_TO_SWITCH_ON);
}
static axis_t *Console_Axis(const char *name)
{
    if (strcmp(name,"x")==0) return &axis_x;
    if (strcmp(name,"z")==0) return &axis_z;
    return NULL;
}
static console_error_t Console_Reference(axis_t *a, long minus, long plus)
{
    int32_t p1=0,p2=0,v=0; char msg[180]; uint32_t epoch=boot_epoch;
    if (a==NULL || motion_armed || minus<=0 || plus<=0 || minus>INT32_MAX || plus>INT32_MAX ||
        Motion_GetAuthState(a)!=MOTION_AUTH_DISABLED || !Console_HbFresh(a) ||
        a->nmt_state!=0x05U) goto refused;
    a->bench_window_valid=false; a->bench_reference_validated=false; a->prepared=false;
    if (!Console_ReadDrive(a,&p1,&v) || !Console_PowerOff(a) || v < -1 || v > 1) goto refused;
    HAL_Delay(50U); CAN_Driver_ServiceRx();
    if (!Console_ReadDrive(a,&p2,&v) || !Console_PowerOff(a) || v < -1 || v > 1 ||
        (int64_t)p2-p1 < -1 || (int64_t)p2-p1 > 1 || epoch!=boot_epoch ||
        !Console_HbFresh(a) || a->nmt_state!=0x05U) goto refused;
    int64_t lo=(int64_t)p2-minus, hi=(int64_t)p2+plus;
    if (lo<INT32_MIN || hi>INT32_MAX) goto refused;
    a->bench_min=(int32_t)lo; a->bench_max=(int32_t)hi;
    a->bench_window_valid=true; a->bench_reference_validated=true;
    snprintf(msg,sizeof(msg),"REF | node=%u actual=%ld window=[%ld,%ld] drift=%ld validated=1 MANUAL_CLEARANCE_ONLY\r\n",
        a->node_id,(long)p2,(long)lo,(long)hi,(long)((int64_t)p2-p1)); Console_Print(msg); return CONSOLE_OK;
refused:
    Console_Print("DETAIL ERR REF | requires disarmed, operational, stationary, power off, checked clearance and valid offsets\r\n");
    return CONSOLE_ERR_GUARD;
}
static console_error_t Console_Status(void)
{
    axis_t *axes[]={&axis_x,&axis_z}; char msg[256];
    const canopen_sync_state_t *sync=CANopen_SYNC_GetState();
    snprintf(msg,sizeof(msg),"STATUS | build=%s armed=%u rx_drop=%lu SYNC=%s period=%lu cycles=%lu completed=%lu log_count=%lu tx_fault=%u pending=%u PDO=%s CSP=%s\r\n",
        FIRMWARE_BUILD_NAME,(unsigned)motion_armed,(unsigned long)CAN_Driver_GetRxDroppedCount(),
        CANopen_SYNC_IsEnabled()?"ON":"OFF",(unsigned long)sync->period_ms,(unsigned long)sync->cycle_count,
        (unsigned long)sync->completed_cycle_count,(unsigned long)TimingLog_GetCount(),
        (unsigned)CANopen_SYNC_HasTxFault(),(unsigned)sync->tx_pending,Console_PdoModeName(),CSP_PRODUCTION_ENABLE?"BENCH_ENABLED":"BLOCKED"); Console_Print(msg);
    if (CANopen_SYNC_IsEnabled() || sync->tx_pending) {
        /* Cached synchronous feedback only; avoid a long SDO dump. */
        uint32_t clocks=SystemCoreClock/1000U, now=DWT->CYCCNT;
        for (unsigned i=0;i<2;i++) {
            axis_t *a=axes[i];
            unsigned long age1=(a->tpdo1_rx_dwt && clocks)?(unsigned long)((uint32_t)(now-a->tpdo1_rx_dwt)/clocks):UINT32_MAX;
            unsigned long age2=(a->tpdo2_rx_dwt && clocks)?(unsigned long)((uint32_t)(now-a->tpdo2_rx_dwt)/clocks):UINT32_MAX;
            snprintf(msg,sizeof(msg),"SYNC AXIS %c | nmt=%02X sw=%04X mode=%d actual=%ld hb=%u tpdo1_age_ms=%lu tpdo2_age_ms=%lu CACHED\r\n",
                i?'Z':'X',a->nmt_state,a->statusword,a->current_mode,(long)a->actual_position,
                (unsigned)Console_HbFresh(a),age1,age2); Console_Print(msg);
        }
        return CONSOLE_OK;
    }
    bool all_ok=true;
    for (unsigned i=0;i<2;i++) {
        axis_t *a=axes[i]; int32_t p=0,v=0; uint32_t t=0,tv=0,lo=0,hi=0;
        bool ok=Console_ReadDrive(a,&p,&v) &&
            CANopen_ReadU32(a->node_id,0x607AU,0U,&t,200U)==HAL_OK &&
            CANopen_ReadU32(a->node_id,0x60FFU,0U,&tv,200U)==HAL_OK &&
            CANopen_ReadU32(a->node_id,0x607DU,1U,&lo,200U)==HAL_OK &&
            CANopen_ReadU32(a->node_id,0x607DU,2U,&hi,200U)==HAL_OK;
        if (!ok) all_ok=false;
        snprintf(msg,sizeof(msg),"AXIS %c | reads=%u hb=%u boot=%lu nmt=%02X sw=%04X mode=%d auth=%d ref=%u window=[%ld,%ld] actual=%ld vel=%ld target=%ld target_vel=%ld limits=[%ld,%ld]\r\n",
          i?'Z':'X',(unsigned)ok,(unsigned)Console_HbFresh(a),(unsigned long)boot_count[i],a->nmt_state,a->statusword,a->current_mode,(int)Motion_GetAuthState(a),
          (unsigned)a->bench_window_valid,(long)a->bench_min,(long)a->bench_max,(long)p,(long)v,(long)(int32_t)t,(long)(int32_t)tv,(long)(int32_t)lo,(long)(int32_t)hi); Console_Print(msg);
    }
    return all_ok ? CONSOLE_OK : CONSOLE_ERR_READ;
}
/* Shutdown can remove holding torque. Z must be physically supported and
 * assessed by the supervising operator before a disable request. */
static bool Console_Disable(axis_t *a)
{
    int32_t p=0,v=0; uint32_t epoch=boot_epoch;
    a->safety_gate_ok=false;
    if (!Console_ReadDrive(a,&p,&v) || v < -1 || v > 1 || epoch!=boot_epoch) goto failed;
    if (!Console_PowerOff(a)) {
        if (a->nmt_state!=0x05U || a->current_mode==0 || v < -1 || v > 1 ||
            epoch!=boot_epoch || CANopen_SendRPDO1(a->rpdo1_cob_id,0x0006U,a->current_mode,a->drive_submode_0x3202)!=HAL_OK) goto failed;
        uint32_t start=HAL_GetTick(); bool confirmed=false;
        do { confirmed=Console_ReadDrive(a,&p,&v) && Console_PowerOff(a) && v>=-1 && v<=1 && epoch==boot_epoch;
             if (confirmed) break;
             HAL_Delay(10U); CAN_Driver_ServiceRx();
        } while ((uint32_t)(HAL_GetTick()-start)<1000U);
        if (!confirmed) goto failed;
    }
    Motion_AuthDisable(a); a->bench_window_valid=false; a->bench_reference_validated=false;
    return true;
failed:
    Motion_AuthFault(a); a->bench_window_valid=false; a->bench_reference_validated=false; return false;
}
static void Console_InvalidatePdoState(void)
{
    Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
    motion_armed=false;
    axis_x.bench_window_valid=axis_z.bench_window_valid=false;
    axis_x.bench_reference_validated=axis_z.bench_reference_validated=false;
    axis_x.prepared=axis_z.prepared=false;
    axis_x.config_write_active=axis_z.config_write_active=false;
}
static void Console_PdoDiagnostic(const char *action, bool ok, const pdo_mode_diag_t *d)
{
    char msg[220];
    snprintf(msg,sizeof(msg),"%s | result=%u PDO=%s stage=%u node=%u index=0x%04X sub=%u expected=0x%08lX observed=0x%08lX may_have_changed=%u\r\n",
        action,ok?0U:1U,Console_PdoModeName(),d->stage,d->node,d->index,d->subindex,
        (unsigned long)d->expected,(unsigned long)d->observed,(unsigned)d->may_have_changed); Console_Print(msg);
}
static console_error_t Console_PdoMode(pdo_mode_t requested)
{
    pdo_mode_diag_t d={0};
    if (motion_armed || CANopen_SYNC_IsEnabled() || CANopen_SYNC_GetState()->tx_pending) {
        Console_Print("DETAIL ERR PDO MODE | requires disarmed, SYNC off and idle, both axes power off\r\n"); return CONSOLE_ERR_GUARD;
    }
    Console_InvalidatePdoState();
    bool ok=PdoMode_Configure(&axis_x,&axis_z,requested,Console_SessionEpoch,&d);
    if (ok) Console_SetVerifiedPdoMode(requested);
    if (!ok && d.may_have_changed) { Motion_AuthFault(&axis_x); Motion_AuthFault(&axis_z); }
    Console_PdoDiagnostic("PDO MODE",ok,&d);
    if (!ok && d.may_have_changed) Console_Print("DETAIL ERR PDO PARTIAL | inspect both drives; no automatic rollback; references invalid\r\n");
    return ok ? CONSOLE_OK : CONSOLE_ERR_CONFIG;
}
static bool Console_SyncBothOff(void)
{
    int32_t p=0,v=0; uint32_t epoch=boot_epoch;
    axis_t *axes[2]={&axis_x,&axis_z};
    if (motion_armed) return false;
    for (unsigned i=0;i<2;i++) {
        axis_t *a=axes[i];
        if (Motion_GetAuthState(a)!=MOTION_AUTH_DISABLED || !Console_HbFresh(a) ||
            !Console_ReadDrive(a,&p,&v) || !Console_PowerOff(a) || v < -1 || v > 1 ||
            !Console_HbFresh(a) || epoch!=boot_epoch) return false;
    }
    return true;
}
/* CSP production preflight is separate from the periodic transport: SDO
 * reads are forbidden once the target-gated scheduler has started. */
static bool Console_CspSession(void *context)
{
    const uint32_t *epoch=context;
    return *epoch==boot_epoch && Motion_IsSystemArmed() && verified_pdo_mode==PDO_MODE_CSP;
}
static bool Console_CspCancelled(void *context)
{
    (void)context; return Console_CancelRequested();
}
static bool Console_CspReadDrive(void *context, axis_t *axis, int32_t *position, int32_t *velocity)
{
    const uint32_t *epoch=context;
    return *epoch==boot_epoch && Console_ReadDrive(axis,position,velocity) && *epoch==boot_epoch;
}
/* Post-run session check deliberately does not require arming: motion is
 * already inhibited. Observation cannot authorize or resend a shutdown. */
static bool Console_CspStopSession(void *context)
{
    return *(const uint32_t *)context==boot_epoch && !motion_armed &&
        !CANopen_SYNC_IsEnabled() && !CANopen_SYNC_GetState()->tx_pending &&
        !CANopen_SYNC_GetState()->pending_target;
}
static bool Console_CspStopRead(void *context, axis_t *a, int32_t *p, int32_t *v)
{
    return Console_CspStopSession(context) && Console_HbFresh(a) &&
        Console_ReadDrive(a,p,v) && Console_HbFresh(a) && Console_CspStopSession(context);
}
static void Console_CspStopPause(void *context)
{
    (void)context; HAL_Delay(10U); CAN_Driver_ServiceRx();
}
static console_error_t Console_CspRun(uint8_t mask, const int32_t delta[2])
{
    if (!CSP_PRODUCTION_ENABLE) {
        Console_Print("DETAIL ERR CSP | production commands blocked in review build\r\n"); return CONSOLE_ERR_DISABLED;
    }
    if (CANopen_SYNC_IsEnabled() || CANopen_SYNC_GetState()->tx_pending ||
        CANopen_SYNC_GetState()->pending_target || TimingLog_IsRunning()) {
        Console_Print("DETAIL ERR CSP START | existing transport/log active; no enable attempted; inspect status\r\n");
        return CONSOLE_ERR_BUSY;
    }
    Console_ClearCancel();
    csp_start_tick=HAL_GetTick();
    csp_starting=true;
    csp_active_mask=mask;
    uint32_t epoch=boot_epoch;
    const csp_production_hooks_t hooks={.context=&epoch,.session_ok=Console_CspSession,
        .cancelled=Console_CspCancelled,.heartbeat_timeout_ms=CONSOLE_HEARTBEAT_TIMEOUT_MS,
        .clocks_per_ms=SystemCoreClock/1000U,.read_drive=Console_CspReadDrive};
    csp_production_report_t r=CspProduction_PrepareAndRun(mask,delta,&hooks);
    csp_starting=false;
    csp_active_mask=0U;
    motion_armed=false;
    /* Motion_AuthDisable explicitly retains MOTION_AUTH_FAULT. */
    Motion_AuthDisable(&axis_x); Motion_AuthDisable(&axis_z);
    /* Both requests have been attempted before any blocking readback. A
     * successful enqueue does not prove a stop. Never retry automatically.
     * Observe BOTH axes; a pre-existing, unowned powered axis is a refusal,
     * not authorization to remove its holding torque automatically. */
    csp_stop_observation_t stop=CspProduction_ObserveStop(&epoch,
        Console_CspStopSession,Console_CspStopRead,Console_CspStopPause);
    uint8_t observed=stop.observed_mask;
    if (!(observed&1U)) Motion_AuthFault(&axis_x);
    if (!(observed&2U)) Motion_AuthFault(&axis_z);
    const bool success=r.run.reason==CSP_CHECK_OK && r.clean_finished &&
        r.shutdown_enqueued_mask==mask && observed==3U;
    if (!success) Console_InvalidatePdoState();
    char msg[360];
    snprintf(msg,sizeof(msg),"CSP RUN | result=%u reason=%u attempted=%lu accepted=%lu clean=%u max_ex=%lu max_ez=%lu max_diff=%lu x=%ld z=%ld final_mask=%u initial_off=%u enable_attempt=%u stop_attempt=%u stop_enqueue=%u off_observed=%u POWER_OFF_NOT_SAFETY_RATED\r\n",
        success?0U:1U,(unsigned)r.run.reason,(unsigned long)r.run.attempted_cycles,(unsigned long)r.run.accepted_cycles,
        (unsigned)r.clean_finished,(unsigned long)r.run.max_follow_error[0],
        (unsigned long)r.run.max_follow_error[1],(unsigned long)r.run.max_axis_error_difference,
        (long)r.run.final_position[0],(long)r.run.final_position[1],(unsigned)r.run.final_valid_mask,
        (unsigned)r.initial_off_mask,(unsigned)r.enable_attempted_mask,
        (unsigned)r.shutdown_attempted_mask,(unsigned)r.shutdown_enqueued_mask,(unsigned)observed);
    Console_Print(msg);
    snprintf(msg,sizeof(msg),"CSP STOP OBS | elapsed_ms=%lu reads=%u off=%u x_attempts=%lu z_attempts=%lu x_sw=%04X z_sw=%04X x_vel=%ld z_vel=%ld LAST_READ_ONLY\r\n",
        (unsigned long)stop.elapsed_ms,(unsigned)stop.read_mask,(unsigned)observed,
        (unsigned long)stop.attempts[0],(unsigned long)stop.attempts[1],
        (unsigned)stop.statusword[0],(unsigned)stop.statusword[1],
        (long)stop.velocity[0],(long)stop.velocity[1]); Console_Print(msg);
    snprintf(msg,sizeof(msg),"CSP TIMING | late_confirm_cycles=%lu\r\n",
             (unsigned long)r.late_confirm_cycles);
    Console_Print(msg);
    if (r.detail!=CSP_DIAG_NONE) {
        snprintf(msg,sizeof(msg),"CSP DIAG | detail=%u axis_bit=%u cycle=%lu sync_fault=%u FIRST_FAILED_CHECK\r\n",
            (unsigned)r.detail,(unsigned)r.detail_axis,(unsigned long)r.detail_cycle,(unsigned)r.sync_fault);
        Console_Print(msg);
    }
    if (observed!=3U || (r.shutdown_attempted_mask & ~r.shutdown_enqueued_mask)!=0U)
        Console_Print("DETAIL ERR CSP STOP NOT VERIFIED | use supervised recovery; do not rearm\r\n");
    if (!r.started) Console_Print("DETAIL ERR CSP START REFUSED | no cyclic targets sent; inspect stop and enable masks\r\n");
    return success ? CONSOLE_OK :
        (observed!=3U || (r.shutdown_attempted_mask & ~r.shutdown_enqueued_mask)!=0U) ? CONSOLE_ERR_STOP :
        r.run.reason==CSP_CHECK_CANCELLED ? CONSOLE_ERR_CANCELLED :
        !r.started ? CONSOLE_ERR_CSP_START : CONSOLE_ERR_CSP;
}

static console_error_t Console_MotionResult(motion_result_t result)
{
    switch (result) {
    case MOTION_RESULT_OK: return CONSOLE_OK;
    case MOTION_RESULT_TIMEOUT: return CONSOLE_ERR_TIMEOUT;
    case MOTION_RESULT_DRIVE_FAULT: return CONSOLE_ERR_DRIVE_FAULT;
    case MOTION_RESULT_COMM_ERROR: return CONSOLE_ERR_COMM;
    default: return CONSOLE_ERR_INTERNAL;
    }
}

static console_error_t HandleStatus(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    return Console_Status();
}

static console_error_t HandleLogStart(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    if (!CANopen_SYNC_IsEnabled() || CANopen_SYNC_HasTxFault() || motion_armed ||
        !Console_PowerOff(&axis_x) || !Console_PowerOff(&axis_z) || TimingLog_IsRunning()) {
        Console_Print("DETAIL ERR LOG START | requires idle-drive SYNC diagnostic active, capture stopped\r\n"); return CONSOLE_ERR_GUARD;
    }
    TimingLog_Start(); last_logged_cycle=0U;
    Console_Print("LOG START | diagnostic capture, old records cleared\r\n"); return CONSOLE_OK;
}

static console_error_t HandleLogStop(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    TimingLog_Stop(); Console_Print("LOG STOP | capture stopped\r\n"); return CONSOLE_OK;
}

static console_error_t HandleSyncOff(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    TimingLog_Stop();
    CANopen_SYNC_Stop(); /* Desk scheduler cannot coexist with enabled motion. */
    uint32_t start=HAL_GetTick();
    while (CANopen_SYNC_GetState()->tx_pending && (uint32_t)(HAL_GetTick()-start)<50U) {
        CAN_Driver_ServiceRx(); HAL_Delay(1U);
    }
    bool pending=CANopen_SYNC_GetState()->tx_pending;
    Console_Print(pending?"DETAIL ERR SYNC OFF | pending frame unresolved\r\n":"SYNC OFF | result=0 pending=0\r\n"); return pending ? CONSOLE_ERR_TIMEOUT : CONSOLE_OK;
}

static console_error_t HandleSyncReset(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    bool ok=!CANopen_SYNC_IsEnabled() && !CANopen_SYNC_GetState()->tx_pending &&
        Console_SyncBothOff() && CANopen_SYNC_ResetFault()==HAL_OK;
    Console_Print(ok?"SYNC RESET | result=0\r\n":"DETAIL ERR SYNC RESET | stop, verify both drives disabled and resolve CAN fault first\r\n"); return ok ? CONSOLE_OK : CONSOLE_ERR_GUARD;
}

static console_error_t HandleSyncOn(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    if (strcmp(cmd,"sync on 10")!=0 || motion_armed || CANopen_SYNC_IsEnabled() ||
        CANopen_SYNC_GetState()->tx_pending || CANopen_SYNC_HasTxFault() || verified_pdo_mode!=PDO_MODE_CSP) {
        Console_Print("DETAIL ERR SYNC ON | 10 ms only; requires verified CSP PDO mode, disarmed, no SYNC fault\r\n"); return CONSOLE_ERR_GUARD;
    }
    pdo_mode_diag_t d={0};
    if (!PdoMode_Verify(&axis_x,&axis_z,PDO_MODE_CSP,Console_SessionEpoch,&d)) {
        Console_InvalidatePdoState(); Console_PdoDiagnostic("SYNC VERIFY",false,&d); return CONSOLE_ERR_CONFIG;
    }
    axis_x.tpdo1_valid=axis_x.tpdo2_valid=false;
    axis_z.tpdo1_valid=axis_z.tpdo2_valid=false;
    bool ok=CANopen_SYNC_Start(10U)==HAL_OK;
    Console_Print(ok?"SYNC ON | result=0 period=10 DISABLED-DRIVE DIAGNOSTIC ONLY\r\n":"DETAIL ERR SYNC ON | controller not idle or faulted\r\n"); return ok ? CONSOLE_OK : CONSOLE_ERR_COMM;
}

static console_error_t HandlePdoMode(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    return Console_PdoMode(strcmp(cmd,"pdo mode csp")==0?PDO_MODE_CSP:PDO_MODE_PP);
}

static console_error_t HandleReference(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    const char *axis_name = args->axis_name;
    const long minus = args->minus, plus = args->plus;
    return Console_Reference(Console_Axis(axis_name),minus,plus);
}

static console_error_t HandleNmt(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    const char *axis_name = args->axis_name;
    const char *action = args->action;
    bool pre=strcmp(action,"preop")==0;
    if (!pre && strcmp(action,"start")!=0) { Console_Print("DETAIL ERR NMT action\r\n"); return CONSOLE_ERR_SYNTAX; }
    axis_t *one=Console_Axis(axis_name); bool all=strcmp(axis_name,"all")==0;
    if ((!one && !all) || motion_armed) { Console_Print("DETAIL ERR NMT | disarm first; x/z/all only\r\n"); return CONSOLE_ERR_GUARD; }
    Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
    axis_t *axes[]={&axis_x,&axis_z};
    bool all_ok=true;
    for (unsigned i=0;i<2;i++) if (all || axes[i]==one) {
        axis_t *a=axes[i]; int32_t p=0,v=0; char msg[100];
        bool ok=(!pre || (Console_ReadDrive(a,&p,&v) && Console_PowerOff(a))) &&
            CANopen_NMT_Send(a->node_id,pre?CANOPEN_NMT_PRE_OPERATIONAL:CANOPEN_NMT_START)==HAL_OK;
        if (ok) { uint32_t start=HAL_GetTick();
            do { CAN_Driver_ServiceRx(); if (a->nmt_state==(pre?0x7FU:0x05U) && Console_HbFresh(a)) break; HAL_Delay(1U); }
            while ((uint32_t)(HAL_GetTick()-start)<CONSOLE_NMT_WAIT_MS);
            ok=a->nmt_state==(pre?0x7FU:0x05U) && Console_HbFresh(a); }
        if (!ok) all_ok=false;
        snprintf(msg,sizeof(msg),"NMT | node=%u result=%u state=0x%02X\r\n",a->node_id,ok?0U:1U,a->nmt_state); Console_Print(msg);
    } return all_ok ? CONSOLE_OK : CONSOLE_ERR_COMM;
}

static console_error_t HandleArm(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    bool x=axis_x.bench_window_valid && axis_x.bench_reference_validated && axis_x.nmt_state==0x05U && Console_HbFresh(&axis_x) && Motion_GetAuthState(&axis_x)!=MOTION_AUTH_FAULT;
    bool z=axis_z.bench_window_valid && axis_z.bench_reference_validated && axis_z.nmt_state==0x05U && Console_HbFresh(&axis_z) && Motion_GetAuthState(&axis_z)!=MOTION_AUTH_FAULT;
    if (!x && !z) { Console_Print("DETAIL ERR ARM | no valid operational reference\r\n"); return CONSOLE_ERR_GUARD; }
    motion_armed=true; Console_Print("ARM | armed=1 NO_AUTOMATIC_MOTION\r\n"); return CONSOLE_OK;
}

static console_error_t HandleEnable(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    const char *axis_name = args->axis_name;
    const char *action = args->action;
    axis_t *a=Console_Axis(axis_name); int32_t p=0,v=0; char msg[128];
    motion_result_t result=MOTION_RESULT_COMM_ERROR;
    if (a && strcmp(action,"pp")==0 && motion_armed && Console_HbFresh(a) && Console_ReadDrive(a,&p,&v)) {
        uint8_t t1=0,t2=0;
        if (CANopen_ReadU8(a->node_id,0x1400U,2U,&t1,200U)==HAL_OK &&
            CANopen_ReadU8(a->node_id,0x1401U,2U,&t2,200U)==HAL_OK && t1==255U && t2==255U)
            result=Motion_EnableAxis(a,1,a->drive_submode_0x3202,1000U);
        else Console_Print("DETAIL ERR ENABLE | PP requires asynchronous RPDO1/RPDO2 type 255\r\n");
    }
    else if (a && strcmp(action,"csp")==0) {
        /* No standalone powered CSP state between UART commands. */
        Console_Print("DETAIL ERR ENABLE CSP | standalone enable refused; combined command owns startup\r\n");
    }
    snprintf(msg,sizeof(msg),"ENABLE | axis=%s result=%d mode=%d prepared=%u sw=0x%04X\r\n",axis_name,(int)result,a?a->current_mode:0,a?(unsigned)a->prepared:0U,a?a->statusword:0U); Console_Print(msg); return Console_MotionResult(result);
}

static console_error_t HandleDisarm(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    motion_armed=false; Motion_AuthDisable(&axis_x); Motion_AuthDisable(&axis_z);
    Console_Print("DISARM | software authorization revoked; holding torque not changed\r\n"); return CONSOLE_OK;
}

static console_error_t HandleDisable(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    const char *axis_name = args->axis_name;
    bool all=strcmp(axis_name,"all")==0;
    axis_t *a=all?NULL:Console_Axis(axis_name);
    if (!all && !a) { Console_Print("DETAIL ERR DISABLE axis\r\n"); return CONSOLE_ERR_SYNTAX; }
    /* Disable one axis without silently dropping the other axis' torque. */
    if (all) motion_armed=false;
    axis_t *axes[]={&axis_x,&axis_z};
    bool all_ok=true;
    for (unsigned i=0;i<2;i++) if (all || a==axes[i]) {
        bool ok=Console_Disable(axes[i]); char msg[100];
        if (!ok) all_ok=false;
        snprintf(msg,sizeof(msg),"DISABLE | axis=%c result=%u armed=%u POWER_OFF_NOT_SAFETY_RATED\r\n",i?'Z':'X',ok?0U:1U,(unsigned)motion_armed); Console_Print(msg);
    } return all_ok ? CONSOLE_OK : CONSOLE_ERR_STOP;
}

static console_error_t HandleClear(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    const char *axis_name = args->axis_name;
    axis_t *a=Console_Axis(axis_name); char msg[100];
    motion_result_t r=a?Motion_ClearFault(a):MOTION_RESULT_COMM_ERROR;
    snprintf(msg,sizeof(msg),"CLEAR | axis=%s result=%d\r\n",axis_name,(int)r); Console_Print(msg); return Console_MotionResult(r);
}

static console_error_t HandleCsp(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    uint8_t mask=0; int32_t delta[2]={0};
    if (CspProduction_Parse(cmd,&mask,delta)) return Console_CspRun(mask,delta);
    Console_Print("DETAIL ERR CSP | expected csp x|z|xz signed deltas within lab cap\r\n");
    return CONSOLE_ERR_SYNTAX;
}

/* CSP capability and timing inventory: SDO READS ONLY.  The existing
 * RPDO layout is not sufficient evidence that CSP is safe to enable.
 * Never change a drive object, NMT state, or the motion gate here. */
static console_error_t HandleCspInspect(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    const bool only_x = strcmp(cmd, "csp inspect x") == 0;
    const bool only_z = strcmp(cmd, "csp inspect z") == 0;
    bool all_ok=true;
    for (unsigned axis_index = 0U; axis_index < 2U; ++axis_index)
    {
        if ((axis_index == 0U && only_z) ||
            (axis_index == 1U && only_x)) continue;
        axis_t *axis = axis_index == 0U ? &axis_x : &axis_z;
        const char *label = axis_index == 0U ? "X" : "Z";
        uint32_t supported = 0U, following_window = 0U, sync_us = 0U;
        uint32_t actual = 0U, target = 0U;
        uint8_t period_units = 0U, period_index_raw = 0U;
        uint8_t mode_display_raw = 0U;
        uint16_t sw = 0U;
        const bool ok_modes = CANopen_ReadU32(axis->node_id, 0x6502U, 0U,
                                              &supported, 500U) == HAL_OK;
        const bool ok_units = CANopen_ReadU8(axis->node_id, 0x60C2U, 1U,
                                            &period_units, 500U) == HAL_OK;
        const bool ok_index = CANopen_ReadU8(axis->node_id, 0x60C2U, 2U,
                                            &period_index_raw, 500U) == HAL_OK;
        const bool ok_sync = CANopen_ReadU32(axis->node_id, 0x1006U, 0U, &sync_us, 500U) == HAL_OK;
        const bool ok_follow = CANopen_ReadU32(axis->node_id, 0x6065U, 0U,
                                               &following_window, 500U) == HAL_OK;
        const bool ok_actual = CANopen_ReadU32(axis->node_id, 0x6064U, 0U,
                                               &actual, 500U) == HAL_OK;
        const bool ok_target = CANopen_ReadU32(axis->node_id, 0x607AU, 0U,
                                               &target, 500U) == HAL_OK;
        const bool ok_mode = CANopen_ReadU8(axis->node_id, 0x6061U, 0U,
                                            &mode_display_raw, 500U) == HAL_OK;
        const bool ok_sw = CANopen_ReadStatusword(axis->node_id,
                                                   &sw, 500U) == HAL_OK;
        if (!(ok_modes && ok_units && ok_index && ok_sync && ok_follow &&
              ok_actual && ok_target && ok_mode && ok_sw)) all_ok=false;
        const int8_t exponent = (int8_t)period_index_raw;
        const bool csp_supported = ok_modes && (supported & (1UL << 7)) != 0U;
        const bool period_match = ok_units && ok_index &&
                                 period_units == CSP_CYCLE_PERIOD_MS && exponent == -3;
        char message[448];
        int length = snprintf(message, sizeof(message),
            "CSP INSPECT | axis=%s node=%u modes_ok=%u supported=0x%08lX "
            "csp_bit7=%u period_ok=%u period_units=%u period_exp=%d "
            "expected_ms=%u period_match=%u sync_ok=%u sync_us=%lu follow_ok=%u follow_window=%lu "
            "mode_ok=%u mode=%d sw_ok=%u sw=0x%04X "
            "pos_ok=%u actual=%ld target_ok=%u stored=%ld "
            "nmt=0x%02X NO_WRITE NO_ENABLE NO_MOTION\r\n",
            label, (unsigned)axis->node_id,
            (unsigned)ok_modes, (unsigned long)supported,
            (unsigned)csp_supported, (unsigned)(ok_units && ok_index),
            (unsigned)period_units, (int)exponent,
            (unsigned)CSP_CYCLE_PERIOD_MS, (unsigned)period_match,
            (unsigned)ok_sync,(unsigned long)sync_us, (unsigned)ok_follow, (unsigned long)following_window,
            (unsigned)ok_mode, (int)(int8_t)mode_display_raw,
            (unsigned)ok_sw, (unsigned)sw,
            (unsigned)ok_actual, (long)(int32_t)actual,
            (unsigned)ok_target, (long)(int32_t)target,
            (unsigned)axis->nmt_state);
        if (length > 0)
            HAL_UART_Transmit(&huart3, (uint8_t *)message,
                (uint16_t)((length < (int)sizeof(message)) ? length :
                           (int)sizeof(message) - 1), HAL_MAX_DELAY);
    }
    return all_ok ? CONSOLE_OK : CONSOLE_ERR_READ;
}

/* Read the actual RPDO and TPDO maps rather than trusting default layouts. */
static console_error_t HandlePdoMap(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    const uint8_t node = (cmd[8] == 'x') ? APP_X_NODE_ID : APP_Z_NODE_ID;
    char msg[128];
    bool all_ok=true;
    for (uint8_t kind = 0U; kind < 4U; ++kind)
    {
        const uint16_t comm_index = (kind < 2U) ? (uint16_t)(0x1400U + kind) :
                                    (uint16_t)(0x1800U + (kind - 2U));
        const uint16_t map_index = (kind < 2U) ? (uint16_t)(0x1600U + kind) :
                                   (uint16_t)(0x1A00U + (kind - 2U));
        uint8_t transmission = 0U, count = 0U;
        const bool type_ok = CANopen_ReadU8(node, comm_index, 2U,
                                            &transmission, 500U) == HAL_OK;
        const bool count_ok = CANopen_ReadU8(node, map_index, 0U,
                                             &count, 500U) == HAL_OK;
        if (!type_ok || !count_ok || count>8U) all_ok=false;
        int len = snprintf(msg, sizeof(msg),
            "PDO MAP | node=%u comm=0x%04X type=%s%u map=0x%04X entries=%s%u NO_WRITE\r\n",
            (unsigned)node, (unsigned)comm_index, type_ok ? "" : "ERR:",
            (unsigned)transmission, (unsigned)map_index,
            count_ok ? "" : "ERR:", (unsigned)count);
        if (len > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg)-1), HAL_MAX_DELAY);
        if (count_ok && count <= 8U)
        {
            for (uint8_t sub = 1U; sub <= count; ++sub)
            {
                uint32_t entry = 0U;
                const bool entry_ok = CANopen_ReadU32(node, map_index, sub,
                                                       &entry, 500U) == HAL_OK;
                len = snprintf(msg, sizeof(msg),
                    "PDO ENTRY | node=%u map=0x%04X sub=%u ok=%u raw=0x%08lX NO_WRITE\r\n",
                    (unsigned)node, (unsigned)map_index, (unsigned)sub,
                    (unsigned)entry_ok, (unsigned long)entry);
                if (len > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                    (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg)-1), HAL_MAX_DELAY);
                if (!entry_ok) { all_ok=false; break; }
            }
        }
    }
    return all_ok ? CONSOLE_OK : CONSOLE_ERR_READ;
}

static console_error_t HandleTxDiag(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    can_driver_tx_diag_t diag = {0};
    char msg[240];

    if (CAN_Driver_GetLastTxFailure(&diag))
    {
        snprintf(
            msg,
            sizeof(msg),
            "CAN TX FAIL | t=%lu id=0x%03lX "
            "dlc=%lu free_mb=%lu herr=0x%08lX "
            "state=%lu policy_ok=%lu hal=%lu count=%lu\r\n",
            (unsigned long)diag.timestamp,
            (unsigned long)diag.cob_id,
            (unsigned long)diag.dlc,
            (unsigned long)diag.free_mb,
            (unsigned long)diag.herr,
            (unsigned long)diag.can_state,
            (unsigned long)diag.policy_ok,
            (unsigned long)diag.hal_status,
            (unsigned long)diag.failure_count
        );
    }
    else
    {
        snprintf(
            msg,
            sizeof(msg),
            "CAN TX DIAG | NO FAILURE RECORDED\r\n"
        );
    }

    HAL_UART_Transmit(
        &huart3,
        (uint8_t *)msg,
        (uint16_t)strlen(msg),
        100U
    );

    return CONSOLE_OK;
}

static console_error_t HandleScalingX(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    return Console_PrintScaling(axis_x.node_id);
}

static console_error_t HandleScalingZ(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    return Console_PrintScaling(axis_z.node_id);
}

static console_error_t HandleXStopFeedback(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    /* READ ONLY. Does not send Halt, Quick Stop, or an enable command. */
    motion_x_stop_report_t sample;
    bool ok = Motion_XReadStopFeedback(&sample);
    char msg[230];
    int len = snprintf(msg, sizeof(msg),
        "X STOP FEEDBACK | reads=%u sw=%04X vel=%ld pos1=%ld "
        "pos2=%ld vel_zero=%u stable=%u bit10=%u "
        "STOP_VERIFIED=0 NO_WRITE NO_MOTION\r\n",
        (unsigned)ok, (unsigned)sample.statusword,
        (long)sample.velocity, (long)sample.position_first,
        (long)sample.position_second,
        (unsigned)sample.velocity_near_zero,
        (unsigned)sample.position_stable,
        (unsigned)sample.status_bit10);
    HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                      (uint16_t)len, HAL_MAX_DELAY);
    return ok ? CONSOLE_OK : CONSOLE_ERR_READ;
}

static console_error_t HandleHalt(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    axis_t *axis =
        (strcmp(cmd, "halt x") == 0)
        ? &axis_x : &axis_z;

    /* Stop requests do not require arming. Motion_HaltAxis checks feedback. */
    motion_result_t result = Motion_HaltAxis(axis);

    char msg[100];
    int len = snprintf(
        msg,
        sizeof(msg),
        "HALT | Node=%u | result=%d\r\n",
        axis->node_id,
        (int)result
    );

    HAL_UART_Transmit(
        &huart3,
        (uint8_t *)msg,
        len,
        HAL_MAX_DELAY
    );
    {
        motion_x_stop_report_t stop = axis==&axis_x?Motion_GetLastXStopReport():Motion_GetLastZStopReport();
        char detail[180];
        int n = snprintf(detail, sizeof(detail),
            "%c STOP RESULT | halt=%u quick_stop=%u quick_tx=%u "
            "verified=%u feedback=%u NO_ESTOP_CLAIM\r\n",
            axis==&axis_x?'X':'Z', (unsigned)stop.halt_attempted,
            (unsigned)stop.quick_stop_attempted,
            (unsigned)stop.quick_stop_tx_ok,
            (unsigned)stop.stop_verified,
            (unsigned)stop.feedback_ok);
        HAL_UART_Transmit(&huart3, (uint8_t *)detail,
                          (uint16_t)n, HAL_MAX_DELAY);
    }
    return Console_MotionResult(result);
}

static console_error_t HandleHaltTest(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    long d = 0L, wait = 0L;
    char extra = '\0';
    if (sscanf(cmd, "halttest x %ld %ld %c", &d, &wait, &extra) != 2 ||
        d == 0L || d < -(long)MOTION_LAB_MAX_DELTA ||
        d > (long)MOTION_LAB_MAX_DELTA || wait < 20L || wait > 500L)
    {
        const char *msg = "HALTTEST REJECTED | syntax: halttest x <delta> <20..500ms> NO_MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
        return CONSOLE_ERR_SYNTAX;
    }
    uint32_t raw_pos = 0U;
    int32_t target = 0;
    if (!Motion_IsPermitted(&axis_x) ||
        Motion_GetAuthState(&axis_x) != MOTION_AUTH_READY ||
        !axis_x.bench_reference_validated ||
        axis_x.cia402_state != CIA402_STATE_OPERATION_ENABLED ||
        CANopen_ReadU32(axis_x.node_id, 0x6064U, 0U,
                        &raw_pos, 200U) != HAL_OK ||
        !Motion_CalculateBoundedTarget((int32_t)raw_pos, (int32_t)d, &target) ||
        !Motion_XBenchWindowContains((int32_t)raw_pos) ||
        !Motion_XBenchWindowContains(target) ||
        !Motion_TargetWithinDriveLimits(axis_x.node_id, target))
    {
        const char *msg = "HALTTEST REJECTED | X guards/reference/limits NO_MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
        return CONSOLE_ERR_GUARD;
    }
    motion_halt_test_report_t r;
    axis_x.safety_gate_ok = true;
    motion_result_t outcome = Motion_HaltTestX(target,
        MOTION_LAB_MAX_VELOCITY, (uint32_t)wait, &r);
    axis_x.safety_gate_ok = false;
    char msg[210];
    int n = snprintf(msg, sizeof(msg),
        "HALTTEST X | result=%d stage=%u start=%ld target=%ld stop=%ld "
        "halt=%u verified=%u request_ms=%lu done_ms=%lu STOP_NOT_SAFETY_RATED\r\n",
        (int)outcome, (unsigned)r.stage, (long)r.start_position,
        (long)r.target_position, (long)r.stop_position,
        (unsigned)r.halt_sent, (unsigned)r.stop_verified,
        (unsigned long)(r.halt_request_ms-r.start_ms),
        (unsigned long)(r.stop_done_ms-r.start_ms));
    if (n > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
        (uint16_t)((n < (int)sizeof(msg)) ? n : (int)sizeof(msg)-1), HAL_MAX_DELAY);
    return Console_MotionResult(outcome);
}

static console_error_t HandleMoveXZ(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    long dx = 0L, dz = 0L;
    char extra = '\0';
    if (sscanf(cmd, "move xz %ld %ld %c", &dx, &dz, &extra) != 2 ||
        dx == 0L || dz == 0L ||
        dx < -(long)MOTION_LAB_MAX_DELTA ||
        dx > (long)MOTION_LAB_MAX_DELTA ||
        dz < -(long)MOTION_LAB_MAX_DELTA ||
        dz > (long)MOTION_LAB_MAX_DELTA)
    {
        const char *msg =
            "XZ PREFLIGHT REJECTED | syntax: move xz <dx> <dz>, bounded nonzero deltas; NO_WRITE NO_MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                          (uint16_t)strlen(msg), HAL_MAX_DELAY);
        return CONSOLE_ERR_SYNTAX;
    }
    axis_t *axes[2] = {&axis_x, &axis_z};
    long deltas[2] = {dx, dz};
    for (unsigned i = 0U; i < 2U; i++)
    {
        axis_t *a = axes[i];
        uint32_t pos = 0U, stored = 0U, min_raw = 0U, max_raw = 0U;
        uint16_t sw = 0U;
        int32_t requested = 0;
        bool feedback = CANopen_ReadStatusword(a->node_id, &sw, 500U) == HAL_OK &&
            CANopen_ReadU32(a->node_id, 0x6064U, 0U, &pos, 500U) == HAL_OK &&
            CANopen_ReadU32(a->node_id, 0x607AU, 0U, &stored, 500U) == HAL_OK &&
            CANopen_ReadU32(a->node_id, 0x607DU, 1U, &min_raw, 500U) == HAL_OK &&
            CANopen_ReadU32(a->node_id, 0x607DU, 2U, &max_raw, 500U) == HAL_OK;
        bool target_ok = feedback && Motion_CalculateBoundedTarget(
            (int32_t)pos, (int32_t)deltas[i], &requested);
        bool window = target_ok && Motion_BenchWindowContains(a, (int32_t)pos) &&
            Motion_BenchWindowContains(a, requested);
        bool drive_limits = target_ok &&
            ((int32_t)min_raw < (int32_t)max_raw) &&
            (int32_t)pos >= (int32_t)min_raw &&
            (int32_t)pos <= (int32_t)max_raw &&
            requested >= (int32_t)min_raw &&
            requested <= (int32_t)max_raw;
        bool reference = a->bench_reference_validated;
        char msg[280];
        int n = snprintf(msg, sizeof(msg),
            "XZ PREFLIGHT | axis=%c reads=%u sw=0x%04X actual=%ld "
            "stored=%ld requested=%ld ref=%u window=%u drive_limits=%u "
            "limits=[%ld,%ld] ACTUATION=%u PRECHECK_ONLY\r\n",
            (i == 0U) ? 'X' : 'Z', (unsigned)feedback,
            (unsigned)sw, (long)(int32_t)pos, (long)(int32_t)stored,
            (long)requested, (unsigned)reference, (unsigned)window,
            (unsigned)drive_limits, (long)(int32_t)min_raw,
            (long)(int32_t)max_raw, (unsigned)Motion_IsPermitted(a));
        if (n > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((n < (int)sizeof(msg)) ? n : (int)sizeof(msg)-1),
            HAL_MAX_DELAY);
    }
    motion_xz_report_t r;
    motion_result_t outcome = Motion_ProfilePositionXZ((int32_t)dx, (int32_t)dz,
        MOTION_LAB_MAX_VELOCITY, PP_MOVE_TIMEOUT_FLOOR_MS, &r);
    char result_msg[280];
    int n = snprintf(result_msg, sizeof(result_msg),
        "XZ EXPERIMENT | result=%d stage=%u HAL=%d X=%ld/%ld Z=%ld/%ld "
        "samples=%u,%u halt_req=%u,%u stop_verified=%u,%u STOP_NOT_SAFETY_RATED\r\n",
        (int)outcome, (unsigned)r.stage, (int)r.hal_status,
        (long)r.x_position, (long)r.x_target,
        (long)r.z_position, (long)r.z_target,
        (unsigned)r.x_samples_ok, (unsigned)r.z_samples_ok,
        (unsigned)r.x_halt_requested, (unsigned)r.z_halt_requested,
        (unsigned)r.x_stop_observed, (unsigned)r.z_stop_observed);
    if (n > 0) HAL_UART_Transmit(&huart3, (uint8_t *)result_msg,
        (uint16_t)((n < (int)sizeof(result_msg)) ? n : (int)sizeof(result_msg)-1), HAL_MAX_DELAY);
    return Console_MotionResult(outcome);
}

/* Bench-only bounded relative move (motion is explicitly gated). */
static console_error_t HandleMoveAxis(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    axis_t *axis = (cmd[5] == 'x') ? &axis_x : &axis_z;
    char *endptr = NULL;
    long parsed_delta = strtol(cmd + 7, &endptr, 10);
    uint32_t position_raw = 0U;
    int32_t current_position = 0;
    int32_t target_position = 0;
    char msg[240];
    motion_result_t result;

    if ((endptr == cmd + 7) || (*endptr != '\0') ||
        (parsed_delta == 0L) ||
        (parsed_delta < -(long)MOTION_LAB_MAX_DELTA) ||
        (parsed_delta > (long)MOTION_LAB_MAX_DELTA))
    {
        int len = snprintf(msg, sizeof(msg),
            "MOVE REJECTED | Delta must be nonzero and within +/-%ld drive units\r\n",
            (long)MOTION_LAB_MAX_DELTA);
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, HAL_MAX_DELAY);
        return CONSOLE_ERR_SYNTAX;
    }
    /* Do not read position or issue a movement command when unauthorized. */
    if (!Motion_IsPermitted(axis) ||
        Motion_GetAuthState(axis) != MOTION_AUTH_READY ||
        axis->cia402_state != CIA402_STATE_OPERATION_ENABLED ||
        !axis->bench_reference_validated)
    {
        const char *error =
            "MOVE REJECTED | Not armed/READY/reference-approved; NO MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)error, strlen(error), HAL_MAX_DELAY);
        return CONSOLE_ERR_GUARD;
    }
    if (CANopen_ReadU32(axis->node_id, 0x6064U, 0x00U,
            &position_raw, 500U) != HAL_OK)
    {
        const char *error = "MOVE REJECTED | 0x6064 unreadable; NO MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)error, strlen(error), HAL_MAX_DELAY);
        return CONSOLE_ERR_READ;
    }
    current_position = (int32_t)position_raw;
    if (!Motion_CalculateBoundedTarget(current_position,
            (int32_t)parsed_delta, &target_position) ||
        !Motion_TargetWithinDriveLimits(axis->node_id, target_position) ||
        (!Motion_BenchWindowContains(axis, current_position) ||
         !Motion_BenchWindowContains(axis, target_position)))
    {
        const char *error = "MOVE REJECTED | Out of bounds; NO MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)error, strlen(error), HAL_MAX_DELAY);
        return CONSOLE_ERR_GUARD;
    }
    /* Open permission only for this checked, synchronous call. */
    axis->safety_gate_ok = true;
    uint32_t move_start_ms = HAL_GetTick();
    /* Timeout from distance (same formula as move xz): |d|/v + 2 s, floor 5 s. */
    uint32_t move_abs = (uint32_t)(parsed_delta < 0L ? -parsed_delta : parsed_delta);
    uint32_t move_timeout_ms = (move_abs * 1000U + MOTION_LAB_MAX_VELOCITY - 1U) /
                               MOTION_LAB_MAX_VELOCITY + PP_MOVE_TIMEOUT_MARGIN_MS;
    if (move_timeout_ms < PP_MOVE_TIMEOUT_FLOOR_MS) move_timeout_ms = PP_MOVE_TIMEOUT_FLOOR_MS;
    result = Motion_ProfilePosition(axis, target_position,
                                    MOTION_LAB_MAX_VELOCITY, move_timeout_ms);
    axis->safety_gate_ok = false;
    if (result != MOTION_RESULT_OK)
        Motion_AuthFault(axis);
    motion_profile_diagnostic_t diag = Motion_GetLastProfileDiagnostic();
    int len = snprintf(msg, sizeof(msg),
        "MOVE X/Z | node=%u start=%ld delta=%ld target=%ld vel=%u result=%d stage=%u hal=%d err=%ld actual_vel=%ld samples=%u duration_ms=%lu\r\n",
        (unsigned int)axis->node_id, (long)current_position,
        parsed_delta, (long)target_position,
        (unsigned int)MOTION_LAB_MAX_VELOCITY, (int)result,
        (unsigned int)diag.stage, (int)diag.hal_status,
        (long)diag.position_error, (long)diag.velocity,
        (unsigned int)diag.samples_ok, (unsigned long)(HAL_GetTick()-move_start_ms));
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, HAL_MAX_DELAY);
    return Console_MotionResult(result);
}

static console_error_t HandleLogDump(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    return TimingLog_DumpUART();
}

static console_error_t HandleLogClear(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    TimingLog_Clear(); last_logged_cycle = 0U; return CONSOLE_OK;
}

static console_error_t HandleHelp(const char *cmd, const console_command_args_t *args)
{
    (void)cmd; (void)args;
    Console_Print("HELP | existing supervised bench commands\r\n");
    for (size_t i = 0; i < CONSOLE_COMMAND_COUNT; ++i) {
        Console_Print(console_command_table[i].name);
        Console_Print(" | ");
        Console_Print(console_command_table[i].help);
        Console_Print("\r\n");
    }
    return CONSOLE_OK;
}

void Console_HandleCommand(const char *cmd)
{
    console_command_args_t args = {0};
    console_error_t result;
    const char *key = "command";
    CAN_Driver_ServiceRx();
    const console_command_entry_t *entry = ConsoleRegistry_Find(cmd, true, &args);
    if (entry) {
        key=entry->key;
        result=entry->handler(cmd, &args);
    } else if ((CANopen_SYNC_IsEnabled() || CANopen_SYNC_GetState()->tx_pending) &&
               !ConsoleRegistry_AllowedDuringSync(cmd)) {
        /* Preserve the original diagnostic SYNC gate. */
        Console_Print("DETAIL ERR COMMAND | SYNC diagnostic active; stop SYNC before configuration or motion\r\n");
        result=CONSOLE_ERR_SYNC_ACTIVE;
    } else {
        entry=ConsoleRegistry_Find(cmd, false, &args);
        if (entry) {
            key=entry->key;
            result=entry->handler(cmd, &args);
        } else {
            Console_Print("DETAIL ERR UNKNOWN COMMAND\r\n");
            result=CONSOLE_ERR_UNKNOWN;
        }
    }
    Console_Reply(key,result);
}
/* Shared thread-context drain. The SDO response ring remains separate. */
void CAN_Driver_ServiceRx(void)
{
    can_driver_rx_frame_t f; unsigned budget=CAN_DRIVER_RX_RING_SIZE;
    CANopen_SYNC_CheckTimeout();
    static uint32_t last_drops;
    static bool sync_fault_reported;
    uint32_t drops=CAN_Driver_GetRxDroppedCount();
    if (drops!=last_drops) {
        last_drops=drops; motion_armed=false; ++boot_epoch;
        CANopen_SYNC_Stop(); Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
        axis_x.bench_window_valid=false; axis_z.bench_window_valid=false;
        axis_x.bench_reference_validated=false; axis_z.bench_reference_validated=false;
        Motion_AuthFault(&axis_x); Motion_AuthFault(&axis_z);
        if (!csp_active_mask) Console_Print("EVT ERR RX DROP | DISARMED REFS INVALID; STOP NOT VERIFIED\r\n");
    }
    while (budget-- && CAN_Driver_PopRxTimestamped(&f)) {
        if (f.header.IDE==CAN_ID_STD && f.header.RTR==CAN_RTR_DATA && f.header.DLC==1U &&
            (f.header.StdId==APP_HEARTBEAT_COB_ID(APP_X_NODE_ID) || f.header.StdId==APP_HEARTBEAT_COB_ID(APP_Z_NODE_ID))) {
            unsigned i=f.header.StdId==APP_HEARTBEAT_COB_ID(APP_X_NODE_ID)?0U:1U; axis_t *a=i?&axis_z:&axis_x;
            a->heartbeat_last_seen_ms=f.rx_tick_ms; a->nmt_state=f.data[0];
            if (f.data[0]!=0x05U) Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
            if (f.data[0]==0U) {
                ++boot_count[i]; ++boot_epoch; motion_armed=false;
                CANopen_SYNC_Stop(); Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
                a->homed=false; a->bench_reference_validated=false; a->bench_window_valid=false;
                a->current_mode=0; a->statusword=0; a->cia402_state=CIA402_STATE_UNKNOWN;
                a->latest_tpdo_ms=0; a->tpdo1_last_seen_ms=0; a->tpdo2_last_seen_ms=0;
                a->tpdo1_rx_dwt=0; a->tpdo2_rx_dwt=0; a->tpdo1_valid=a->tpdo2_valid=false;
                Motion_AuthDisable(&axis_x); Motion_AuthDisable(&axis_z);
                if (!csp_active_mask) Console_Print(i?"EVT BOOT-UP Z | DISARMED REF_INVALID\r\n":"EVT BOOT-UP X | DISARMED REF_INVALID\r\n");
            }
        }
        CANopen_UpdateAxisFromTPDO1(&axis_x,&f.header,f.data,f.dwt_timestamp,f.rx_tick_ms);
        CANopen_UpdateAxisFromTPDO1(&axis_z,&f.header,f.data,f.dwt_timestamp,f.rx_tick_ms);
        CANopen_UpdateAxisFromTPDO2(&axis_x,&f.header,f.data,f.dwt_timestamp,f.rx_tick_ms);
        CANopen_UpdateAxisFromTPDO2(&axis_z,&f.header,f.data,f.dwt_timestamp,f.rx_tick_ms);
    }
    if (CANopen_SYNC_IsEnabled() && (!Console_HbFresh(&axis_x) || !Console_HbFresh(&axis_z) ||
        axis_x.nmt_state!=0x05U || axis_z.nmt_state!=0x05U ||
        (csp_active_mask ? !CspProduction_Healthy(csp_active_mask,CONSOLE_HEARTBEAT_TIMEOUT_MS,true) :
          (!Console_PowerOff(&axis_x) || !Console_PowerOff(&axis_z) || motion_armed)))) {
        CANopen_SYNC_Stop(); Console_InvalidatePdoState();
        Motion_AuthFault(&axis_x); Motion_AuthFault(&axis_z);
        if (!csp_active_mask) Console_Print("EVT ERR SYNC DIAGNOSTIC | state changed; scheduler stopped; STOP NOT VERIFIED\r\n");
    }
    if (CANopen_SYNC_HasTxFault() && !sync_fault_reported) {
        sync_fault_reported=true; Console_InvalidatePdoState();
        if (!csp_active_mask) Console_Print("EVT ERR SYNC FAULT | disarmed; inspect CAN and pending mailbox\r\n");
    } else if (!CANopen_SYNC_HasTxFault()) sync_fault_reported=false;
    if (verified_pdo_mode==PDO_MODE_CSP &&
        (!Console_HbFresh(&axis_x) || !Console_HbFresh(&axis_z)))
        Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
    if (motion_armed) {
        axis_t *axes[]={&axis_x,&axis_z};
        for (unsigned i=0;i<2;i++) {
            axis_t *a=axes[i];
            if (a->bench_window_valid && (!Console_HbFresh(a) || a->nmt_state!=0x05U ||
                a->cia402_state==CIA402_STATE_FAULT || a->cia402_state==CIA402_STATE_FAULT_REACTION_ACTIVE)) {
                motion_armed=false; ++boot_epoch;
                a->bench_window_valid=false; a->bench_reference_validated=false;
                Motion_AuthFault(a); Motion_AuthDisable(axes[1U-i]);
                if (!csp_active_mask) Console_Print("EVT ERR LINK/DRIVE | DISARMED; STOP NOT VERIFIED\r\n");
                break;
            }
        }
    }
}
void Stage2b_HandleFailure(void)
{
    static bool failure_handled = false;

    if (sync_group.state != SYNC_GROUP_STATE_ABORTED)
    {
        failure_handled = false;
        return;
    }

    if (failure_handled)
    {
        return;
    }
    /*
     * Immediately stop generation of further cyclic traffic.
     */
    CANopen_SYNC_Stop();
    /*
     * Freeze timing capture at the point of failure.
     */
    TimingLog_Stop();

    Motion_AuthFault(&axis_x);
    Motion_AuthFault(&axis_z);

    motion_armed = false;
    failure_handled = true;

}
console_error_t TimingLog_DumpUART(void)
{
    if (TimingLog_IsRunning())
    {
        return CONSOLE_ERR_BUSY;
    }

    bool all_ok=true;
    uint32_t count = TimingLog_GetCount();

    char msg[220];
    int len = snprintf(
        msg,
        sizeof(msg),
        "LOG_BEGIN,count=%lu\r\n"
        "cycle,sync_req,sync_tx,x1_rx,x2_rx,x1_pos,x2_pos,flags,target_valid_mask,x_target,z_target\r\n",
        (unsigned long)count
    );

    HAL_UART_Transmit(
        &huart3,
        (uint8_t *)msg,
        len,
        HAL_MAX_DELAY
    );

    for (uint32_t i = 0U; i < count; i++)
    {
        const timing_log_entry_t *entry =
            TimingLog_GetEntry(i);

        if (entry == NULL)
        {
            all_ok=false;
            continue;
        }

        len = snprintf(
            msg,
            sizeof(msg),
            "%lu,%lu,%lu,%lu,%lu,%ld,%ld,%u,%u,%ld,%ld\r\n",
            (unsigned long)entry->cycle,
            (unsigned long)entry->sync_request_dwt,
            (unsigned long)entry->sync_tx_complete_dwt,
            (unsigned long)entry->x1_tpdo2_rx_dwt,
            (unsigned long)entry->x2_tpdo2_rx_dwt,
            (long)entry->x1_position,
            (long)entry->x2_position,
            (unsigned)entry->flags,
            (unsigned)entry->target_valid_mask,
            (long)entry->x_target,
            (long)entry->z_target
        );

        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)msg,
            len,
            HAL_MAX_DELAY
        );
        /* A 1 ms log (1,500-2,000 rows) takes 10+ s at 115200 baud. Drain the
         * CAN RX ring between rows so heartbeats/EMCY cannot overflow it while
         * the console is busy printing (W16 RX DROP after `log dump`). */
        CAN_Driver_ServiceRx();
    }

    char end_msg[] = "LOG_END\r\n";

    HAL_UART_Transmit(
        &huart3,
        (uint8_t *)end_msg,
        strlen(end_msg),
        HAL_MAX_DELAY
    );
    return all_ok ? CONSOLE_OK : CONSOLE_ERR_READ;
}
