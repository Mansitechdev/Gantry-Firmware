#include "pdo_mode.h"
#include "csp_config.h"
#include "can_driver.h"
#include "canopen_sdo.h"
#include "canopen_nmt.h"
#include "canopen_sync.h"
#include "motion_control.h"
#include <stddef.h>

#define PDO_TIMEOUT_MS 300U
/* Drives send heartbeats every 10 s (0x1017 = 10000) and nmt_state is only
 * updated from heartbeats, so freshness and NMT-transition waits must cover
 * more than one heartbeat period. */
#define HB_FRESH_MS 25000U
#define NMT_TIMEOUT_MS 25000U
static const uint16_t comm[4] = {0x1400U,0x1401U,0x1800U,0x1801U};
static const uint16_t map[4] = {0x1600U,0x1601U,0x1A00U,0x1A01U};
static const uint8_t map_count[4] = {3U,2U,2U,1U};
static const uint32_t mapping[4][3] = {
    {0x60400010U,0x60600008U,0x32020020U},
    {0x607A0020U,0x60810020U,0U},
    {0x60410010U,0x60610008U,0U},
    {0x60640020U,0U,0U}
};
typedef struct { uint32_t initial_epoch; uint32_t (*epoch)(void); pdo_mode_diag_t *d; } transaction_t;
static bool set_diag(transaction_t *t, const axis_t *a, uint16_t index, uint8_t sub,
                     uint32_t expected, uint32_t observed)
{
    t->d->node=a ? a->node_id : 0U; t->d->index=index; t->d->subindex=sub;
    t->d->expected=expected; t->d->observed=observed; return false;
}
static bool context_ok(const transaction_t *t, const axis_t *a)
{
    return t->epoch()==t->initial_epoch && !Motion_IsSystemArmed() &&
        !CANopen_SYNC_IsEnabled() && !CANopen_SYNC_GetState()->tx_pending &&
        Motion_GetAuthState(a)==MOTION_AUTH_DISABLED && !a->safety_gate_ok &&
        (a->nmt_state==0x05U || a->nmt_state==0x7FU) && a->heartbeat_last_seen_ms!=0U &&
        (uint32_t)(HAL_GetTick()-a->heartbeat_last_seen_ms)<=HB_FRESH_MS;
}
static bool disabled(transaction_t *t, axis_t *a)
{
    uint16_t sw=0U; uint32_t vel=0U;
    CAN_Driver_ServiceRx();
    if (!context_ok(t,a) || CANopen_ReadStatusword(a->node_id,&sw,PDO_TIMEOUT_MS)!=HAL_OK ||
        CANopen_ReadU32(a->node_id,0x606CU,0U,&vel,PDO_TIMEOUT_MS)!=HAL_OK ||
        !context_ok(t,a)) return set_diag(t,a,0x6041U,0U,0U,UINT32_MAX);
    a->statusword=sw; a->cia402_state=CIA402_DecodeState(sw);
    if ((sw&0x0010U)!=0U || (a->cia402_state!=CIA402_STATE_SWITCH_ON_DISABLED &&
        a->cia402_state!=CIA402_STATE_READY_TO_SWITCH_ON))
        return set_diag(t,a,0x6041U,0U,0U,sw);
    if ((int32_t)vel < -1 || (int32_t)vel > 1)
        return set_diag(t,a,0x606CU,0U,0U,vel);
    return true;
}
static bool read8_eq(transaction_t *t, axis_t *a, uint16_t idx, uint8_t sub, uint8_t want)
{
    uint8_t v=0U;
    if (!context_ok(t,a) || CANopen_ReadU8(a->node_id,idx,sub,&v,PDO_TIMEOUT_MS)!=HAL_OK ||
        !context_ok(t,a)) return set_diag(t,a,idx,sub,want,UINT32_MAX);
    return v==want || set_diag(t,a,idx,sub,want,v);
}
static bool read32_eq(transaction_t *t, axis_t *a, uint16_t idx, uint8_t sub, uint32_t want)
{
    uint32_t v=0U;
    if (!context_ok(t,a) || CANopen_ReadU32(a->node_id,idx,sub,&v,PDO_TIMEOUT_MS)!=HAL_OK ||
        !context_ok(t,a)) return set_diag(t,a,idx,sub,want,UINT32_MAX);
    return v==want || set_diag(t,a,idx,sub,want,v);
}
static bool csp_prerequisites(transaction_t *t, axis_t *a,
                              bool allow_period_update)
{
    uint32_t supported=0U,sync_us=0U;
    if (!context_ok(t,a) || CANopen_ReadU32(a->node_id,0x6502U,0U,&supported,PDO_TIMEOUT_MS)!=HAL_OK ||
        (supported & (1UL<<7))==0U || !context_ok(t,a))
        return set_diag(t,a,0x6502U,0U,1UL<<7,supported);
    /* Final verification requires the selected compile-time period.
     * Retain the validated baseline configuration transition. */
    uint8_t units = 0U;

    if (!context_ok(t,a) ||
        CANopen_ReadU8(a->node_id,0x60C2U,1U,
                       &units,PDO_TIMEOUT_MS)!=HAL_OK ||
        !context_ok(t,a))
        return set_diag(t,a,0x60C2U,1U,CSP_CYCLE_PERIOD_MS,UINT32_MAX);

    if (units != CSP_CYCLE_PERIOD_MS &&
        !(allow_period_update &&
          CSP_CYCLE_PERIOD_MS == CSP_BASELINE_PERIOD_MS &&
          units == 1U))
        return set_diag(t,a,0x60C2U,1U,CSP_CYCLE_PERIOD_MS,units);

    if (!read8_eq(t,a,0x60C2U,2U,0xFDU))
        return false;
    if (CANopen_ReadU32(a->node_id,0x1006U,0U,&sync_us,PDO_TIMEOUT_MS)!=HAL_OK ||
        !context_ok(t,a) || (sync_us!=0U && sync_us!=CSP_CYCLE_PERIOD_US))
        return set_diag(t,a,0x1006U,0U,CSP_CYCLE_PERIOD_US,sync_us);
    const uint16_t ids[4]={a->rpdo1_cob_id,a->rpdo2_cob_id,a->tpdo1_cob_id,a->tpdo2_cob_id};
    for (unsigned i=0;i<4;i++) {
        uint32_t cob=0U;
        if (CANopen_ReadU32(a->node_id,comm[i],1U,&cob,PDO_TIMEOUT_MS)!=HAL_OK ||
            !context_ok(t,a) || (cob & 0xBFFFFFFFUL)!=(uint32_t)ids[i])
            return set_diag(t,a,comm[i],1U,ids[i],cob);
        if (!read8_eq(t,a,map[i],0U,map_count[i])) return false;
        for (uint8_t j=0;j<map_count[i];j++)
            if (!read32_eq(t,a,map[i],(uint8_t)(j+1U),mapping[i][j])) return false;
    }
    return true;
}
static bool configure_csp_period(transaction_t *t, axis_t *a)
{
    uint8_t units = 0U;

    if (!disabled(t,a))
        return false;

    if (a->nmt_state != 0x7FU)
        return set_diag(t,a,0U,0U,0x7FU,a->nmt_state);

    if (!read8_eq(t,a,0x60C2U,2U,0xFDU))
        return false;

    if (!context_ok(t,a) ||
        CANopen_ReadU8(a->node_id,0x60C2U,1U,
                       &units,PDO_TIMEOUT_MS)!=HAL_OK ||
        !context_ok(t,a))
        return set_diag(t,a,0x60C2U,1U,CSP_CYCLE_PERIOD_MS,UINT32_MAX);

    /* Already configured for the selected period: no write. */
    if (units == CSP_CYCLE_PERIOD_MS)
        return true;

    /* Experimental periods require an approved configuration.
     * Preserve the validated baseline write transaction. */
    if (CSP_CYCLE_PERIOD_MS != CSP_BASELINE_PERIOD_MS)
        return set_diag(t,a,0x60C2U,1U,
                        CSP_CYCLE_PERIOD_MS,units);

    /* Reject unexpected interpolation configurations. */
    if (units != 1U && units != 10U)
        return set_diag(t,a,0x60C2U,1U,10U,units);



    /* Only the observed 1 ms -> 10 ms transition is permitted.
     * The exponent is already -3 and is verified, not rewritten. */
    if (!disabled(t,a)) return false;
    if (a->nmt_state != 0x7FU)
        return set_diag(t,a,0U,0U,0x7FU,a->nmt_state);
    t->d->may_have_changed=true;
    a->config_write_active=true;
    HAL_StatusTypeDef sent=CANopen_SDO_Write8Confirmed(
        a->node_id,0x60C2U,1U,10U,PDO_TIMEOUT_MS);
    a->config_write_active=false;
    if (sent!=HAL_OK || !context_ok(t,a) || a->nmt_state!=0x7FU)
        return set_diag(t,a,0x60C2U,1U,10U,UINT32_MAX);
    return read8_eq(t,a,0x60C2U,1U,10U) &&
           read8_eq(t,a,0x60C2U,2U,0xFDU);
}
static bool transition(transaction_t *t, axis_t *a, uint8_t target)
{
    if (!disabled(t,a)) return false;
    if (a->nmt_state==target) return true;
    t->d->may_have_changed=true;
    if (CANopen_NMT_Send(a->node_id,target==0x7FU ? CANOPEN_NMT_PRE_OPERATIONAL : CANOPEN_NMT_START)!=HAL_OK)
        return set_diag(t,a,0U,0U,target,a->nmt_state);
    uint32_t start=HAL_GetTick();
    do {
        CAN_Driver_ServiceRx();
        if (t->epoch()!=t->initial_epoch || Motion_IsSystemArmed() ||
            Motion_GetAuthState(a)!=MOTION_AUTH_DISABLED) break;
        if (a->nmt_state==target && context_ok(t,a)) return disabled(t,a);
        HAL_Delay(1U);
    } while ((uint32_t)(HAL_GetTick()-start)<NMT_TIMEOUT_MS);
    return set_diag(t,a,0U,0U,target,a->nmt_state);
}
static bool verify_types(transaction_t *t, axis_t *a, pdo_mode_t mode)
{
    if (!disabled(t,a)) return false;
    if (a->nmt_state!=0x05U) return set_diag(t,a,0U,0U,0x05U,a->nmt_state);
    for (unsigned i=0;i<4;i++) {
        uint8_t type=(i==0U || mode==PDO_MODE_PP) ? 255U : 1U;
        if (!read8_eq(t,a,comm[i],2U,type)) return false;
    }
    return true;
}
static bool valid_args(axis_t *x, axis_t *z, pdo_mode_t mode,
                       uint32_t (*epoch)(void), pdo_mode_diag_t *d)
{
    if (d==NULL) return false;
    *d=(pdo_mode_diag_t){0};
    return x!=NULL && z!=NULL && x!=z && x->node_id==1U && z->node_id==3U && epoch!=NULL &&
        (mode==PDO_MODE_PP || mode==PDO_MODE_CSP);
}
bool PdoMode_Verify(axis_t *x, axis_t *z, pdo_mode_t mode,
                    uint32_t (*epoch)(void), pdo_mode_diag_t *d)
{
    if (!valid_args(x,z,mode,epoch,d)) return false;
    transaction_t t={epoch(),epoch,d}; axis_t *axes[2]={x,z};
    d->stage=1U;
    for (unsigned i=0;i<2;i++) {
        if (!verify_types(&t,axes[i],mode)) return false;
        if (mode==PDO_MODE_CSP && !csp_prerequisites(&t,axes[i],false)) return false;
    }
    if (!disabled(&t,x) || !disabled(&t,z)) return false;
    d->stage=0U; return true;
}
bool PdoMode_Configure(axis_t *x, axis_t *z, pdo_mode_t mode,
                       uint32_t (*epoch)(void), pdo_mode_diag_t *d)
{
    if (!valid_args(x,z,mode,epoch,d)) return false;
    transaction_t t={epoch(),epoch,d}; axis_t *axes[2]={x,z};
    /* All prerequisites for both axes before the first NMT or SDO write. */
    d->stage=1U;
    for (unsigned i=0;i<2;i++) {
        if (!disabled(&t,axes[i]) || !read8_eq(&t,axes[i],0x1400U,2U,255U)) return false;
        if (mode==PDO_MODE_CSP && !csp_prerequisites(&t,axes[i],true)) return false;
    }
    d->stage=2U;
    for (unsigned i=0;i<2;i++) if (!transition(&t,axes[i],0x7FU)) return false;
    d->stage=3U;
    if (mode == PDO_MODE_CSP) {
        for (unsigned i = 0U; i < 2U; i++) {
            if (!configure_csp_period(&t,axes[i]))
                return false;
        }

        for (unsigned i = 0U; i < 2U; i++) {
            if (!csp_prerequisites(&t,axes[i],false))
                return false;
        }
    }
    for (unsigned i=0;i<2;i++) {
        axis_t *a=axes[i]; uint8_t want=mode==PDO_MODE_PP ? 255U : 1U;
        /* RPDO1 is deliberately never written. */
        for (unsigned j=1U;j<4;j++) {
            uint8_t old=0U;
            if (!disabled(&t,a) || a->nmt_state!=0x7FU ||
                !read8_eq(&t,a,0x1400U,2U,255U) ||
                CANopen_ReadU8(a->node_id,comm[j],2U,&old,PDO_TIMEOUT_MS)!=HAL_OK ||
                !context_ok(&t,a)) return set_diag(&t,a,comm[j],2U,want,UINT32_MAX);
            if (old!=want) {
                d->may_have_changed=true;
                a->config_write_active=true;
                HAL_StatusTypeDef sent=CANopen_SDO_Write8Confirmed(a->node_id,comm[j],2U,want,PDO_TIMEOUT_MS);
                a->config_write_active=false;
                if (sent!=HAL_OK) return set_diag(&t,a,comm[j],2U,want,UINT32_MAX);
            }
            if (!read8_eq(&t,a,comm[j],2U,want)) return false;
        }
    }
    d->stage=4U;
    for (unsigned i=0;i<2;i++) if (!transition(&t,axes[i],0x05U)) return false;
    d->stage=5U;
    for (unsigned i=0;i<2;i++) {
        if (!verify_types(&t,axes[i],mode)) return false;
        if (mode==PDO_MODE_CSP && !csp_prerequisites(&t,axes[i],false)) return false;
    }
    if (!disabled(&t,x) || !disabled(&t,z)) return false;
    d->stage=0U; return true;
}
