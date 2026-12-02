/* C4: production motion_control.c + can_driver.c; deterministic fake drive.
 * No motor, real CAN bus or STM32 target is used by this test. */
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "motion_control.h"
#include "can_driver.h"
#include "canopen_sdo.h"
#include "canopen_pdo.h"
extern CAN_HandleTypeDef hcan1;
axis_t axis_x=AXIS_INIT(1U), axis_z=AXIS_INIT(3U);
static bool armed;
bool Motion_IsSystemArmed(void) { return armed; }
typedef struct {
    uint16_t status;
    uint8_t mode;
    uint32_t pos, target, target_vel, actual_vel, lo, hi, submode;
    uint16_t mismatch_index;
    uint8_t mismatch_sub;
    bool mismatch_pending, reject_mode, change_target_after_switch, reset_ignored;
} fake_t;
static fake_t fx, fz;
static fake_t *drive(uint8_t n) { return n==1 ? &fx : n==3 ? &fz : NULL; }
typedef struct { uint8_t node; uint32_t code; uint8_t sub; uint32_t value; } event_t;
static event_t events[64]; static unsigned event_count, passes, failures;
static void record(uint8_t n, uint32_t code, uint8_t sub, uint32_t value) {
    if (event_count < 64) events[event_count++]=(event_t){n,code,sub,value};
}
static void verdict(const char *name, bool pass) {
    printf("%s: %s\n",pass?"PASS":"FAIL",name);
    if(pass) ++passes; else ++failures;
}
static unsigned count_code(uint32_t code) {
    unsigned n=0; for(unsigned i=0;i<event_count;i++) if(events[i].code==code) ++n; return n;
}
static unsigned writes(void) {
    unsigned n=0; for(unsigned i=0;i<event_count;i++) if(events[i].code<0x10000U) ++n; return n;
}
static HAL_StatusTypeDef send(uint32_t id, uint32_t dlc, uint8_t *d) {
    CAN_TxHeaderTypeDef h={.StdId=id,.DLC=dlc,.IDE=CAN_ID_STD,.RTR=CAN_RTR_DATA};
    uint32_t mb=0; return CAN_Driver_Transmit(&hcan1,&h,d,&mb);
}
HAL_StatusTypeDef CANopen_ReadStatusword(uint8_t n,uint16_t *value,uint32_t timeout) {
    (void)timeout; fake_t *f=drive(n); if(!f) return HAL_ERROR; *value=f->status; return HAL_OK;
}
HAL_StatusTypeDef CANopen_ReadU8(uint8_t n,uint16_t idx,uint8_t sub,uint8_t *value,uint32_t timeout) {
    (void)timeout; fake_t *f=drive(n); if(!f||idx!=0x6061||sub) return HAL_ERROR;
    *value=f->mode; return HAL_OK;
}
HAL_StatusTypeDef CANopen_ReadU32(uint8_t n,uint16_t idx,uint8_t sub,uint32_t *value,uint32_t timeout) {
    (void)timeout; fake_t *f=drive(n); if(!f) return HAL_ERROR;
    switch(idx) {
    case 0x6064: *value=f->pos; break;
    case 0x607A: *value=f->target; break;
    case 0x60FF: *value=f->target_vel; break;
    case 0x606C: *value=f->actual_vel; break;
    case 0x607D: if(sub==1) *value=f->lo; else if(sub==2) *value=f->hi; else return HAL_ERROR; break;
    case 0x3202: *value=f->submode; break;
    default: return HAL_ERROR;
    }
    if(f->mismatch_pending && f->mismatch_index==idx && f->mismatch_sub==sub) {
        *value ^= 1U; f->mismatch_pending=false;
    }
    return HAL_OK;
}
HAL_StatusTypeDef CANopen_SDO_Write32Confirmed(uint8_t n,uint16_t idx,uint8_t sub,uint32_t value,uint32_t timeout) {
    (void)timeout; fake_t *f=drive(n); if(!f) return HAL_ERROR;
    uint8_t d[8]={0x23,(uint8_t)idx,(uint8_t)(idx>>8),sub,(uint8_t)value,
                  (uint8_t)(value>>8),(uint8_t)(value>>16),(uint8_t)(value>>24)};
    if(send(0x600U+n,8,d)!=HAL_OK) return HAL_ERROR;
    record(n,idx,sub,value);
    switch(idx) {
    case 0x60FF: f->target_vel=value; break;
    case 0x607A: f->target=value; break;
    case 0x607D: if(sub==1) f->lo=value; else if(sub==2) f->hi=value; else return HAL_ERROR; break;
    default: return HAL_ERROR;
    }
    if(f->mismatch_index==idx && f->mismatch_sub==sub) f->mismatch_pending=true;
    return HAL_OK;
}
HAL_StatusTypeDef CANopen_SendRPDO1(uint16_t cob_id,uint16_t cw,int8_t mode,uint32_t submode) {
    uint8_t n=(uint8_t)(cob_id-0x200U); fake_t *f=drive(n); if(!f) return HAL_ERROR;
    uint8_t d[8]={(uint8_t)cw,(uint8_t)(cw>>8),(uint8_t)mode,(uint8_t)submode,
        (uint8_t)(submode>>8),(uint8_t)(submode>>16),(uint8_t)(submode>>24),0};
    if(send(cob_id,7,d)!=HAL_OK) return HAL_ERROR;
    record(n,0x10000U|cw,0,(uint8_t)mode);
    switch(cw) {
    case 0x0006: f->status=0x1621; if(!f->reject_mode) f->mode=(uint8_t)mode; break;
    case 0x0007: f->status=0x1633; if(f->change_target_after_switch) ++f->target; break;
    case 0x000F: f->status=0x1637; break;
    case 0x0080: if(!f->reset_ignored) f->status=0x1640; break;
    default: break;
    }
    return HAL_OK;
}
static void reset(axis_t *a) {
    armed=false;
    uint8_t n=a->node_id; fake_t *f=drive(n);
    *f=(fake_t){.status=0x1640,.mode=3,.pos=10,.target=999,.target_vel=2000,
                .lo=(uint32_t)(int32_t)-870,.hi=1000,.submode=9};
    a->nmt_state=5; a->safety_gate_ok=false;
    if(Motion_GetAuthState(a)==MOTION_AUTH_FAULT) {
        if(Motion_ClearFault(a)!=MOTION_RESULT_OK) { fprintf(stderr,"Harness reset failed\n"); ++failures; }
    }
    Motion_AuthDisable(a);
    *a=(axis_t)AXIS_INIT(n);
    a->nmt_state=5; a->bench_window_valid=true; a->bench_reference_validated=true;
    a->bench_min=-100; a->bench_max=100;
    event_count=0; armed=true;
}
static bool ordered(uint8_t node) {
    static const uint32_t expected[]={0x60FF,0x607A,0x607D,0x607D,0x10006,0x10007,0x1000F};
    if(event_count!=sizeof expected/sizeof expected[0]) return false;
    for(unsigned i=0;i<event_count;i++) if(events[i].code!=expected[i]||events[i].node!=node) return false;
    return events[0].value==0 && events[1].value==10 && events[2].sub==1 && events[3].sub==2 &&
           (int32_t)events[2].value==-100 && events[3].value==100;
}
int main(void) {
    reset(&axis_x); fx.status=0x1637;
    verdict("C4 power stage on -> no write/no enable",Motion_EnableAxis(&axis_x,1,9,500)!=MOTION_RESULT_OK && event_count==0);
    reset(&axis_x); fx.status=0x1631; /* ready to switch on with voltage enabled */
    verdict("C4 voltage enabled bit -> no write",Motion_PrepareAxis(&axis_x)!=MOTION_RESULT_OK && event_count==0);
    reset(&axis_x); armed=false;
    verdict("C4 disarmed -> no write",Motion_PrepareAxis(&axis_x)!=MOTION_RESULT_OK && event_count==0);
    reset(&axis_x); axis_x.bench_window_valid=false;
    verdict("C4 invalid runtime window -> no write",Motion_PrepareAxis(&axis_x)!=MOTION_RESULT_OK && event_count==0);
    reset(&axis_x); fx.pos=101;
    verdict("C4 actual outside runtime window -> no write",Motion_PrepareAxis(&axis_x)!=MOTION_RESULT_OK && event_count==0);
    reset(&axis_x); fx.actual_vel=2;
    verdict("C4 nonstationary -> no write",Motion_PrepareAxis(&axis_x)!=MOTION_RESULT_OK && event_count==0);
    const uint16_t idx[]={0x60FF,0x607A,0x607D,0x607D}; const uint8_t sub[]={0,0,1,2};
    for(unsigned i=0;i<4;i++) {
        reset(&axis_x); fx.mismatch_index=idx[i]; fx.mismatch_sub=sub[i];
        char label[96]; snprintf(label,sizeof label,"C4 readback %04X:%u mismatch -> fault, no 0x0F",idx[i],sub[i]);
        verdict(label,Motion_EnableAxis(&axis_x,1,9,500)!=MOTION_RESULT_OK &&
            count_code(0x1000F)==0 && Motion_GetAuthState(&axis_x)==MOTION_AUTH_FAULT &&
            !axis_x.bench_window_valid && !axis_x.config_write_active && !axis_x.prepared && writes()==i+1);
    }
    reset(&axis_x); fx.reject_mode=true;
    verdict("C4 mode readback mismatch -> no 0x0F",Motion_EnableAxis(&axis_x,1,9,500)!=MOTION_RESULT_OK && count_code(0x1000F)==0);
    reset(&axis_x); fx.change_target_after_switch=true;
    verdict("C4 target changes before enable -> no 0x0F",Motion_EnableAxis(&axis_x,1,9,500)!=MOTION_RESULT_OK && count_code(0x1000F)==0);
    reset(&axis_x);
    verdict("C4 X write order and verified enable",Motion_EnableAxis(&axis_x,1,9,500)==MOTION_RESULT_OK && ordered(1) &&
        Motion_GetAuthState(&axis_x)==MOTION_AUTH_READY && axis_x.prepared && !axis_x.safety_gate_ok && axis_x.current_mode==1);
    reset(&axis_z);
    verdict("C4 Z write order and verified enable",Motion_EnableAxis(&axis_z,1,9,500)==MOTION_RESULT_OK && ordered(3) &&
        Motion_GetAuthState(&axis_z)==MOTION_AUTH_READY && !axis_z.safety_gate_ok);
    reset(&axis_z); fz.lo=fz.hi=0; fz.pos=568; axis_z.bench_min=39; axis_z.bench_max=600;
    verdict("C4 replace positive 0/0 window without inverted intermediate interval",Motion_PrepareAxis(&axis_z)==MOTION_RESULT_OK &&
        event_count==4 && events[2].sub==2 && events[3].sub==1 && fz.lo==39 && fz.hi==600 && fz.target==568);
    reset(&axis_x); Motion_AuthFault(&axis_x); fx.status=0x0008;
    verdict("C4 clear while armed refused",Motion_ClearFault(&axis_x)!=MOTION_RESULT_OK && event_count==0);
    armed=false;
    verdict("C4 drive fault reset and invalidate reference",Motion_ClearFault(&axis_x)==MOTION_RESULT_OK &&
        count_code(0x10000)==1 && count_code(0x10080)==1 && Motion_GetAuthState(&axis_x)==MOTION_AUTH_DISABLED &&
        !axis_x.bench_window_valid && !axis_x.bench_reference_validated && !axis_x.prepared && !Motion_IsSystemArmed());
    reset(&axis_z); Motion_AuthFault(&axis_z); armed=false;
    verdict("C4 clear software-only fault, no reset frame",Motion_ClearFault(&axis_z)==MOTION_RESULT_OK && event_count==0 &&
        Motion_GetAuthState(&axis_z)==MOTION_AUTH_DISABLED && !axis_z.bench_window_valid);
    reset(&axis_x); Motion_AuthFault(&axis_x); fx.status=0x1637; armed=false;
    verdict("C4 clear powered drive refused",Motion_ClearFault(&axis_x)!=MOTION_RESULT_OK && event_count==0 && Motion_GetAuthState(&axis_x)==MOTION_AUTH_FAULT);
    reset(&axis_x); Motion_AuthFault(&axis_x); fx.status=0x0008; fx.reset_ignored=true; armed=false;
    verdict("C4 unconfirmed reset retains fault",Motion_ClearFault(&axis_x)!=MOTION_RESULT_OK && Motion_GetAuthState(&axis_x)==MOTION_AUTH_FAULT);
    reset(&axis_z);
    verdict("C4 CSP not enabled before CSP integration",Motion_EnableAxis(&axis_z,8,9,500)!=MOTION_RESULT_OK && event_count==0);
    reset(&axis_z); axis_z.csp_pdo_verified=true;
    verdict("C12 verified CSP mode 8 enable",Motion_EnableAxis(&axis_z,8,9,500)==MOTION_RESULT_OK &&
        ordered(3) && axis_z.current_mode==8 && axis_z.csp_initial_target==10 && !axis_z.safety_gate_ok);
    reset(&axis_x); axis_x.csp_pdo_verified=true; fx.reject_mode=true;
    verdict("C12 CSP mode mismatch prevents enable",Motion_EnableAxis(&axis_x,8,9,500)!=MOTION_RESULT_OK && count_code(0x1000F)==0);
    reset(&axis_x); Motion_AuthFault(&axis_x); Motion_AuthDisable(&axis_x);
    verdict("P2 actual X authorization fault survives disable cleanup",
        Motion_GetAuthState(&axis_x)==MOTION_AUTH_FAULT && !axis_x.prepared && !axis_x.safety_gate_ok);
    reset(&axis_z); Motion_AuthFault(&axis_z); Motion_AuthDisable(&axis_z);
    verdict("P2 actual Z authorization fault survives disable cleanup",
        Motion_GetAuthState(&axis_z)==MOTION_AUTH_FAULT && !axis_z.prepared && !axis_z.safety_gate_ok);
    printf("\nC4 Results: %u passed, %u failed\n",passes,failures);
    return failures?1:0;
}
