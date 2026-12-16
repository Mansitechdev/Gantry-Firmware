#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "pdo_mode.h"
#include "csp_config.h"
#include "canopen_sdo.h"
#include "canopen_nmt.h"
#include "canopen_sync.h"
#include "motion_control.h"

/* Expected preceding configuration for simulated transitions. */
#if CSP_CYCLE_PERIOD_MS == 10U
#define TEST_PREVIOUS_PERIOD_MS 1U
#elif CSP_CYCLE_PERIOD_MS == 5U
#define TEST_PREVIOUS_PERIOD_MS 10U
#elif CSP_CYCLE_PERIOD_MS == 2U
#define TEST_PREVIOUS_PERIOD_MS 5U
#else
#define TEST_PREVIOUS_PERIOD_MS 2U
#endif

extern axis_t axis_x,axis_z;
extern bool test_system_armed;
extern motion_auth_state_t test_x_auth,test_z_auth;
static uint8_t types[2][4],period[2],period_exp[2];
static uint32_t supported[2],sync_us[2],vel[2],epoch_value;
static uint16_t statuswords[2];
static bool invalid_map,invalid_cob,stale,fail_nmt,fail_write,mismatch_write,reboot_write;
static unsigned writes,nmts,events_n,passes,failures;
static unsigned events[16];
static canopen_sync_state_t fake_sync;
static const uint16_t comm[4]={0x1400,0x1401,0x1800,0x1801};
static const uint16_t map[4]={0x1600,0x1601,0x1A00,0x1A01};
static const uint8_t counts[4]={3,2,2,1};
static const uint32_t entries[4][3]={{0x60400010,0x60600008,0x32020020},{0x607A0020,0x60810020,0},{0x60410010,0x60610008,0},{0x60640020,0,0}};
static int node_index(uint8_t n) { assert(n==1||n==3); return n==1?0:1; }
static axis_t *axis(unsigned i) { return i?&axis_z:&axis_x; }
static uint32_t epoch(void) { return epoch_value; }
bool CANopen_SYNC_IsEnabled(void) { return fake_sync.enabled; }
const canopen_sync_state_t *CANopen_SYNC_GetState(void) { return &fake_sync; }
void CAN_Driver_ServiceRx(void) {
    if (!stale) { uint32_t t=HAL_GetTick(); axis_x.heartbeat_last_seen_ms=t;axis_z.heartbeat_last_seen_ms=t; }
}
HAL_StatusTypeDef CANopen_ReadStatusword(uint8_t n,uint16_t *v,uint32_t timeout) {
    (void)timeout; *v=statuswords[node_index(n)]; return HAL_OK;
}
HAL_StatusTypeDef CANopen_ReadU8(uint8_t n,uint16_t idx,uint8_t sub,uint8_t *v,uint32_t timeout) {
    (void)timeout; int i=node_index(n);
    for (unsigned j=0;j<4;j++) {
        if(idx==comm[j]&&sub==2) { *v=types[i][j]; return HAL_OK; }
        if(idx==map[j]&&sub==0) { *v=counts[j]; return HAL_OK; }
    }
    if(idx==0x60C2 && (sub==1||sub==2)) {
        *v=sub==1?period[i]:period_exp[i];
        return HAL_OK;
    }
    return HAL_ERROR;
}
HAL_StatusTypeDef CANopen_ReadU32(uint8_t n,uint16_t idx,uint8_t sub,uint32_t *v,uint32_t timeout) {
    (void)timeout; int i=node_index(n); axis_t *a=axis(i);
    if(idx==0x606C && sub==0) { *v=vel[i]; return HAL_OK; }
    if(idx==0x6502 && sub==0) { *v=supported[i]; return HAL_OK; }
    if(idx==0x1006 && sub==0) { *v=sync_us[i]; return HAL_OK; }
    uint16_t ids[4]={a->rpdo1_cob_id,a->rpdo2_cob_id,a->tpdo1_cob_id,a->tpdo2_cob_id};
    for(unsigned j=0;j<4;j++) {
        if(idx==comm[j]&&sub==1) { *v=ids[j]|(invalid_cob?0x80000000U:0U); return HAL_OK; }
        if(idx==map[j]&&sub>=1&&sub<=counts[j]) { *v=entries[j][sub-1]+(invalid_map?1U:0U); return HAL_OK; }
    }
    return HAL_ERROR;
}
HAL_StatusTypeDef CANopen_NMT_Send(uint8_t n,canopen_nmt_command_t c) {
    unsigned i=(unsigned)node_index(n); assert(c==CANOPEN_NMT_PRE_OPERATIONAL||c==CANOPEN_NMT_START);
    assert(!axis(i)->config_write_active); ++nmts; events[events_n++]=(c==CANOPEN_NMT_PRE_OPERATIONAL?10U:30U)+i;
    if(fail_nmt) return HAL_ERROR;
    axis(i)->nmt_state=c==CANOPEN_NMT_PRE_OPERATIONAL?0x7F:5; CAN_Driver_ServiceRx(); return HAL_OK;
}
HAL_StatusTypeDef CANopen_SDO_Write8Confirmed(
    uint8_t n, uint16_t idx, uint8_t sub,
    uint8_t v, uint32_t timeout)
{
    (void)timeout;
    unsigned i = (unsigned)node_index(n);

    assert(axis(i)->config_write_active);
    assert(axis(i)->nmt_state == 0x7F);
    assert(!test_system_armed);
    assert(axis_x.nmt_state == 0x7F);
    assert(axis_z.nmt_state == 0x7F);

    /* Simulated interpolation period write. */
    if (idx == 0x60C2U) {
        assert(sub == 1U && v == CSP_CYCLE_PERIOD_MS);

        ++writes;
        events[events_n++] = 40U + i;

        if (fail_write)
            return HAL_ERROR;

        if (!mismatch_write)
            period[i] = v;

        if (reboot_write)
            ++epoch_value;

        return HAL_OK;
    }

    /* Existing PDO transmission-type write simulation. */
    unsigned j = 0U;

    for (; j < 4U; j++)
        if (idx == comm[j])
            break;

    assert(j > 0U && j < 4U &&
           sub == 2U && (v == 1U || v == 255U));

    ++writes;
    events[events_n++] = 20U + i * 3U + j - 1U;

    if (fail_write)
        return HAL_ERROR;

    if (!mismatch_write)
        types[i][j] = v;

    if (reboot_write)
        ++epoch_value;

    return HAL_OK;
}
static void setup(void) {
    axis_x=(axis_t)AXIS_INIT(1U);axis_z=(axis_t)AXIS_INIT(3U);
    test_system_armed=false;test_x_auth=test_z_auth=MOTION_AUTH_DISABLED;
    invalid_map=invalid_cob=stale=fail_nmt=fail_write=mismatch_write=reboot_write=false;
    fake_sync=(canopen_sync_state_t){0}; epoch_value=1;writes=nmts=events_n=0;
    memset(events,0,sizeof(events)); memset(types,255,sizeof(types));
    for(unsigned i=0;i<2;i++) { axis(i)->nmt_state=5;statuswords[i]=0x0040;vel[i]=0;supported[i]=1UL<<7;period[i]=CSP_CYCLE_PERIOD_MS;period_exp[i]=0xFD;sync_us[i]=CSP_CYCLE_PERIOD_US; }
    CAN_Driver_ServiceRx();
}
static void verdict(const char *s,bool b) { printf("%s: %s\n",b?"PASS":"FAIL",s); if(b) ++passes; else ++failures; }
static bool config(pdo_mode_t mode,pdo_mode_diag_t *d) { return PdoMode_Configure(&axis_x,&axis_z,mode,epoch,d); }
static bool verify(pdo_mode_t mode,pdo_mode_diag_t *d) { return PdoMode_Verify(&axis_x,&axis_z,mode,epoch,d); }
static bool no_changes(void) { return writes==0&&nmts==0&&!axis_x.config_write_active&&!axis_z.config_write_active; }
int main(void) {
    pdo_mode_diag_t d;
    setup(); const unsigned wanted[]={10,11,20,21,22,23,24,25,30,31};
    verdict("CSP transition/write order, RPDO1 untouched, verified types",config(PDO_MODE_CSP,&d)&&d.stage==0&&writes==6&&nmts==4&&events_n==10&&memcmp(events,wanted,sizeof(wanted))==0&&types[0][0]==255&&types[1][0]==255&&verify(PDO_MODE_CSP,&d));
    writes=nmts=events_n=0;
    verdict("PP restoration, RPDO1 untouched",config(PDO_MODE_PP,&d)&&writes==6&&nmts==4&&verify(PDO_MODE_PP,&d));
    setup();verdict("Unknown PDO mode refused",!config(PDO_MODE_UNKNOWN,&d)&&no_changes());
    setup();test_system_armed=true;verdict("Armed configuration refused",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();statuswords[0]=0x0027;verdict("X enabled refused",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();statuswords[1]=0x0050;verdict("Z voltage enabled refused before any write",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();vel[1]=2;verdict("Nonstationary Z refused",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();stale=true;axis_z.heartbeat_last_seen_ms=0;verdict("Missing heartbeat refused",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();types[1][0]=1;verdict("Synchronous RPDO1 refused, not rewritten",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();supported[1]=0;verdict("CSP capability missing refused",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();period[1]=20;verdict("Interpolation period mismatch refused",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();sync_us[1]=20000;verdict("Nonzero SYNC communication period mismatch refused",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();invalid_map=true;verdict("Unexpected mapping refused",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();invalid_cob=true;verdict("Invalid PDO COB-ID refused",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();fake_sync.enabled=true;verdict("Active SYNC refuses configuration",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();fake_sync.tx_pending=true;verdict("Pending SYNC refuses configuration",!config(PDO_MODE_CSP,&d)&&no_changes());
    setup();fail_nmt=true;verdict("Failed NMT transition prevents writes",!config(PDO_MODE_CSP,&d)&&d.may_have_changed&&writes==0&&nmts==1);
    setup();fail_write=true;verdict("Partial write failure stops transaction, no NMT start",!config(PDO_MODE_CSP,&d)&&d.may_have_changed&&writes==1&&nmts==2&&!axis_x.config_write_active);
    setup();mismatch_write=true;verdict("Readback mismatch stops transaction",!config(PDO_MODE_CSP,&d)&&d.may_have_changed&&writes==1&&nmts==2&&!axis_x.config_write_active);
    setup();reboot_write=true;verdict("Session epoch change stops transaction",!config(PDO_MODE_CSP,&d)&&d.may_have_changed&&writes==1&&nmts==2&&!axis_x.config_write_active);
    setup();verdict("Already-correct PP types cause zero SDO writes",config(PDO_MODE_PP,&d)&&writes==0&&nmts==4);
    setup();types[1][1]=1;verdict("Operational verification catches inconsistent type",!verify(PDO_MODE_PP,&d)&&no_changes());
    /* F1: interpolation-period validation */
    setup();
    period_exp[1]=0xFC;
    verdict("F1 unexpected exponent refused",
        !config(PDO_MODE_CSP,&d) && no_changes());

    setup();
    period[0]=TEST_PREVIOUS_PERIOD_MS;
    period[1]=TEST_PREVIOUS_PERIOD_MS;
    for (unsigned i=0;i<2;i++)
        for (unsigned j=1;j<4;j++) types[i][j]=1;
    verdict("F1 read-only verification refuses previous period",
        !verify(PDO_MODE_CSP,&d) && no_changes() &&
        d.index==0x60C2U && d.subindex==1U && d.observed==TEST_PREVIOUS_PERIOD_MS);
#if CSP_CYCLE_PERIOD_MS == CSP_BASELINE_PERIOD_MS
    setup();
    period[0]=TEST_PREVIOUS_PERIOD_MS;
    period[1]=TEST_PREVIOUS_PERIOD_MS;
    fail_write=true;
    verdict("F1 failed period write prevents PDO transition",
            !config(PDO_MODE_CSP,&d) &&
            writes==1 &&
            nmts==2 &&
            d.may_have_changed &&
        types[0][1]==255 &&
        types[1][1]==255 &&
        !axis_x.config_write_active &&
        !axis_z.config_write_active);

    setup();
    period[0]=TEST_PREVIOUS_PERIOD_MS;
    period[1]=TEST_PREVIOUS_PERIOD_MS;
    mismatch_write=true;
    verdict("F1 period mismatch prevents PDO transition",
            !config(PDO_MODE_CSP,&d) &&
            writes==1 &&
            nmts==2 &&
            types[0][1]==255 &&
        types[1][1]==255 &&
        !axis_x.config_write_active &&
        !axis_z.config_write_active);

    setup();
    period[0]=TEST_PREVIOUS_PERIOD_MS;
    period[1]=TEST_PREVIOUS_PERIOD_MS;
    reboot_write=true;
    verdict("F1 period transaction rejects session change",
            !config(PDO_MODE_CSP,&d) &&
            writes==1 &&
            nmts==2 &&
            types[0][1]==255 &&
        types[1][1]==255 &&
        !axis_x.config_write_active &&
        !axis_z.config_write_active);
    setup();
    period[0]=TEST_PREVIOUS_PERIOD_MS;
    period[1]=TEST_PREVIOUS_PERIOD_MS;
    const unsigned f1_order[]={10,11,40,41,20,21,22,23,24,25,30,31};
    verdict("F1 both periods updated to selected period",
        config(PDO_MODE_CSP,&d) &&
        period[0]==CSP_CYCLE_PERIOD_MS &&
        period[1]==CSP_CYCLE_PERIOD_MS &&
        writes==8 &&
        nmts==4 && events_n==12 &&
        memcmp(events,f1_order,sizeof(f1_order))==0 &&
        verify(PDO_MODE_CSP,&d));

    setup();
    period[1]=TEST_PREVIOUS_PERIOD_MS;
    verdict("F1 only mismatched period updated",
        config(PDO_MODE_CSP,&d) &&
        period[0]==CSP_CYCLE_PERIOD_MS &&
        period[1]==CSP_CYCLE_PERIOD_MS &&
        writes==7 &&
        nmts==4 &&
        verify(PDO_MODE_CSP,&d));
#else

    setup();
    period[0] = TEST_PREVIOUS_PERIOD_MS;
    period[1] = TEST_PREVIOUS_PERIOD_MS;

    verdict("Experimental period mismatch refused",
        !config(PDO_MODE_CSP,&d) && no_changes());

    setup();
    period[1] = TEST_PREVIOUS_PERIOD_MS;

    verdict("Mixed interpolation periods refused",
        !config(PDO_MODE_CSP,&d) && no_changes());

    setup();

    verdict("Matching experimental period accepted",
        config(PDO_MODE_CSP,&d) &&
        period[0] == CSP_CYCLE_PERIOD_MS &&
        period[1] == CSP_CYCLE_PERIOD_MS &&
        writes == 6 &&
        verify(PDO_MODE_CSP,&d));

    setup();
    sync_us[0] = 0;
    sync_us[1] = 0;

    verdict("Matching period with zero SYNC object accepted",
        config(PDO_MODE_CSP,&d) &&
        verify(PDO_MODE_CSP,&d));
#endif

    setup();
    fail_write=true;
    verdict("Write failure closes both configuration scopes",
        !config(PDO_MODE_CSP,&d) &&
        !axis_x.config_write_active &&
        !axis_z.config_write_active &&
        !test_system_armed);

    setup();
    mismatch_write=true;
    verdict("Readback failure closes both configuration scopes",
        !config(PDO_MODE_CSP,&d) &&
        !axis_x.config_write_active &&
        !axis_z.config_write_active &&
        !test_system_armed);

    setup();
    reboot_write=true;
    verdict("Drive reboot closes both configuration scopes",
        !config(PDO_MODE_CSP,&d) &&
        !axis_x.config_write_active &&
        !axis_z.config_write_active &&
        !test_system_armed);


    setup();
    fail_write=true;

    verdict("Failed transaction cannot verify CSP configuration",
        !config(PDO_MODE_CSP,&d) &&
        !verify(PDO_MODE_CSP,&d) &&
        !axis_x.config_write_active &&
        !axis_z.config_write_active &&
        !test_system_armed);

    setup();
    mismatch_write=true;

    verdict("Readback failure cannot verify CSP configuration",
        !config(PDO_MODE_CSP,&d) &&
        !verify(PDO_MODE_CSP,&d) &&
        !axis_x.config_write_active &&
        !axis_z.config_write_active &&
        !test_system_armed);

    setup();
    period[1]=TEST_PREVIOUS_PERIOD_MS;

    verdict("Mixed interpolation settings cannot verify CSP",
        !verify(PDO_MODE_CSP,&d) &&
        no_changes());

    printf("\nPDO mode Results: %u passed, %u failed\n",passes,failures);
    return failures ? 1 : 0;
}
