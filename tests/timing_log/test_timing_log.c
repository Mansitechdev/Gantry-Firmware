#include "timing_log.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
    timing_log_entry_t e = { .cycle=1, .x_target=-15, .z_target=25 };
    TimingLog_Init(); assert(!TimingLog_Record(&e));
    TimingLog_Start(); assert(TimingLog_Record(&e));
    const timing_log_entry_t *r=TimingLog_GetEntry(0);
    assert(r && r->target_valid_mask==0 && r->x_target==0 && r->z_target==0);
    puts("PASS: diagnostic samples have no valid targets");
    e.target_valid_mask=TIMING_LOG_TARGET_X; assert(TimingLog_Record(&e));
    r=TimingLog_GetEntry(1); assert(r && r->x_target==-15 && r->z_target==0);
    puts("PASS: single-axis target validity and signed values");
    e.target_valid_mask=3; assert(TimingLog_Record(&e));
    r=TimingLog_GetEntry(2); assert(r && r->x_target==-15 && r->z_target==25);
    puts("PASS: coordinated target values retained");
    e.target_valid_mask=4; assert(!TimingLog_Record(&e)); assert(TimingLog_GetCount()==3);
    puts("PASS: invalid target mask rejected");
    e.target_valid_mask=3;
    for (unsigned i=3;i<TIMING_LOG_CAPACITY;i++) assert(TimingLog_Record(&e));
    assert(!TimingLog_Record(&e) && !TimingLog_IsRunning());
    TimingLog_Clear(); assert(TimingLog_GetCount()==0 && TimingLog_GetEntry(0)==NULL);
    puts("PASS: capacity and clear semantics preserved");
    puts("Timing log tests: 5 passed, 0 failed");
}
