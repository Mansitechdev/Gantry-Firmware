#include "csp_exchange.h"
#include <assert.h>
#include <stdio.h>
static void paired(cx_state_t *s, uint32_t t) {
    assert(Cx_Begin(s,3,7,t)); assert(Cx_Queued(s,1,t)); assert(Cx_Confirmed(s,1,t+1));
    assert(Cx_Queued(s,2,t+1)); assert(Cx_Confirmed(s,2,t+2));
}
int main(void) {
    cx_state_t s;
    paired(&s,0); assert(Cx_Poll(&s,9,true)); assert(Cx_SyncCompleted(&s,8,10));
    assert(!Cx_Feedback(&s,8,1,10) && s.stage==CX_FEEDBACK); assert(Cx_Feedback(&s,8,3,11));
    puts("PASS: paired target confirmation, 10 ms SYNC, both fresh feedback channels");
    assert(Cx_Begin(&s,3,0,0)); assert(!Cx_Queued(&s,2,0) && s.stage==CX_FAILED);
    puts("PASS: wrong target order rejected");
    assert(Cx_Begin(&s,3,0,0)); assert(Cx_Queued(&s,1,0)); assert(!Cx_SyncCompleted(&s,1,1));
    puts("PASS: SYNC before target confirmations rejected");
    assert(Cx_Begin(&s,1,0,0)); assert(Cx_Queued(&s,1,0)); assert(!Cx_Poll(&s,8,true));
    puts("PASS: target deadline latches failure");
    paired(&s,0); assert(!Cx_Poll(&s,12,true)); puts("PASS: missing SYNC deadline");
    paired(&s,0); assert(!Cx_SyncCompleted(&s,9,10)); puts("PASS: unexpected cycle rejected");
    paired(&s,0); assert(Cx_SyncCompleted(&s,8,10)); assert(!Cx_Poll(&s,18,true));
    puts("PASS: missing feedback deadline");
    paired(&s,0); assert(!Cx_Poll(&s,3,false)); assert(!Cx_Poll(&s,4,true));
    puts("PASS: unhealthy exchange latches failure");
    assert(Cx_Begin(&s,2,0,UINT32_MAX-5)); assert(Cx_Queued(&s,2,UINT32_MAX-5));
    assert(Cx_Confirmed(&s,2,UINT32_MAX-4)); assert(Cx_SyncCompleted(&s,1,4));
    assert(Cx_Feedback(&s,1,2,5)); puts("PASS: single Z and clock wrap");
    puts("CSP exchange model: 9 passed, 0 failed"); return 0;
}
