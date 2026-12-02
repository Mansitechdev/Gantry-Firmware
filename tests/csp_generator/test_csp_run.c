#include "csp.h"
#include <assert.h>
#include <stdio.h>

typedef enum { NORMAL, LAG, SKEW, STALE, SYNC_FAIL, DRIVE_FAIL,
               TRANSPORT_FAIL, CANCEL_BEFORE, CANCEL_AFTER, LOG_FAIL } scenario_t;
typedef struct {
    scenario_t scenario;
    unsigned exchanges, records, aborts, cancel_calls;
    int32_t last[2];
    csp_check_t reason;
    bool held;
} simulation_t;
static bool cancelled(void *ctx) {
    simulation_t *s=ctx; ++s->cancel_calls;
    return (s->scenario==CANCEL_BEFORE && s->cancel_calls==1U) ||
           (s->scenario==CANCEL_AFTER && s->cancel_calls==6U);
}
static bool exchange(void *ctx, uint8_t mask, const csp_point_t *p,
                     csp_feedback_t f[2], bool *sync_ok) {
    simulation_t *s=ctx; ++s->exchanges;
    assert(p->cycle==s->exchanges);
    if (s->held) {
        if (p->cycle<=50U) assert(p->target[0]==0 && p->target[1]==0);
        if (p->cycle>=60U) assert(p->target[0]==3 && p->target[1]==-3);
    }
    *sync_ok=true;
    for (unsigned i=0;i<2;++i) if (mask & (1U<<i)) {
        f[i]=(csp_feedback_t){p->cycle,1U,p->target[i],true,true};
    }
    if (s->exchanges==3U) {
        if (s->scenario==LAG) f[0].position-=4;
        if (s->scenario==SKEW) {f[0].position-=2; f[1].position+=2;}
        if (s->scenario==STALE) --f[0].cycle;
        if (s->scenario==SYNC_FAIL) *sync_ok=false;
        if (s->scenario==DRIVE_FAIL) f[0].drive_ok=false;
        if (s->scenario==TRANSPORT_FAIL) return false;
    }
    return true;
}
static bool record(void *ctx, uint8_t mask, const csp_point_t *p,
                   const csp_feedback_t f[2]) {
    simulation_t *s=ctx; (void)f;
    if (s->scenario==LOG_FAIL && p->cycle==3U) return false;
    ++s->records;
    for (unsigned i=0;i<2;++i) if (mask & (1U<<i)) s->last[i]=p->target[i];
    return true;
}
static void abort_run(void *ctx, uint8_t mask, csp_check_t reason) {
    simulation_t *s=ctx; assert(mask==3U); ++s->aborts; s->reason=reason;
}
static void check(scenario_t scenario, csp_check_t expected, const char *label) {
    simulation_t s={.scenario=scenario};
    csp_axis_plan_t plan[2]={{0,-20,20,3},{0,-20,20,-3}};
    csp_feedback_limits_t limits={10,3,2};
    csp_desk_transport_t t={&s,cancelled,exchange,record,abort_run};
    csp_desk_run_report_t r=Csp_RunDesk(3,plan,&limits,&t);
    assert(r.reason==expected);
    assert(r.attempted_cycles==s.exchanges && r.accepted_cycles==s.records);
    if (expected==CSP_CHECK_OK) {
        assert(!r.abort_requested && s.aborts==0 && s.exchanges==10);
        assert(s.last[0]==3 && s.last[1]==-3);
    } else {
        assert(r.abort_requested && s.aborts==1 && s.reason==expected);
        assert(s.exchanges==(scenario==CANCEL_BEFORE?0U:3U));
        assert(s.records==(scenario==CANCEL_BEFORE?0U:2U));
    }
    puts(label);
}
int main(void) {
    check(NORMAL,CSP_CHECK_OK,"PASS: desk execution reaches both exact endpoints");
    check(LAG,CSP_CHECK_FOLLOWING,"PASS: lag aborts once, no later targets");
    check(SKEW,CSP_CHECK_SKEW,"PASS: axis-error difference aborts");
    check(STALE,CSP_CHECK_STALE,"PASS: wrong-cycle feedback aborts");
    check(SYNC_FAIL,CSP_CHECK_SYNC,"PASS: SYNC failure aborts");
    check(DRIVE_FAIL,CSP_CHECK_DRIVE,"PASS: drive fault aborts");
    check(TRANSPORT_FAIL,CSP_CHECK_TRANSPORT,"PASS: partial/failed exchange aborts without retry");
    check(CANCEL_BEFORE,CSP_CHECK_CANCELLED,"PASS: cancellation before first target");
    check(CANCEL_AFTER,CSP_CHECK_CANCELLED,"PASS: cancellation after exchange");
    check(LOG_FAIL,CSP_CHECK_LOG,"PASS: failed record stops execution");
    simulation_t s={0}; csp_desk_transport_t t={&s,cancelled,exchange,record,abort_run};
    csp_axis_plan_t p[2]={{0,-1,1,2},{0,-1,1,0}};
    csp_feedback_limits_t limits={10,3,2};
    assert(Csp_RunDesk(3,p,&limits,&t).reason==CSP_CHECK_INVALID);
    assert(s.exchanges==0 && s.aborts==0);
    puts("PASS: invalid trajectory sends nothing");
    s=(simulation_t){.held=true};
    csp_axis_plan_t held[2]={{0,-20,20,3},{0,-20,20,-3}};
    csp_desk_run_report_t r=Csp_RunHeldDesk(3,held,&limits,&t);
    assert(r.reason==CSP_CHECK_OK && r.attempted_cycles==110U && r.accepted_cycles==110U);
    assert(r.final_valid_mask==3U && r.final_position[0]==3 && r.final_position[1]==-3);
    assert(r.max_follow_error[0]==0 && r.max_follow_error[1]==0 && r.max_axis_error_difference==0);
    puts("PASS: held runner 50 start + 10 ramp + 50 end cycles, exact feedback");
    s=(simulation_t){.held=true,.scenario=LAG};
    r=Csp_RunHeldDesk(3,held,&limits,&t);
    assert(r.reason==CSP_CHECK_FOLLOWING && r.attempted_cycles==3U && r.accepted_cycles==2U);
    assert(r.max_follow_error[0]==4U && r.max_axis_error_difference==4U && s.aborts==1U);
    puts("PASS: held runner aborts during start hold and reports violating error");
    puts("CSP desk execution: 13 passed, 0 failed");
    return 0;
}
