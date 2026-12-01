#include "csp.h"
#include "lab_motion_limits.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>

static void trajectory(uint8_t mask, int32_t x, int32_t z, int32_t dx, int32_t dz)
{
    csp_axis_plan_t plans[2] = {{x, INT32_MIN, INT32_MAX, dx},
                                {z, INT32_MIN, INT32_MAX, dz}};
    csp_generator_t g;
    csp_point_t p;
    assert(Csp_GeneratorInit(&g, mask, plans));
    int64_t prev[2] = {(int64_t)x * 10, (int64_t)z * 10};
    int32_t last[2] = {x, z};
    for (uint32_t k = 1; k <= g.cycles; ++k) {
        assert(Csp_GeneratorNext(&g, &p));
        assert(p.cycle == k);
        for (unsigned i = 0; i < 2; ++i) {
            if (!(mask & (1U << i))) continue;
            const int64_t end = (int64_t)plans[i].start + plans[i].delta;
            const int64_t lo = plans[i].start < end ? plans[i].start : end;
            const int64_t hi = plans[i].start > end ? plans[i].start : end;
            assert(llabs(p.position_tenths[i] - prev[i]) <= 3);
            assert(p.position_tenths[i] >= lo * 10 && p.position_tenths[i] <= hi * 10);
            assert(p.target[i] >= lo && p.target[i] <= hi);
            assert(llabs((int64_t)p.target[i] - last[i]) <= 1);
            if (plans[i].delta >= 0) assert(p.position_tenths[i] >= prev[i] && p.target[i] >= last[i]);
            else assert(p.position_tenths[i] <= prev[i] && p.target[i] <= last[i]);
            if (k == g.cycles) assert(p.target[i] == end && p.position_tenths[i] == end * 10);
            prev[i] = p.position_tenths[i]; last[i] = p.target[i];
        }
    }
    assert(!Csp_GeneratorNext(&g, &p));
}

int main(void)
{
    for (int d = -MOTION_LAB_MAX_DELTA; d <= MOTION_LAB_MAX_DELTA; ++d) {
        trajectory(CSP_AXIS_X, -17, 0, d, 0);
        trajectory(CSP_AXIS_Z, 0, 19, 0, d);
        trajectory(3, -17, 19, d, -d / 3);
        trajectory(3, -17, 19, d, d);
    }
    puts("PASS: all signed displacements, mixed-axis trajectories, exact endpoints, monotonicity and fractional cap");
    trajectory(3, INT32_MAX - 2, INT32_MIN + 2, 2, -2);
    puts("PASS: integer coordinate extremes");
    csp_generator_t g;
    csp_axis_plan_t plans[2] = {{0,-10,10,11},{0,-10,10,0}};
    assert(!Csp_GeneratorInit(&g,1,plans));
    assert(!g.initialized);
    plans[0].delta = 0;
    assert(!Csp_GeneratorInit(&g,0,plans));
    assert(!Csp_GeneratorInit(&g,4,plans));
    plans[0].start = 11;
    assert(!Csp_GeneratorInit(&g,1,plans));
    plans[0] = (csp_axis_plan_t){0,0,0,0};
    assert(!Csp_GeneratorInit(&g,1,plans));
    plans[0] = (csp_axis_plan_t){0,INT32_MIN,INT32_MAX,MOTION_LAB_MAX_DELTA+1};
    assert(!Csp_GeneratorInit(&g,1,plans));
    plans[0] = (csp_axis_plan_t){INT32_MAX,INT32_MIN,INT32_MAX,1};
    assert(!Csp_GeneratorInit(&g,1,plans));
    puts("PASS: invalid masks, windows, excessive delta and overflow rejected");
    plans[0] = (csp_axis_plan_t){0,-10,10,10};
    plans[1] = (csp_axis_plan_t){0,-10,10,-10};
    assert(Csp_GeneratorInit(&g,3,plans));
    csp_point_t p;
    /* Tight bounds: every generated target must stay inside the actual window. */
    for (uint32_t k=1; k<=g.cycles; ++k) {
        assert(Csp_GeneratorNext(&g,&p));
        assert(p.target[0]>=-10 && p.target[0]<=10 && p.target[1]>=-10 && p.target[1]<=10);
    }
    assert(p.target[0]==10 && p.target[1]==-10);
    puts("PASS: exact endpoints at tight runtime window boundaries");
    const csp_feedback_limits_t limits = {10,3,2}; /* simulated, not hardware thresholds */
    csp_feedback_t f[2] = {{p.cycle,2,10,true,true},{p.cycle,2,-10,true,true}};
    csp_check_t latch = CSP_CHECK_OK;
    assert(Csp_CheckFeedback(&latch,&g,&p,f,&limits,true)==CSP_CHECK_OK);
    puts("PASS: matching fresh simulated feedback accepted");
    f[0].position=6;
    assert(Csp_CheckFeedback(&latch,&g,&p,f,&limits,true)==CSP_CHECK_FOLLOWING);
    f[0].position=10;
    assert(Csp_CheckFeedback(&latch,&g,&p,f,&limits,true)==CSP_CHECK_FOLLOWING);
    puts("PASS: simulated lag latches abort even after feedback recovers");
    latch=CSP_CHECK_OK; f[0].position=8; f[1].position=-8;
    assert(Csp_CheckFeedback(&latch,&g,&p,f,&limits,true)==CSP_CHECK_SKEW);
    puts("PASS: unequal signed axis errors latch abort");
    f[0].position=10; f[1].position=-10;
    latch=CSP_CHECK_OK; --f[0].cycle;
    assert(Csp_CheckFeedback(&latch,&g,&p,f,&limits,true)==CSP_CHECK_STALE);
    f[0].cycle=p.cycle; latch=CSP_CHECK_OK; f[0].age_ms=11;
    assert(Csp_CheckFeedback(&latch,&g,&p,f,&limits,true)==CSP_CHECK_STALE);
    f[0].age_ms=2; latch=CSP_CHECK_OK; f[0].valid=false;
    assert(Csp_CheckFeedback(&latch,&g,&p,f,&limits,true)==CSP_CHECK_STALE);
    puts("PASS: wrong cycle, stale and missing feedback latch abort");
    f[0].valid=true; latch=CSP_CHECK_OK; f[1].drive_ok=false;
    assert(Csp_CheckFeedback(&latch,&g,&p,f,&limits,true)==CSP_CHECK_DRIVE);
    f[1].drive_ok=true; latch=CSP_CHECK_OK;
    assert(Csp_CheckFeedback(&latch,&g,&p,f,&limits,false)==CSP_CHECK_SYNC);
    latch=CSP_CHECK_OK; f[0].position=11;
    assert(Csp_CheckFeedback(&latch,&g,&p,f,&limits,true)==CSP_CHECK_WINDOW);
    puts("PASS: drive fault, SYNC fault and out-of-window feedback latch abort");
    puts("CSP desk tests: 9 groups passed, 0 failed");
    return 0;
}
