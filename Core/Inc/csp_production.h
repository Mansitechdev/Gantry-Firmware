#ifndef CSP_PRODUCTION_H
#define CSP_PRODUCTION_H

#include "csp.h"
#include "axis.h"

/* Provisional software startup budget, NOT a safety-rated stop deadline. */
#define CSP_STARTUP_REVIEW_BUDGET_MS 1000U

/* Bench adapter. The application owns the physical clearance, drive enable,
 * session epoch and emergency-stop procedure. Software is not safety-rated. */
typedef struct {
    void *context;
    bool (*session_ok)(void *context);
    bool (*cancelled)(void *context);
    uint32_t heartbeat_timeout_ms;
    uint32_t clocks_per_ms;
    /* Required only by PrepareAndRun; fresh, stationary drive observations. */
    bool (*read_drive)(void *context, axis_t *axis, int32_t *position, int32_t *velocity);
} csp_production_hooks_t;

typedef struct {
    csp_desk_run_report_t run;
    bool started, clean_finished;
    uint8_t shutdown_attempted_mask, shutdown_enqueued_mask;
    uint8_t initial_off_mask, enable_attempted_mask;
} csp_production_report_t;

/* Recognize exact 'csp x|z|xz ...' commands, including signed deltas. */
bool CspProduction_Parse(const char *command, uint8_t *mask, int32_t delta[2]);
/* Cached health only; never performs an SDO or opens an authorization gate. */
bool CspProduction_Healthy(uint8_t mask, uint32_t heartbeat_timeout_ms,
                           bool gate_required);
csp_production_report_t CspProduction_Run(uint8_t mask,
    const csp_axis_plan_t plans[2], const csp_production_hooks_t *hooks);
/* Own the complete command lifecycle from disabled drives. A refusal after
 * any enable attempt requests shutdown of every attempted axis. No retry.
 * The caller still owns independent physical safety and post-stop readback. */
csp_production_report_t CspProduction_PrepareAndRun(uint8_t mask,
    const int32_t delta[2], const csp_production_hooks_t *hooks);
/* Read-only shutdown observation; cooperative budget, not a safety deadline. */
#define CSP_STOP_REVIEW_BUDGET_MS 1000U
typedef struct {
    uint8_t observed_mask, read_mask;
    uint32_t elapsed_ms, attempts[2];
    uint16_t statusword[2];
    int32_t velocity[2];
} csp_stop_observation_t;
csp_stop_observation_t CspProduction_ObserveStop(void *context,
    bool (*session_valid)(void *),
    bool (*read)(void *, axis_t *, int32_t *, int32_t *),
    void (*pause)(void *));
#endif
