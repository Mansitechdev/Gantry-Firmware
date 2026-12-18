/* csp_production.h — Production CSP preparation, target-gated exchanges, shutdown requests and first-failure reporting. Depends on motion, PDO, SDO, SYNC, logging and application session hooks. */
#ifndef CSP_PRODUCTION_H
#define CSP_PRODUCTION_H

#include "csp.h"
#include "axis.h"
#include "app_config.h"
#include "canopen_sync.h"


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

/* Reporting only: first failed check, independent of CSP_CHECK_* reason.
 * Axis is a bit (X=1, Z=2, system/unspecified=0); cycle=0 means pre/post-run. */
typedef enum {
    CSP_DIAG_NONE=0,
    CSP_DIAG_ARGUMENT=101,
    CSP_DIAG_START_BUDGET=102,
    CSP_DIAG_SESSION=103,
    CSP_DIAG_CANCELLED=104,
    CSP_DIAG_DISARMED=105,
    CSP_DIAG_SYNC_BUSY=106,
    CSP_DIAG_SYNC_FAULT=107,
    CSP_DIAG_LOG_BUSY=108,
    CSP_DIAG_READ_DRIVE=109,
    CSP_DIAG_POWER_OFF=110,
    CSP_DIAG_NOT_STATIONARY=111,
    CSP_DIAG_PDO=112,
    CSP_DIAG_NMT=113,
    CSP_DIAG_HEARTBEAT=114,
    CSP_DIAG_AUTH=115,
    CSP_DIAG_REFERENCE=116,
    CSP_DIAG_PLAN=117,
    CSP_DIAG_LOG_CAPACITY=118,
    CSP_DIAG_ENABLE=119,
    CSP_DIAG_READ_TARGET_LIMITS=120,
    CSP_DIAG_START_POSITION=121,
    CSP_DIAG_TARGET_MISMATCH=122,
    CSP_DIAG_LIMITS_MISMATCH=123,
    CSP_DIAG_CACHED_HEALTH=124,
    CSP_DIAG_RUN_REFUSED=125,
    CSP_DIAG_SYNC_START=201,
    CSP_DIAG_EXCHANGE_BEGIN=202,
    CSP_DIAG_TARGET_DEADLINE=203,
    CSP_DIAG_SYNC_DEADLINE=204,
    CSP_DIAG_FEEDBACK_DEADLINE=205,
    CSP_DIAG_TARGET_CYCLE=206,
    CSP_DIAG_TARGET_PENDING=207,
    CSP_DIAG_TARGET_DUPLICATE=208,
    CSP_DIAG_TARGET_PHASE=209,
    CSP_DIAG_TARGET_QUEUE=210,
    CSP_DIAG_TARGET_CONFIRM=211,
    CSP_DIAG_SYNC_CYCLE=212,
    CSP_DIAG_SYNC_PHASE=213,
    CSP_DIAG_FEEDBACK_CYCLE=214,
    CSP_DIAG_FEEDBACK_PHASE=215,
    CSP_DIAG_CYCLE_RECHECK=216,
    CSP_DIAG_EXCHANGE_STATE=217,
    CSP_DIAG_POLL_CAP=218,
    CSP_DIAG_SYNC_FINISH=219,
    CSP_DIAG_SHUTDOWN=220
} csp_diag_t;

typedef struct {
    csp_desk_run_report_t run;
    csp_diag_t detail;
    sync_diag_t sync_fault;
    uint8_t detail_axis;
    uint32_t detail_cycle;
    bool started, clean_finished;
    uint8_t shutdown_attempted_mask, shutdown_enqueued_mask;
    uint8_t initial_off_mask, enable_attempted_mask;
    /* Last-target confirmations reconciled from a gated SYNC submission.
     * May include a cycle whose subsequent feedback fails. */
    uint32_t late_confirm_cycles;
} csp_production_report_t;

/* Recognize exact 'csp x|z|xz ...' commands, including signed deltas. */
/* Parse command into axis mask and signed deltas; true for recognized bounded syntax, not motion permission. */
bool CspProduction_Parse(const char *command, uint8_t *mask, int32_t delta[2]);
/* Cached health only; never performs an SDO or opens an authorization gate. */
/* Evaluate cached drive/session/transport health for mask, heartbeat age and gate requirement; true if checks pass. No SDO. */
bool CspProduction_Healthy(uint8_t mask, uint32_t heartbeat_timeout_ms,
                           bool gate_required);
/* Run prepared axis plans with supplied hooks; return lifecycle report. Requires selected axes already prepared and valid session; no retry. */
csp_production_report_t CspProduction_Run(uint8_t mask,
    const csp_axis_plan_t plans[2], const csp_production_hooks_t *hooks);
/* Own the complete command lifecycle from disabled drives. A refusal after
 * any enable attempt requests shutdown of every attempted axis. No retry.
 * The caller still owns independent physical safety and post-stop readback. */
/* Validate disabled drives, plan and session, prepare selected axes and run gated CSP; return lifecycle report. Approved physical clearance and independent load support required. */
csp_production_report_t CspProduction_PrepareAndRun(uint8_t mask,
    const int32_t delta[2], const csp_production_hooks_t *hooks);
/* Read-only shutdown observation; cooperative budget, not a safety deadline. */
typedef struct {
    uint8_t observed_mask, read_mask;
    uint32_t elapsed_ms, attempts[2];
    uint16_t statusword[2];
    int32_t velocity[2];
} csp_stop_observation_t;
/* Poll supplied session/read/pause hooks for both axes off and stationary; return read-only observation. Not safety-rated. */
csp_stop_observation_t CspProduction_ObserveStop(void *context,
    bool (*session_valid)(void *),
    bool (*read)(void *, axis_t *, int32_t *, int32_t *),
    void (*pause)(void *));
#endif
