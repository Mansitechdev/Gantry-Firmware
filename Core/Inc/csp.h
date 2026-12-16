/* csp.h — Fixed-point trajectory generator, feedback checks and transport-independent run loop. Depends on app_config/csp_config and injected transport callbacks. */
#ifndef CSP_H
#define CSP_H

#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"

/* Desk-only trajectory/feedback primitives. No CAN writes or drive control. */
#define CSP_AXIS_X 1U
#define CSP_AXIS_Z 2U

typedef struct {
    int32_t start, minimum, maximum, delta;
} csp_axis_plan_t;

typedef struct {
    uint8_t mask;
    csp_axis_plan_t axis[2];
    uint32_t cycles, next_cycle;
    bool initialized;
} csp_generator_t;

typedef struct {
    uint32_t cycle;
    int64_t position_tenths[2];
    int32_t target[2];
} csp_point_t;

typedef enum {
    CSP_CHECK_OK = 0,
    CSP_CHECK_INVALID,
    CSP_CHECK_SYNC,
    CSP_CHECK_STALE,
    CSP_CHECK_DRIVE,
    CSP_CHECK_WINDOW,
    CSP_CHECK_FOLLOWING,
    CSP_CHECK_SKEW,
    CSP_CHECK_CANCELLED,
    CSP_CHECK_TRANSPORT,
    CSP_CHECK_LOG
} csp_check_t;

typedef struct {
    uint32_t cycle, age_ms;
    int32_t position;
    bool valid, drive_ok;
} csp_feedback_t;

typedef struct {
    uint32_t max_age_ms, max_follow_error, max_axis_error_difference;
} csp_feedback_limits_t;

/* Initialize generator from axis mask and two plans (start, bounds, delta); false on invalid plan. No CAN operation. */
bool Csp_GeneratorInit(csp_generator_t *g, uint8_t mask,
                       const csp_axis_plan_t plans[2]);
/* Advance initialized generator into next point output; false after last cycle or invalid arguments. */
bool Csp_GeneratorNext(csp_generator_t *g, csp_point_t *point);
/* Caller must associate feedback and point with the same completed SYNC.
 * A nonzero latch remains nonzero until a separate reviewed recovery. */
/* Evaluate point, feedback, limits and sync evidence against generator; update supplied first-error latch and return reason. No CAN. */
csp_check_t Csp_CheckFeedback(csp_check_t *latch,
                             const csp_generator_t *g,
                             const csp_point_t *point,
                             const csp_feedback_t feedback[2],
                             const csp_feedback_limits_t *limits,
                             bool sync_ok);
/* Desk execution contract. No production transport is connected.
 * exchange must return only after targets have been applied on the same
 * completed SYNC and fresh feedback has been associated with that cycle.
 * A failed/partial exchange must not be retried by this runner.
 * abort requests external recovery; it does not certify physical standstill.
 */
typedef struct {
    void *context;
    bool (*cancelled)(void *context);
    bool (*exchange)(void *context, uint8_t mask, const csp_point_t *point,
                     csp_feedback_t feedback[2], bool *sync_ok);
    bool (*record)(void *context, uint8_t mask, const csp_point_t *point,
                   const csp_feedback_t feedback[2]);
    void (*abort)(void *context, uint8_t mask, csp_check_t reason);
} csp_desk_transport_t;
typedef struct {
    csp_check_t reason;
    uint32_t attempted_cycles, accepted_cycles;
    bool abort_requested;
    uint32_t max_follow_error[2], max_axis_error_difference;
    int32_t final_position[2];
    uint8_t final_valid_mask;
} csp_desk_run_report_t;
/* Success means all trajectory samples accepted, NOT physical completion. */
/* Execute finite trajectory through supplied transport callbacks; return report. Caller owns transport, authorization and abort handling. */
csp_desk_run_report_t Csp_RunDesk(uint8_t mask, const csp_axis_plan_t plans[2],
                                 const csp_feedback_limits_t *limits,
                                 const csp_desk_transport_t *transport);
/* Runner with 500 ms start and endpoint holds, derived from selected period. */
/* Execute trajectory with period-derived start/end holds through supplied callbacks; return report. No direct CAN access. */
csp_desk_run_report_t Csp_RunHeldDesk(uint8_t mask, const csp_axis_plan_t plans[2],
                                     const csp_feedback_limits_t *limits,
                                     const csp_desk_transport_t *transport);
#endif
