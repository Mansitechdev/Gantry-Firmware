#ifndef MOTION_CONTROL_H
#define MOTION_CONTROL_H

#include "stm32f7xx_hal.h"
#include "axis.h"
#include <stdbool.h>

/* Global motion safety permission check */
bool Motion_IsPermitted(const axis_t *axis);
bool Motion_IsSystemArmed(void);
typedef enum
{
    MOTION_AUTH_DISABLED = 0,
    MOTION_AUTH_INITIALIZING,
    MOTION_AUTH_READY,
    MOTION_AUTH_MOVING,
    MOTION_AUTH_FAULT
} motion_auth_state_t;
bool Motion_XBenchWindowContains(int32_t position);
bool Motion_ZBenchWindowContains(int32_t position);
bool Motion_BenchWindowContains(const axis_t *axis, int32_t position);
motion_auth_state_t Motion_GetAuthState(const axis_t *axis);
bool Motion_IsEnableSequenceActive(const axis_t *axis);
bool Motion_AuthBeginInitialization(axis_t *axis);
void Motion_AuthFault(axis_t *axis);
void Motion_AuthDisable(axis_t *axis);

/*
 * Identify a configured axis for a fault-response stop.
 * This grants no permission to move or transmit CAN frames.
 */
bool Motion_IsKnownAxis(const axis_t *axis);

typedef enum
{
    MOTION_RESULT_OK = 0,
    MOTION_RESULT_TIMEOUT,
    MOTION_RESULT_DRIVE_FAULT,
    MOTION_RESULT_COMM_ERROR
} motion_result_t;

motion_result_t Motion_WaitForState(
    axis_t *axis,
    cia402_state_t expected_state,
    uint32_t timeout_ms);

motion_result_t Motion_WaitStatuswordBit(
    axis_t *axis,
    uint16_t mask,
    uint8_t expected_set,
    uint32_t timeout_ms);
motion_result_t Motion_PrepareAxis(axis_t *axis);
motion_result_t Motion_ClearFault(axis_t *axis);
/* PP only until the separate CSP integration is validated. */
motion_result_t Motion_EnableAxis(
    axis_t *axis,
    int8_t mode,
    uint32_t drive_submode,
    uint32_t timeout_ms);
/* Read-only standstill sampling and X-only stop result.
 * stop_verified is true ONLY following an actual Halt and all feedback checks.
 * feedback_ok alone is never proof of a completed stop. */
typedef struct
{
    bool feedback_ok;
    bool velocity_near_zero;
    bool position_stable;
    bool status_bit10;
    bool halt_attempted;
    bool quick_stop_attempted;
    bool quick_stop_tx_ok;
    bool stop_verified;
    uint16_t statusword;
    int32_t velocity;
    int32_t position_first;
    int32_t position_second;
} motion_x_stop_report_t;
bool Motion_XReadStopFeedback(motion_x_stop_report_t *report);
motion_x_stop_report_t Motion_GetLastXStopReport(void);
/* Same standstill observations for Z; stop_verified requires a successful
 * software Halt + feedback, never just static encoder feedback. */
bool Motion_ZReadStopFeedback(motion_x_stop_report_t *report);
motion_x_stop_report_t Motion_GetLastZStopReport(void);

motion_result_t Motion_HaltAxis(
    axis_t *axis);

/* Diagnostics for the last Profile Position call. This is not motion authorization. */
typedef struct
{
    uint8_t stage;          /* See numbered stages in motion_control.c. */
    HAL_StatusTypeDef hal_status; /* Last CAN/SDO operation; HAL_OK=0. */
    int32_t position_error; /* target - actual, drive units. */
    int32_t velocity;       /* Signed 0x606C, drive units. */
    uint8_t samples_ok;     /* Number of successful completion samples (0..3). */
} motion_profile_diagnostic_t;
motion_profile_diagnostic_t Motion_GetLastProfileDiagnostic(void);

/* X-only timed Halt experiment. Starts a bounded profile move without waiting
 * for target completion, then issues the existing verified Halt.
 * This does not replace hardware E-stop or constitute a safety-rated stop. */
typedef struct
{
    uint32_t start_ms;
    uint32_t halt_request_ms;
    uint32_t stop_done_ms;
    int32_t start_position;
    int32_t target_position;
    int32_t stop_position;
    uint8_t stage;
    HAL_StatusTypeDef last_hal;
    bool halt_sent;
    bool stop_verified;
} motion_halt_test_report_t;
motion_result_t Motion_HaltTestX(
    int32_t target_position, uint32_t profile_velocity,
    uint32_t delay_ms, motion_halt_test_report_t *report);

/* Paired profile-position experiment. Diagnostics describe confirmed feedback;
 * a successful CAN enqueue alone never counts as a completed move or stop.
 * Always disabled in the ordinary Motion_lab_XZ_bench configuration. */
typedef struct
{
    uint8_t stage;
    HAL_StatusTypeDef hal_status;
    int32_t x_start, z_start;
    int32_t x_target, z_target;
    int32_t x_position, z_position;
    int32_t x_velocity, z_velocity;
    uint8_t x_samples_ok, z_samples_ok;
    bool x_halt_requested, z_halt_requested;
    bool x_stop_observed, z_stop_observed;
} motion_xz_report_t;
motion_result_t Motion_ProfilePositionXZ(
    int32_t dx, int32_t dz, uint32_t velocity, uint32_t timeout_ms,
    motion_xz_report_t *report);

motion_result_t Motion_ProfilePosition(
    axis_t *axis,
    int32_t target_position,
    uint32_t profile_velocity,
    uint32_t timeout_ms);
typedef struct
{
    uint32_t command_us;
    uint32_t ack_us;
    uint32_t first_motion_us;
    uint32_t target_reached_us;
    uint32_t settled_us;

    int32_t start_position;
    int32_t target_position;
    int32_t final_position;

    motion_result_t result;

} motion_timing_result_t;


motion_result_t Motion_ProfilePositionTimed(
    axis_t *axis,
    int32_t target_position,
    uint32_t profile_velocity,
    uint32_t timeout_ms,
    motion_timing_result_t *timing);
#endif
