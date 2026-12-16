/* motion_control.h — Per-axis authorization, preparation, CiA402 enable/clear, PP and guarded halt routines. Depends on application arming, CANopen and CAN policy. */
#ifndef MOTION_CONTROL_H
#define MOTION_CONTROL_H

#include "stm32f7xx_hal.h"
#include "axis.h"
#include <stdbool.h>

/* Global motion safety permission check */
/* Check known axis, global arm, operational NMT, valid reference/window and no auth fault; true is a prerequisite, not stand-alone motion approval. */
bool Motion_IsPermitted(const axis_t *axis);
/* Return application-owned arm flag; does not read hardware or imply torque state. */
bool Motion_IsSystemArmed(void);
typedef enum
{
    MOTION_AUTH_DISABLED = 0,
    MOTION_AUTH_INITIALIZING,
    MOTION_AUTH_READY,
    MOTION_AUTH_MOVING,
    MOTION_AUTH_FAULT
} motion_auth_state_t;
/* Test X position against validated runtime bounds; false when invalid. */
bool Motion_XBenchWindowContains(int32_t position);
/* Test Z position against validated runtime bounds; false when invalid. */
bool Motion_ZBenchWindowContains(int32_t position);
/* Test known axis and position against usable configured runtime window; no motion or drive-limit proof. */
bool Motion_BenchWindowContains(const axis_t *axis, int32_t position);
/* Return software authorization enum for known axis; unknown defaults disabled. */
motion_auth_state_t Motion_GetAuthState(const axis_t *axis);
/* Return per-axis scoped enable flag; false for unknown axis. */
bool Motion_IsEnableSequenceActive(const axis_t *axis);
/* Enter INITIALIZING from DISABLED for permitted axis; true if accepted; movement gate stays closed. */
bool Motion_AuthBeginInitialization(axis_t *axis);
/* Latch software fault for known axis and close preparation/write/enable/motion scopes; no drive stop certification. */
void Motion_AuthFault(axis_t *axis);
/* Revoke authorization/scopes for known axis without clearing latched fault; does not remove holding torque. */
void Motion_AuthDisable(axis_t *axis);

/*
 * Identify a configured axis for a fault-response stop.
 * This grants no permission to move or transmit CAN frames.
 */
/* Return true only for the two configured axis instances. */
bool Motion_IsKnownAxis(const axis_t *axis);

typedef enum
{
    MOTION_RESULT_OK = 0,
    MOTION_RESULT_TIMEOUT,
    MOTION_RESULT_DRIVE_FAULT,
    MOTION_RESULT_COMM_ERROR
} motion_result_t;

/* Poll known axis for expected CiA402 state using timeout ms; return motion result; needs live CAN. */
motion_result_t Motion_WaitForState(
    axis_t *axis,
    cia402_state_t expected_state,
    uint32_t timeout_ms);

/* Poll axis statusword mask for desired bit state with timeout ms; return motion result; needs live CAN. */
motion_result_t Motion_WaitStatuswordBit(
    axis_t *axis,
    uint16_t mask,
    uint8_t expected_set,
    uint32_t timeout_ms);
/* Reconcile stationary target and verify bounded configuration for initializing axis; return motion result; existing guards required. */
motion_result_t Motion_PrepareAxis(axis_t *axis);
/* Clear authorization/drive fault through existing checked path for axis; return motion result; disarmed and existing physical prerequisites required. */
motion_result_t Motion_ClearFault(axis_t *axis);
/* Prepare and enable axis in checked mode/submode with timeout ms; return motion result. Called for PP or internally during CSP startup; no standalone CSP console enable. */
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
/* Sample stationary feedback for X into report; true if feedback checks pass. Does not request stop. */
bool Motion_XReadStopFeedback(motion_x_stop_report_t *report);
/* Return last X software stop report by value; not physical safety evidence. */
motion_x_stop_report_t Motion_GetLastXStopReport(void);
/* Same standstill observations for Z; stop_verified requires a successful
 * software Halt + feedback, never just static encoder feedback. */
/* Sample stationary feedback for Z into report; true if feedback checks pass. Does not request stop. */
bool Motion_ZReadStopFeedback(motion_x_stop_report_t *report);
/* Return last Z software stop report by value; not physical safety evidence. */
motion_x_stop_report_t Motion_GetLastZStopReport(void);

/* Request existing guarded halt for known axis and check feedback; return motion result; not emergency-stop certification. */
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
/* Return last PP stage, HAL status and completion metrics by value. */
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
/* Run existing guarded X-only timed halt experiment with target, drive velocity, delay ms and report output; return motion result. */
motion_result_t Motion_HaltTestX(
    int32_t target_position, uint32_t profile_velocity,
    uint32_t delay_ms, motion_halt_test_report_t *report);

/* Paired profile-position experiment. Diagnostics describe confirmed feedback;
 * a successful CAN enqueue alone never counts as a completed move or stop.
 * Existing authorization and build policy apply. */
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
/* Run bounded paired PP relative deltas at drive velocity and timeout ms; fill report and return motion result; existing authorization required. */
motion_result_t Motion_ProfilePositionXZ(
    int32_t dx, int32_t dz, uint32_t velocity, uint32_t timeout_ms,
    motion_xz_report_t *report);

/* Run authorized PP absolute target at drive-specific velocity and timeout ms; return motion result; caller owns checked motion gate. */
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


/* Retained unavailable legacy timing API; current implementation returns communication error and clears supplied report, no movement. */
motion_result_t Motion_ProfilePositionTimed(
    axis_t *axis,
    int32_t target_position,
    uint32_t profile_velocity,
    uint32_t timeout_ms,
    motion_timing_result_t *timing);
#endif
