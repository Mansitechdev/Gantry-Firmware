/* app_config.h — Compile-time constants and policy limits. Owns tunable application values, not hardware clock setup. Depends on csp_config.h. */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* Central application settings. CubeMX owns hardware clock and CAN timing. */
#include "csp_config.h"

/* Hardware identity (reference values from Timer_Test.ioc, not clock overrides). */
#define APP_CORE_CLOCK_HZ 96000000UL  /* STM32 configured core clock, Hz. */
#define APP_CAN_BITRATE_BPS 1000000UL  /* CAN1 nominal bitrate, bit/s. */
#define APP_X_NODE_ID 1U              /* Physical X CANopen node. */
#define APP_Z_NODE_ID 3U              /* Physical Z CANopen node. */
/* Legacy X1/X2 inventory: distinct from the physical X/Z application mapping. */
#define AXIS_X1_EXPECTED_NODE_ID 1U /* Legacy expected X1 node. */
#define AXIS_X2_EXPECTED_NODE_ID 2U /* Legacy expected X2 node. */
#define AXIS_X2_CURRENT_NODE_ID 1U /* Legacy observed X2 node. */
#define APP_SDO_REQUEST_COB_ID(node) (0x600U + (node))
#define APP_HEARTBEAT_COB_ID(node) (0x700U + (node))

/* Relative PP/CSP displacement limits; selected lab build overrides delta to 250.
 * Default 50 and hard cap 250 are intentionally preserved. PP velocity is in
 * drive-specific velocity units; this is not physical position units/s. */
#ifndef MOTION_LAB_MAX_DELTA
#define MOTION_LAB_MAX_DELTA 50
#endif
#ifndef MOTION_LAB_MAX_VELOCITY
#define MOTION_LAB_MAX_VELOCITY 30U
#endif
#if (MOTION_LAB_MAX_DELTA <= 0) || (MOTION_LAB_MAX_DELTA > 250)
#error "MOTION_LAB_MAX_DELTA must be 1..250"
#endif
#if (MOTION_LAB_MAX_VELOCITY == 0) || (MOTION_LAB_MAX_VELOCITY > 30)
#error "MOTION_LAB_MAX_VELOCITY must be 1..30"
#endif

/* CSP generator and supervision. Preserve the existing fixed-point arithmetic. */
#define CSP_SCALE 10U                  /* Tenths per drive position unit. */
#define CSP_STEP_MAX_TENTHS 3U         /* Tenths per baseline 10 ms; 30 units/s. */
#define CSP_FEEDBACK_MAX_AGE_MS 20U     /* Existing coarse age ceiling, ms. */
/* Current-cycle validation remains separately derived from CSP_CYCLE_PERIOD_MS. */
#define CSP_FOLLOW_MAX 20U              /* Maximum individual error, position units. */
#define CSP_AXIS_ERROR_MAX 10U          /* Maximum signed axis-error difference, position units. */
#define CSP_POLL_ITERATIONS_MAX 1000000U /* Secondary polling cap, iterations. */

/* Independent software budgets: retain the existing values and ownership.
 * These are not safety-rated stopping deadlines. */
#define CSP_STARTUP_REVIEW_BUDGET_MS 1000U /* Startup review, ms. */
#define CSP_STOP_REVIEW_BUDGET_MS 1000U    /* Read-only stop observation, ms. */
/* Exchange-model budgets are not scheduler deadlines; target-before-SYNC
 * remains independently enforced. */
#define CX_TARGET_BUDGET_MS 8U             /* Host exchange target phase, ms. */
#define CX_SYNC_BUDGET_MS 12U              /* Host exchange SYNC phase, ms. */
#define CX_FEEDBACK_BUDGET_MS 8U           /* Host exchange feedback phase, ms. */
#define PDO_TIMEOUT_MS 300U                /* PDO configuration SDO budget, ms. */
/* Drive heartbeats are configured for 10 s; transaction freshness and
 * NMT waits cover more than one heartbeat interval. */
#define HB_FRESH_MS 25000U                 /* PDO transaction heartbeat age, ms. */
#define NMT_TIMEOUT_MS 25000U              /* PDO transaction NMT wait, ms. */
#define SYNC_GROUP_HEARTBEAT_TIMEOUT_MS 1500U /* Legacy group heartbeat timeout, ms. */
#define SYNC_GROUP_FEEDBACK_TIMEOUT_MS 500U   /* Legacy group feedback timeout, ms. */
#define CONSOLE_HEARTBEAT_TIMEOUT_MS 25000U /* Console heartbeat age, ms. */
#define CONSOLE_NMT_WAIT_MS 1500U           /* Console NMT wait, ms. */
#define CONSOLE_DRIVE_READ_TIMEOUT_MS 200U  /* Console drive-state SDO read, ms. */
#define PP_MOVE_TIMEOUT_FLOOR_MS 5000U     /* Console PP timeout floor, ms. */
#define PP_MOVE_TIMEOUT_MARGIN_MS 2000U    /* Existing PP timeout estimate margin, ms. */
#define PP_XZ_MAX_TIMEOUT_MS 30000U         /* Coordinated PP timeout ceiling, ms. */
#define CAN_DRIVER_TX_WAIT_MS 2U           /* Existing main-context TX queue wait, ms. */
#define CANOPEN_SYNC_DEFAULT_MS 20U         /* Idle/legacy scheduler period, ms. */

/* Buffer sizes. Existing sizes kept exactly. */
/* Best-effort UART echo: one short main-loop write per pass. */
#define CONSOLE_ECHO_RING_SIZE 128U /* Bytes; one slot reserved. */
#define CONSOLE_ECHO_BATCH_SIZE 8U  /* Bytes per main-loop pass. */
#define CONSOLE_ECHO_TIMEOUT_MS 2U  /* Maximum HAL echo TX wait, ms. */
#define CAN_DRIVER_RX_RING_SIZE 64U       /* RX frames. */
#define CAN_DRIVER_SDO_RING_SIZE 16U      /* SDO reply frames. */
#define TIMING_LOG_CAPACITY 2048U        /* Cycle records. */

/* Reference offsets are intentionally not defaulted: each command supplies
 * offsets relative to the physically validated current position. */
/* Build identification and existing production opt-in. */
#if CSP_CYCLE_PERIOD_MS == 10U
#define FIRMWARE_BUILD_NAME "lab-w16-csp-period10"
#elif CSP_CYCLE_PERIOD_MS == 5U
#define FIRMWARE_BUILD_NAME "lab-w16-csp-period5"
#elif CSP_CYCLE_PERIOD_MS == 2U
#define FIRMWARE_BUILD_NAME "lab-w16-csp-period2"
#elif CSP_CYCLE_PERIOD_MS == 1U
#define FIRMWARE_BUILD_NAME "lab-w16-csp-period1"
#endif
/* Review build: production commands stay locked until supervised safety review. */
#ifndef CSP_PRODUCTION_ENABLE
#define CSP_PRODUCTION_ENABLE 0
#endif
#if CSP_PRODUCTION_ENABLE != 0 && CSP_PRODUCTION_ENABLE != 1
#error "CSP_PRODUCTION_ENABLE must be 0 or 1"
#endif
#endif
