#ifndef LAB_MOTION_LIMITS_H
#define LAB_MOTION_LIMITS_H
/* Values in drive units; physical scaling has not been verified. */
#ifndef MOTION_LAB_MAX_DELTA
#define MOTION_LAB_MAX_DELTA 50
#endif
#ifndef MOTION_LAB_MAX_VELOCITY
#define MOTION_LAB_MAX_VELOCITY 30U
#endif
#ifndef LAB_ACTUATION_APPROVED
#define LAB_ACTUATION_APPROVED 0U
#endif
/* Two-axis profile-position experiment. Defaults off; both axes must be
 * independently referenced, enabled, and supervised before any live test.
 * This is not a safety-rated synchronous motion controller. */
#ifndef LAB_XZ_COORDINATED_ENABLE
#define LAB_XZ_COORDINATED_ENABLE 0U
#endif
#if (LAB_XZ_COORDINATED_ENABLE != 0U) && (LAB_XZ_COORDINATED_ENABLE != 1U)
#error "LAB_XZ_COORDINATED_ENABLE must be 0 or 1"
#endif
#if (LAB_XZ_COORDINATED_ENABLE == 1U) && ((LAB_ACTUATION_APPROVED != 1U) || !defined(ENABLE_Z_MOTION) || (ENABLE_Z_MOTION != 1U))
#error "Live XZ requires separately approved actuation and ENABLE_Z_MOTION=1"
#endif
/* Independent X timed-Halt experiment. Disabled in every existing build.
 * Requires an independently verified E-stop and newly confirmed X window.
 * This is a non-safety-rated software experiment, not an emergency stop. */
#ifndef LAB_X_HALTTEST_ENABLE
#define LAB_X_HALTTEST_ENABLE 0U
#endif
#if (LAB_X_HALTTEST_ENABLE != 0U) && (LAB_X_HALTTEST_ENABLE != 1U)
#error "LAB_X_HALTTEST_ENABLE must be 0 or 1"
#endif
#if (LAB_X_HALTTEST_ENABLE == 1U) && (LAB_ACTUATION_APPROVED != 1U)
#error "Timed Halt requires a separately approved actuating build"
#endif
#if (LAB_X_HALTTEST_ENABLE == 1U) && defined(ENABLE_Z_MOTION) && (ENABLE_Z_MOTION != 0U)
#error "Timed X Halt experiment must not enable Z"
#endif
/* One-shot, X-only disabled-drive target write. Off unless separately reviewed. */
#ifndef LAB_X_TARGET_RECONCILE_ENABLE
#define LAB_X_TARGET_RECONCILE_ENABLE 0U
#endif
#if (LAB_X_TARGET_RECONCILE_ENABLE != 0U) && (LAB_ACTUATION_APPROVED != 0U)
#error "Target reconciliation and actuator enable must not coexist"
#endif
/* Current-session X-only manual bench window. Defaults deliberately invalid.
 * Do not fill these values using readings from an earlier drive power cycle.
 * These bounds are encoder units, not millimetres. */
#ifndef LAB_X_BENCH_WINDOW_CONFIRMED
#define LAB_X_BENCH_WINDOW_CONFIRMED 0U
#endif
#ifndef LAB_X_BENCH_MIN
#define LAB_X_BENCH_MIN 27
#endif
#ifndef LAB_X_BENCH_MAX
#define LAB_X_BENCH_MAX 67
#endif
#if (LAB_X_BENCH_WINDOW_CONFIRMED != 0U) && \
    (LAB_X_BENCH_WINDOW_CONFIRMED != 1U)
#error "LAB_X_BENCH_WINDOW_CONFIRMED must be 0 or 1"
#endif
#if (LAB_X_BENCH_WINDOW_CONFIRMED == 1U) && \
    (LAB_X_BENCH_MIN >= LAB_X_BENCH_MAX)
#error "Invalid manual X bench window"
#endif
/* Z preparation is an explicitly selected, non-actuating SDO-only build.
 * Never combine it with motion enable or an unvalidated Z travel envelope. */
#ifndef LAB_Z_PREP_WRITE_ENABLE
#define LAB_Z_PREP_WRITE_ENABLE 0U
#endif
#if (LAB_Z_PREP_WRITE_ENABLE != 0U) && (LAB_Z_PREP_WRITE_ENABLE != 1U)
#error "LAB_Z_PREP_WRITE_ENABLE must be 0 or 1"
#endif
#if (LAB_Z_PREP_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED != 0U)
#error "Z preparation writes may not coexist with actuation"
#endif
#if (LAB_Z_PREP_WRITE_ENABLE == 1U) && defined(ENABLE_Z_MOTION) && (ENABLE_Z_MOTION != 0U)
#error "Z preparation writes require ENABLE_Z_MOTION=0"
#endif
#ifndef LAB_PDO_TYPE_WRITE_ENABLE
#define LAB_PDO_TYPE_WRITE_ENABLE 0U
#endif
#if (LAB_PDO_TYPE_WRITE_ENABLE != 0U) && (LAB_PDO_TYPE_WRITE_ENABLE != 1U)
#error "LAB_PDO_TYPE_WRITE_ENABLE must be 0 or 1"
#endif
#if (LAB_PDO_TYPE_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED != 0U)
#error "PDO configuration writes may not coexist with actuation"
#endif
/* CSP interpolation-period SDO configuration, separated from all motion builds. */
#ifndef LAB_CSP_PERIOD_WRITE_ENABLE
#define LAB_CSP_PERIOD_WRITE_ENABLE 0U
#endif
#if (LAB_CSP_PERIOD_WRITE_ENABLE != 0U) && (LAB_CSP_PERIOD_WRITE_ENABLE != 1U)
#error "LAB_CSP_PERIOD_WRITE_ENABLE must be 0 or 1"
#endif
#if (LAB_CSP_PERIOD_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED != 0U)
#error "CSP period configuration must not coexist with actuation"
#endif
#if (LAB_CSP_PERIOD_WRITE_ENABLE == 1U) && defined(ENABLE_Z_MOTION) && (ENABLE_Z_MOTION != 0U)
#error "CSP period configuration requires ENABLE_Z_MOTION=0"
#endif
#if (LAB_CSP_PERIOD_WRITE_ENABLE == 1U) && (LAB_PDO_TYPE_WRITE_ENABLE == 1U)
#error "CSP period configuration must not coexist with PDO-type configuration"
#endif
/* Independent Z envelope. No position reference or safe travel assumption by default. */
#ifndef LAB_Z_WINDOW_CONFIRMED
#define LAB_Z_WINDOW_CONFIRMED 0U
#endif
#ifndef LAB_Z_BENCH_MIN
#define LAB_Z_BENCH_MIN 0
#endif
#ifndef LAB_Z_BENCH_MAX
#define LAB_Z_BENCH_MAX 0
#endif
#if (LAB_Z_WINDOW_CONFIRMED != 0U) && (LAB_Z_WINDOW_CONFIRMED != 1U)
#error "LAB_Z_WINDOW_CONFIRMED must be 0 or 1"
#endif
#if (LAB_Z_WINDOW_CONFIRMED == 1U) && (LAB_Z_BENCH_MIN >= LAB_Z_BENCH_MAX)
#error "Invalid Z bench window"
#endif
#if (LAB_Z_PREP_WRITE_ENABLE == 1U) && (LAB_Z_WINDOW_CONFIRMED != 1U)
#error "Z preparation writes require a validated current-session Z window"
#endif
#if (LAB_XZ_COORDINATED_ENABLE == 1U) && \
    ((LAB_X_BENCH_WINDOW_CONFIRMED != 1U) || (LAB_Z_WINDOW_CONFIRMED != 1U))
#error "Live XZ requires independent confirmed X and Z windows"
#endif
/* Enabling Z in an actuating lab build requires a separately validated window. */
#if defined(ENABLE_Z_MOTION) && (ENABLE_Z_MOTION != 0U) && \
    (LAB_ACTUATION_APPROVED != 0U) && (LAB_Z_WINDOW_CONFIRMED != 1U)
#error "Cannot actuate Z without a validated Z window"
#endif
#if (LAB_ACTUATION_APPROVED != 0U) && \
    (LAB_X_BENCH_WINDOW_CONFIRMED != 1U)
#error "Do not compile actuating firmware without a verified current-session X bench window"
#endif
#if (MOTION_LAB_MAX_DELTA <= 0) || (MOTION_LAB_MAX_DELTA > 250)
#error "MOTION_LAB_MAX_DELTA must be 1..250"
#endif
#if (MOTION_LAB_MAX_VELOCITY == 0) || (MOTION_LAB_MAX_VELOCITY > 30)
#error "MOTION_LAB_MAX_VELOCITY must be 1..30"
#endif
#endif
