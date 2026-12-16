/* csp_config.h — Compile-time cycle selection and derived hold counts. Owns supported period values; no driver configuration writes. */
#ifndef CSP_CONFIG_H
#define CSP_CONFIG_H

/* Compile-time CSP cycle-period configuration. */
#ifndef CSP_CYCLE_PERIOD_MS
#define CSP_CYCLE_PERIOD_MS 10U
#endif

#if CSP_CYCLE_PERIOD_MS != 10U && \
    CSP_CYCLE_PERIOD_MS != 5U && \
    CSP_CYCLE_PERIOD_MS != 2U && \
    CSP_CYCLE_PERIOD_MS != 1U
#error "Unsupported CSP cycle period"
#endif

#define CSP_CYCLE_PERIOD_US \
    (CSP_CYCLE_PERIOD_MS * 1000U)

#define CSP_BASELINE_PERIOD_MS 10U
#define CSP_HOLD_DURATION_MS 500U

#define CSP_HOLD_CYCLES \
    (CSP_HOLD_DURATION_MS / CSP_CYCLE_PERIOD_MS)

#define CSP_TOTAL_HOLD_CYCLES \
    (2U * CSP_HOLD_CYCLES)

#endif
