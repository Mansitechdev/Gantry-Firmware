/* csp_exchange.h — Transport-independent target/SYNC/feedback state sequencing and budgets. No CAN calls; production supplies observations. */
#ifndef CSP_EXCHANGE_H
#define CSP_EXCHANGE_H
#include <stdbool.h>
#include <stdint.h>
/* Offline exchange sequencing. The caller supplies coherent observations;
 * this module performs no CAN or drive operations. Time is monotonic ms. */
typedef enum { CX_QUEUE, CX_TX, CX_SYNC, CX_FEEDBACK, CX_DONE, CX_FAILED } cx_stage_t;
typedef struct {
    cx_stage_t stage;
    uint8_t mask, remaining, axis;
    uint32_t previous_cycle, start_ms, sync_ms;
} cx_state_t;
/* Initialize exchange with selected mask, prior cycle and time ms; false on invalid arguments. */
bool Cx_Begin(cx_state_t *s, uint8_t mask, uint32_t previous_cycle, uint32_t now);
/* Advance to waiting for target TX confirmation for expected axis at now ms; false on invalid state/deadline. */
bool Cx_Queued(cx_state_t *s, uint8_t axis, uint32_t now);
/* Accept matching target TX confirmation and advance to next target or SYNC; false on invalid state/deadline. */
bool Cx_Confirmed(cx_state_t *s, uint8_t axis, uint32_t now);
/* Accept exactly next completed cycle and start feedback phase at now ms; false on mismatch/deadline. */
bool Cx_SyncCompleted(cx_state_t *s, uint32_t cycle, uint32_t now);
/* Accept all required fresh feedback for matching cycle; false if incomplete or failed; check stage to distinguish. */
bool Cx_Feedback(cx_state_t *s, uint32_t cycle, uint8_t fresh_mask, uint32_t now);
/* Check current phase deadlines at now ms and supplied health; false latches failure. No CAN operation. */
bool Cx_Poll(cx_state_t *s, uint32_t now, bool healthy);
#endif
