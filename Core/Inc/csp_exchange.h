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
bool Cx_Begin(cx_state_t *s, uint8_t mask, uint32_t previous_cycle, uint32_t now);
bool Cx_Queued(cx_state_t *s, uint8_t axis, uint32_t now);
bool Cx_Confirmed(cx_state_t *s, uint8_t axis, uint32_t now);
bool Cx_SyncCompleted(cx_state_t *s, uint32_t cycle, uint32_t now);
bool Cx_Feedback(cx_state_t *s, uint32_t cycle, uint8_t fresh_mask, uint32_t now);
bool Cx_Poll(cx_state_t *s, uint32_t now, bool healthy);
#endif
