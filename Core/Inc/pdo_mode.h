#ifndef PDO_MODE_H
#define PDO_MODE_H
#include "axis.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum { PDO_MODE_UNKNOWN = 0, PDO_MODE_PP = 1, PDO_MODE_CSP = 8 } pdo_mode_t;
typedef struct {
    uint8_t stage, node, subindex;
    uint16_t index;
    uint32_t expected, observed;
    bool may_have_changed;
} pdo_mode_diag_t;
/* Both axes must be disarmed, stationary and power-stage-off. A failure
 * may leave a partially changed configuration: no implicit rollback. */
bool PdoMode_Configure(axis_t *x, axis_t *z, pdo_mode_t mode,
                       uint32_t (*epoch)(void), pdo_mode_diag_t *diag);
/* Read-only operational-state verification before starting idle SYNC. */
bool PdoMode_Verify(axis_t *x, axis_t *z, pdo_mode_t mode,
                    uint32_t (*epoch)(void), pdo_mode_diag_t *diag);
#endif
