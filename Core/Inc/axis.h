/* axis.h — Axis identity, PDO identifiers and cached drive/session state. Owned jointly by application supervision and motion preparation; depends on CiA402 and app_config. */
#ifndef AXIS_H
#define AXIS_H

#include <stdint.h>
#include <stdbool.h>
#include "cia402.h"
#include "app_config.h"

#define AXIS_STAGE2A_CONFIGURED    0U

#define AXIS_RPDO1_COB_ID(node_id) (0x200U + (node_id))
#define AXIS_TPDO1_COB_ID(node_id) (0x180U + (node_id))
#define AXIS_RPDO2_COB_ID(node_id) (0x300U + (node_id))
#define AXIS_TPDO2_COB_ID(node_id) (0x280U + (node_id))

typedef struct
{
    uint8_t node_id;

    uint16_t rpdo1_cob_id;
    uint16_t rpdo2_cob_id;
    uint16_t tpdo1_cob_id;
    uint16_t tpdo2_cob_id;

    uint16_t statusword;
    cia402_state_t cia402_state;

    int8_t current_mode;
    int32_t actual_position;

    uint32_t heartbeat_last_seen_ms;

    uint8_t nmt_state;

    uint32_t latest_tpdo_ms;
    uint32_t tpdo1_last_seen_ms;
    bool tpdo1_valid, tpdo2_valid;
    uint32_t tpdo2_last_seen_ms;

    uint32_t tpdo1_rx_dwt;
    uint32_t tpdo2_rx_dwt;

    uint32_t drive_submode_0x3202;

    bool safety_gate_ok;
    /* Position reference status */
    bool homed;
    /* True only after the bench position reference has been validated. */
    bool bench_reference_validated;
    /* Runtime window; invalid at startup and after drive restart. */
    bool bench_window_valid;
    int32_t bench_min;
    int32_t bench_max;
    bool config_write_active; /* true only during a checked SDO transaction */
    bool fault_reset_active;  /* true only during the explicit clear sequence */
    bool csp_pdo_verified; /* Published only after a successful paired transaction. */
    int32_t csp_initial_target; /* Verified stationary target at enable. */
    bool prepared;
    int8_t requested_mode;
} axis_t;

#define AXIS_INIT(node)                      \
{                                            \
    .node_id = (node),                       \
    .rpdo1_cob_id = AXIS_RPDO1_COB_ID(node), \
    .rpdo2_cob_id = AXIS_RPDO2_COB_ID(node), \
    .tpdo1_cob_id = AXIS_TPDO1_COB_ID(node), \
    .tpdo2_cob_id = AXIS_TPDO2_COB_ID(node), \
    .statusword = 0U,                        \
    .cia402_state = CIA402_STATE_UNKNOWN,    \
    .current_mode = 0,                       \
    .actual_position = 0,                    \
    .heartbeat_last_seen_ms = 0U,            \
    .nmt_state = 0U,                         \
    .latest_tpdo_ms = 0U,                    \
    .tpdo2_last_seen_ms = 0U,                \
    .tpdo1_rx_dwt = 0U,                      \
    .tpdo2_rx_dwt = 0U,                      \
    .drive_submode_0x3202 = 0U,              \
    .safety_gate_ok = false,                 \
    .homed = false,                          \
    .bench_reference_validated = false       \
}


#endif
