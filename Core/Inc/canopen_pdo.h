/* canopen_pdo.h — PDO encoding/decoding and legacy TPDO configuration helpers. Depends on CAN transport, SDO and NMT; current paired PDO transaction is owned by pdo_mode. */
#ifndef CANOPEN_PDO_H
#define CANOPEN_PDO_H

#include "stm32f7xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include "axis.h"

typedef enum
{
    CANOPEN_TPDO_SYNC_STATE_IDLE = 0,
    CANOPEN_TPDO_SYNC_STATE_REQUEST_PREOP,
    CANOPEN_TPDO_SYNC_STATE_WAIT_PREOP,
    CANOPEN_TPDO_SYNC_STATE_READ_ORIGINAL,
    CANOPEN_TPDO_SYNC_STATE_APPLY,
    CANOPEN_TPDO_SYNC_STATE_REQUEST_OPERATIONAL,
    CANOPEN_TPDO_SYNC_STATE_WAIT_OPERATIONAL,
	CANOPEN_TPDO_SYNC_STATE_READY,

	CANOPEN_TPDO_SYNC_STATE_RESTORE_REQUEST_PREOP,
	CANOPEN_TPDO_SYNC_STATE_RESTORE_WAIT_PREOP,
	CANOPEN_TPDO_SYNC_STATE_RESTORE,
	CANOPEN_TPDO_SYNC_STATE_RESTORE_REQUEST_OPERATIONAL,
	CANOPEN_TPDO_SYNC_STATE_RESTORE_WAIT_OPERATIONAL,

	CANOPEN_TPDO_SYNC_STATE_ERROR

} canopen_tpdo_sync_state_t;
typedef struct
{
    uint8_t node_id;

    uint8_t original_tpdo1_type;
    uint8_t original_tpdo2_type;

    bool tpdo1_original_valid;
    bool tpdo2_original_valid;

    bool synchronous_configured;

    canopen_tpdo_sync_state_t state;

    uint32_t state_entered_ms;

    bool requested;
    bool error;

} canopen_tpdo_sync_config_t;

/* Initialize caller-owned legacy config for node; no CAN write. Requires valid config pointer. */
void CANopen_TPDOSyncConfig_Init(
    canopen_tpdo_sync_config_t *config,
    uint8_t node_id);
/* Request restoration from legacy READY state using current tick ms; returns HAL status, not completion. */
HAL_StatusTypeDef CANopen_TPDOSyncConfig_RequestRestore(
    canopen_tpdo_sync_config_t *config,
    uint32_t now_ms);
/* Advance legacy config state with matching axis, current tick and timeout ms; returns HAL status. Existing policy and NMT guards still apply. */
HAL_StatusTypeDef CANopen_TPDOSyncConfig_Process(
    canopen_tpdo_sync_config_t *config,
    axis_t *axis,
    uint32_t now_ms,
    uint32_t timeout_ms);
/* Request legacy TPDO sync setup from IDLE, with current tick ms; returns HAL status, not completion. */
HAL_StatusTypeDef CANopen_TPDOSyncConfig_Request(
    canopen_tpdo_sync_config_t *config,
    uint32_t now_ms);
/* Apply legacy synchronous TPDO types for config with timeout ms; returns HAL status. Requires valid configuration and existing write permission. */
HAL_StatusTypeDef CANopen_TPDOSyncConfig_Apply(
    canopen_tpdo_sync_config_t *config,
    uint32_t timeout_ms);

/* Restore saved legacy TPDO transmission types; timeout ms, HAL status. Requires valid saved types and existing write permission. */
HAL_StatusTypeDef CANopen_TPDOSyncConfig_Restore(
    canopen_tpdo_sync_config_t *config,
    uint32_t timeout_ms);

/* Read and save legacy TPDO types in config; timeout ms, HAL status. Requires initialized communication. */
HAL_StatusTypeDef CANopen_TPDOSyncConfig_ReadOriginal(
    canopen_tpdo_sync_config_t *config,
    uint32_t timeout_ms);

/* Encode controlword, mode and submode for COB-ID; HAL status of guarded enqueue, not drive acceptance. */
HAL_StatusTypeDef CANopen_SendRPDO1(
    uint16_t cob_id,
    uint16_t controlword,
    int8_t mode,
    uint32_t drive_submode
);
/* Request a controlled Quick Stop after checking drive configuration. */
/* Read mode/submode and request guarded PP Quick Stop for known axis; return HAL status, not standstill proof. */
HAL_StatusTypeDef CANopen_RequestQuickStopChecked(
    const axis_t *axis);
/* Set TPDO type for node/number and read back into output; timeout ms, HAL status. Requires existing configuration authorization. */
HAL_StatusTypeDef CANopen_SetTPDOTransmissionType(
    uint8_t node_id,
    uint8_t tpdo_number,
    uint8_t transmission_type,
    uint8_t *readback_type,
    uint32_t timeout_ms);
/* Read transmission type for node/TPDO number into output; timeout ms, HAL status. */
HAL_StatusTypeDef CANopen_ReadTPDOTransmissionType(
    uint8_t node_id,
    uint8_t tpdo_number,
    uint8_t *transmission_type,
    uint32_t timeout_ms);
/* Encode target position and profile velocity for COB-ID; return guarded enqueue status, not applied motion. */
HAL_StatusTypeDef CANopen_SendRPDO2(
    uint16_t cob_id,
    int32_t target_position,
    uint32_t profile_velocity
);

/* Validate expected COB-ID/header/data and decode statusword/mode outputs; nonzero if accepted. */
uint8_t CANopen_DecodeTPDO1(
    uint16_t expected_cob_id,
    const CAN_RxHeaderTypeDef *rx_header,
    const uint8_t *rx_data,
    uint16_t *statusword,
    int8_t *mode
);

/* Validate expected COB-ID/header/data and decode actual position output; nonzero if accepted. */
uint8_t CANopen_DecodeTPDO2(
    uint16_t expected_cob_id,
    const CAN_RxHeaderTypeDef *rx_header,
    const uint8_t *rx_data,
    int32_t *actual_position
);

#endif
