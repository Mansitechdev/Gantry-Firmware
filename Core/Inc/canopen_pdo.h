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

void CANopen_TPDOSyncConfig_Init(
    canopen_tpdo_sync_config_t *config,
    uint8_t node_id);
HAL_StatusTypeDef CANopen_TPDOSyncConfig_RequestRestore(
    canopen_tpdo_sync_config_t *config,
    uint32_t now_ms);
HAL_StatusTypeDef CANopen_TPDOSyncConfig_Process(
    canopen_tpdo_sync_config_t *config,
    axis_t *axis,
    uint32_t now_ms,
    uint32_t timeout_ms);
HAL_StatusTypeDef CANopen_TPDOSyncConfig_Request(
    canopen_tpdo_sync_config_t *config,
    uint32_t now_ms);
HAL_StatusTypeDef CANopen_TPDOSyncConfig_Apply(
    canopen_tpdo_sync_config_t *config,
    uint32_t timeout_ms);

HAL_StatusTypeDef CANopen_TPDOSyncConfig_Restore(
    canopen_tpdo_sync_config_t *config,
    uint32_t timeout_ms);

HAL_StatusTypeDef CANopen_TPDOSyncConfig_ReadOriginal(
    canopen_tpdo_sync_config_t *config,
    uint32_t timeout_ms);

HAL_StatusTypeDef CANopen_SendRPDO1(
    uint16_t cob_id,
    uint16_t controlword,
    int8_t mode,
    uint32_t drive_submode
);
/* Request a controlled Quick Stop after checking drive configuration. */
HAL_StatusTypeDef CANopen_RequestQuickStopChecked(
    const axis_t *axis);
HAL_StatusTypeDef CANopen_SetTPDOTransmissionType(
    uint8_t node_id,
    uint8_t tpdo_number,
    uint8_t transmission_type,
    uint8_t *readback_type,
    uint32_t timeout_ms);
HAL_StatusTypeDef CANopen_ReadTPDOTransmissionType(
    uint8_t node_id,
    uint8_t tpdo_number,
    uint8_t *transmission_type,
    uint32_t timeout_ms);
HAL_StatusTypeDef CANopen_SendRPDO2(
    uint16_t cob_id,
    int32_t target_position,
    uint32_t profile_velocity
);

uint8_t CANopen_DecodeTPDO1(
    uint16_t expected_cob_id,
    const CAN_RxHeaderTypeDef *rx_header,
    const uint8_t *rx_data,
    uint16_t *statusword,
    int8_t *mode
);

uint8_t CANopen_DecodeTPDO2(
    uint16_t expected_cob_id,
    const CAN_RxHeaderTypeDef *rx_header,
    const uint8_t *rx_data,
    int32_t *actual_position
);

#endif
