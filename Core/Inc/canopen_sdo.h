#ifndef CANOPEN_SDO_H
#define CANOPEN_SDO_H

#include "stm32f7xx_hal.h"
#include <stdint.h>

HAL_StatusTypeDef CANopen_SDO_Read(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex
);

HAL_StatusTypeDef CANopen_SDO_Write8(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint8_t value
);

HAL_StatusTypeDef CANopen_SDO_Write16(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint16_t value
);

HAL_StatusTypeDef CANopen_SDO_Write32(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t value
);

HAL_StatusTypeDef CANopen_ReadU8(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint8_t *value,
    uint32_t timeout_ms
);

HAL_StatusTypeDef CANopen_ReadU16(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint16_t *value,
    uint32_t timeout_ms
);

HAL_StatusTypeDef CANopen_ReadU32(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t *value,
    uint32_t timeout_ms
);

HAL_StatusTypeDef CANopen_ReadStatusword(
    uint8_t node_id,
    uint16_t *statusword,
    uint32_t timeout_ms
);

uint8_t CANopen_SDO_ResponseMatches(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    const CAN_RxHeaderTypeDef *rx_header,
    const uint8_t *rx_data
);

uint8_t CANopen_SDO_IsAbort(
    const uint8_t *rx_data,
    uint32_t *abort_code
);


HAL_StatusTypeDef CANopen_SDO_Write8Confirmed(
    uint8_t node_id, uint16_t index, uint8_t subindex,
    uint8_t value, uint32_t timeout_ms);
HAL_StatusTypeDef CANopen_SDO_Write16Confirmed(
    uint8_t node_id, uint16_t index, uint8_t subindex,
    uint16_t value, uint32_t timeout_ms);
HAL_StatusTypeDef CANopen_SDO_Write32Confirmed(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t value,
    uint32_t timeout_ms);

#endif
