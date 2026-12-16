/* canopen_sdo.h — Expedited SDO reads/writes and reply matching. Uses dedicated response queue and CAN policy; confirmed write means response, not value readback. */
#ifndef CANOPEN_SDO_H
#define CANOPEN_SDO_H

#include "stm32f7xx_hal.h"
#include <stdint.h>

/* Enqueue expedited upload request for node/index/subindex; HAL status, not response confirmation. */
HAL_StatusTypeDef CANopen_SDO_Read(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex
);

/* Enqueue 8-bit expedited download for node/index/subindex/value; HAL status, not confirmation; policy still applies. */
HAL_StatusTypeDef CANopen_SDO_Write8(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint8_t value
);

/* Enqueue 16-bit expedited download for node/index/subindex/value; HAL status, not confirmation; policy still applies. */
HAL_StatusTypeDef CANopen_SDO_Write16(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint16_t value
);

/* Enqueue 32-bit expedited download for node/index/subindex/value; HAL status, not confirmation; policy still applies. */
HAL_StatusTypeDef CANopen_SDO_Write32(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t value
);

/* Read unsigned 8-bit object into value with timeout ms; HAL status. Requires live CAN and writable output. */
HAL_StatusTypeDef CANopen_ReadU8(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint8_t *value,
    uint32_t timeout_ms
);

/* Read unsigned 16-bit object into value with timeout ms; HAL status. Requires live CAN and writable output. */
HAL_StatusTypeDef CANopen_ReadU16(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint16_t *value,
    uint32_t timeout_ms
);

/* Read object into 32-bit output with timeout ms; HAL status. Requires live CAN and writable output. */
HAL_StatusTypeDef CANopen_ReadU32(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t *value,
    uint32_t timeout_ms
);

/* Read CiA402 statusword from node into output; timeout ms, HAL status. Requires live CAN. */
HAL_StatusTypeDef CANopen_ReadStatusword(
    uint8_t node_id,
    uint16_t *statusword,
    uint32_t timeout_ms
);

/* Check node/index/subindex against supplied response header/data; nonzero if matched. Requires valid frame inputs. */
uint8_t CANopen_SDO_ResponseMatches(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    const CAN_RxHeaderTypeDef *rx_header,
    const uint8_t *rx_data
);

/* Decode SDO abort from supplied payload into abort_code; nonzero for abort. Requires valid data. */
uint8_t CANopen_SDO_IsAbort(
    const uint8_t *rx_data,
    uint32_t *abort_code
);


/* Write 8-bit object and wait for matching confirmation within timeout ms; HAL status. Caller owns write authorization and required readback. */
HAL_StatusTypeDef CANopen_SDO_Write8Confirmed(
    uint8_t node_id, uint16_t index, uint8_t subindex,
    uint8_t value, uint32_t timeout_ms);
/* Write 16-bit object and wait for matching confirmation within timeout ms; HAL status. Caller owns write authorization and required readback. */
HAL_StatusTypeDef CANopen_SDO_Write16Confirmed(
    uint8_t node_id, uint16_t index, uint8_t subindex,
    uint16_t value, uint32_t timeout_ms);
/* Write 32-bit object and wait for matching confirmation within timeout ms; HAL status. Caller owns write authorization and required readback. */
HAL_StatusTypeDef CANopen_SDO_Write32Confirmed(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t value,
    uint32_t timeout_ms);

#endif
