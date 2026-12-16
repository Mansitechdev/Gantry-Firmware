/* app_diagnostics.h — Read-only SDO diagnostics, feedback decoding and legacy UART diagnostic helpers. Depends on HAL, PDO/SDO and axis cache. */
#ifndef APP_DIAGNOSTICS_H
#define APP_DIAGNOSTICS_H

#include "stm32f7xx_hal.h"
#include "axis.h"

/* Existing application feedback adapters and legacy read-only diagnostics. */
/* Decode matching PDO header/data into axis status/mode and timestamp cache; caller supplies DWT and ms arrival time. */
void CANopen_UpdateAxisFromTPDO1(axis_t *axis, CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data, uint32_t rx_dwt_timestamp, uint32_t rx_tick_ms);
/* Decode matching PDO header/data into axis position and timestamp cache; caller supplies DWT and ms arrival time. */
void CANopen_UpdateAxisFromTPDO2(axis_t *axis, CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data, uint32_t rx_dwt_timestamp, uint32_t rx_tick_ms);
/* Read object from node/index/subindex and print response; timeout ms, HAL status. Thread-context diagnostic. */
HAL_StatusTypeDef CANopen_SDO_ReadAndPrint(uint8_t node_id, uint16_t index,
    uint8_t subindex, uint32_t timeout_ms);
/* Read PDO identifiers for node and report comparison; return HAL status. No configuration writes. */
HAL_StatusTypeDef CANopen_VerifyPDOIds(uint8_t node_id);
/* Read node state/inventory and report diagnostic; HAL status. No writes or enable requests. */
HAL_StatusTypeDef CANopen_VerifyNodeReadOnly(uint8_t node_id);
/* Measure SDO request-to-response round trip for selected object; output microseconds and HAL status. */
HAL_StatusTypeDef CANopen_MeasureSDORTT(uint8_t node_id, uint16_t index,
    uint8_t subindex, uint32_t *rtt_us, uint32_t timeout_ms);
/* Print expected identifiers for supplied node; no CAN write. */
void CANopen_PrintExpectedIds(uint8_t node_id);
/* Print/decode supplied node response header and payload; caller supplies received frame. */
void CANopen_HandleSDOResponse(uint8_t node_id, CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data);
/* Print human-readable CiA402 statusword interpretation. */
void CANopen_PrintCiA402State(uint16_t statusword);

#endif
