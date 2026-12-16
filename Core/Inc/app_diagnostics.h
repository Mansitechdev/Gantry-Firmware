#ifndef APP_DIAGNOSTICS_H
#define APP_DIAGNOSTICS_H

#include "stm32f7xx_hal.h"
#include "axis.h"

/* Existing application feedback adapters and legacy read-only diagnostics. */
void CANopen_UpdateAxisFromTPDO1(axis_t *axis, CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data, uint32_t rx_dwt_timestamp, uint32_t rx_tick_ms);
void CANopen_UpdateAxisFromTPDO2(axis_t *axis, CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data, uint32_t rx_dwt_timestamp, uint32_t rx_tick_ms);
HAL_StatusTypeDef CANopen_SDO_ReadAndPrint(uint8_t node_id, uint16_t index,
    uint8_t subindex, uint32_t timeout_ms);
HAL_StatusTypeDef CANopen_VerifyPDOIds(uint8_t node_id);
HAL_StatusTypeDef CANopen_VerifyNodeReadOnly(uint8_t node_id);
HAL_StatusTypeDef CANopen_MeasureSDORTT(uint8_t node_id, uint16_t index,
    uint8_t subindex, uint32_t *rtt_us, uint32_t timeout_ms);
void CANopen_PrintExpectedIds(uint8_t node_id);
void CANopen_HandleSDOResponse(uint8_t node_id, CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data);
void CANopen_PrintCiA402State(uint16_t statusword);

#endif
