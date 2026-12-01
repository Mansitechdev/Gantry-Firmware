/*
 * Host-side test wrapper for the production CAN authorization policy.
 * Not part of the STM32 firmware build.
 */
#include "../../Core/Src/can_driver.c"

bool Test_CAN_IsAllowed(
    const CAN_TxHeaderTypeDef *header,
    const uint8_t *data)
{
    return CAN_Driver_IsAllowed(header, data);
}
