#include "canopen_nmt.h"
#include "can_driver.h"

extern CAN_HandleTypeDef hcan1;

HAL_StatusTypeDef CANopen_NMT_Send(
    uint8_t node_id,
    canopen_nmt_command_t command)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[2] = {0};
    uint32_t mailbox = 0U;

    /*
     * Node ID 0 is legal for NMT and means
     * "all nodes", so do not reject it here.
     */

    header.StdId = 0x000U;
    header.ExtId = 0U;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 2U;
    header.TransmitGlobalTime = DISABLE;

    data[0] = (uint8_t)command;
    data[1] = node_id;

    return CAN_Driver_Transmit(
        &hcan1,
        &header,
        data,
        &mailbox
    );
}
