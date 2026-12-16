/* canopen_sdo.c — Expedited SDO reads/writes and reply matching. Uses dedicated response queue and CAN policy; confirmed write means response, not value readback. */
#include "canopen_sdo.h"
#include "can_driver.h"

/*
 * CAN1 is created by CubeMX in main.c.
 * We reuse the same CAN peripheral without changing its configuration.
 */
extern CAN_HandleTypeDef hcan1;

uint8_t CANopen_SDO_ResponseMatches(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    const CAN_RxHeaderTypeDef *rx_header,
    const uint8_t *rx_data)
{
    /* Validate pointers */
    if ((rx_header == NULL) || (rx_data == NULL))
    {
        return 0U;
    }

    /* Validate node ID */
    if ((node_id == 0U) || (node_id > 0x7FU))
    {
        return 0U;
    }

    /* Validate CAN frame type */
    if ((rx_header->IDE != CAN_ID_STD) ||
        (rx_header->RTR != CAN_RTR_DATA) ||
        (rx_header->DLC != 8U))
    {
        return 0U;
    }

    /* Validate response COB-ID */
    if (rx_header->StdId != (0x580U + node_id))
    {
        return 0U;
    }

    /* Validate object dictionary index */
    if (rx_data[1] != (uint8_t)(index & 0xFFU))
    {
        return 0U;
    }

    if (rx_data[2] != (uint8_t)((index >> 8) & 0xFFU))
    {
        return 0U;
    }

    /* Validate subindex */
    if (rx_data[3] != subindex)
    {
        return 0U;
    }

    return 1U;
}

uint8_t CANopen_SDO_IsAbort(
    const uint8_t *rx_data,
    uint32_t *abort_code)
{
    if (rx_data == NULL)
    {
        return 0U;
    }

    if (rx_data[0] != 0x80U)
    {
        return 0U;
    }

    if (abort_code != NULL)
    {
        *abort_code =
            ((uint32_t)rx_data[7] << 24) |
            ((uint32_t)rx_data[6] << 16) |
            ((uint32_t)rx_data[5] << 8)  |
            ((uint32_t)rx_data[4]);
    }

    return 1U;
}

HAL_StatusTypeDef CANopen_SDO_Read(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex)
{
    CAN_TxHeaderTypeDef tx_header = {0};
    uint8_t tx_data[8] = {0};
    uint32_t tx_mailbox;

    tx_header.StdId = 0x600 + node_id;
    tx_header.ExtId = 0;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.IDE = CAN_ID_STD;
    tx_header.DLC = 8;
    tx_header.TransmitGlobalTime = DISABLE;

    tx_data[0] = 0x40;
    tx_data[1] = index & 0xFF;
    tx_data[2] = (index >> 8) & 0xFF;
    tx_data[3] = subindex;

    return CAN_Driver_Transmit(
        &hcan1,
        &tx_header,
        tx_data,
        &tx_mailbox
    );
}


HAL_StatusTypeDef CANopen_SDO_Write8(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint8_t value)
{
    CAN_TxHeaderTypeDef tx_header = {0};
    uint8_t tx_data[8] = {0};
    uint32_t tx_mailbox;

    tx_header.StdId = 0x600 + node_id;
    tx_header.ExtId = 0;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.IDE = CAN_ID_STD;
    tx_header.DLC = 8;
    tx_header.TransmitGlobalTime = DISABLE;

    tx_data[0] = 0x2F;
    tx_data[1] = index & 0xFF;
    tx_data[2] = (index >> 8) & 0xFF;
    tx_data[3] = subindex;

    tx_data[4] = value;

    return CAN_Driver_Transmit(
        &hcan1,
        &tx_header,
        tx_data,
        &tx_mailbox
    );
}


HAL_StatusTypeDef CANopen_SDO_Write16(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint16_t value)
{
    CAN_TxHeaderTypeDef tx_header = {0};
    uint8_t tx_data[8] = {0};
    uint32_t tx_mailbox;

    tx_header.StdId = 0x600 + node_id;
    tx_header.ExtId = 0;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.IDE = CAN_ID_STD;
    tx_header.DLC = 8;
    tx_header.TransmitGlobalTime = DISABLE;

    tx_data[0] = 0x2B;
    tx_data[1] = index & 0xFF;
    tx_data[2] = (index >> 8) & 0xFF;
    tx_data[3] = subindex;

    tx_data[4] = value & 0xFF;
    tx_data[5] = (value >> 8) & 0xFF;

    return CAN_Driver_Transmit(
        &hcan1,
        &tx_header,
        tx_data,
        &tx_mailbox
    );
}


HAL_StatusTypeDef CANopen_SDO_Write32(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t value)
{
    CAN_TxHeaderTypeDef tx_header = {0};
    uint8_t tx_data[8] = {0};
    uint32_t tx_mailbox;

    tx_header.StdId = 0x600 + node_id;
    tx_header.ExtId = 0;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.IDE = CAN_ID_STD;
    tx_header.DLC = 8;
    tx_header.TransmitGlobalTime = DISABLE;

    tx_data[0] = 0x23;
    tx_data[1] = index & 0xFF;
    tx_data[2] = (index >> 8) & 0xFF;
    tx_data[3] = subindex;

    tx_data[4] = value & 0xFF;
    tx_data[5] = (value >> 8) & 0xFF;
    tx_data[6] = (value >> 16) & 0xFF;
    tx_data[7] = (value >> 24) & 0xFF;

    return CAN_Driver_Transmit(
        &hcan1,
        &tx_header,
        tx_data,
        &tx_mailbox
    );
}

HAL_StatusTypeDef CANopen_ReadStatusword(
    uint8_t node_id,
    uint16_t *statusword,
    uint32_t timeout_ms)
{
    can_driver_rx_frame_t frame;
    uint32_t start_time = HAL_GetTick();

    if (CANopen_SDO_Read(node_id, 0x6041, 0x00) != HAL_OK)
    {
        return HAL_ERROR;
    }

    while ((HAL_GetTick() - start_time) < timeout_ms)
    {
        CAN_Driver_ServiceRx();
        if (CAN_Driver_PopSDOResponse(&frame))
        {
            if (CANopen_SDO_ResponseMatches(
                    node_id,
                    0x6041,
                    0x00,
                    &frame.header,
                    frame.data))
            {
                if (CANopen_SDO_IsAbort(frame.data, NULL))
                {
                    return HAL_ERROR;
                }

                if (frame.data[0] == 0x4B)
                {
                    *statusword =
                        ((uint16_t)frame.data[5] << 8) |
                        frame.data[4];

                    return HAL_OK;
                }
            }
        }
    }

    return HAL_TIMEOUT;
}

HAL_StatusTypeDef CANopen_ReadU8(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint8_t *value,
    uint32_t timeout_ms)
{
    can_driver_rx_frame_t frame;
    uint32_t start_time = HAL_GetTick();

    if (CANopen_SDO_Read(node_id, index, subindex) != HAL_OK)
    {
        return HAL_ERROR;
    }

    while ((HAL_GetTick() - start_time) < timeout_ms)
    {
        CAN_Driver_ServiceRx();
        if (CAN_Driver_PopSDOResponse(&frame))
        {
            if (CANopen_SDO_ResponseMatches(
                    node_id,
                    index,
                    subindex,
                    &frame.header,
                    frame.data))
            {
                if (CANopen_SDO_IsAbort(frame.data, NULL))
                {
                    return HAL_ERROR;
                }

                if (frame.data[0] == 0x4F)
                {
                    *value = frame.data[4];
                    return HAL_OK;
                }
            }
        }
    }

    return HAL_TIMEOUT;
}

HAL_StatusTypeDef CANopen_ReadU16(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint16_t *value,
    uint32_t timeout_ms)
{
    can_driver_rx_frame_t frame;
    uint32_t start_time = HAL_GetTick();

    if (value == NULL)
        return HAL_ERROR;
    if (CANopen_SDO_Read(node_id, index, subindex) != HAL_OK)
        return HAL_ERROR;

    while ((HAL_GetTick() - start_time) < timeout_ms)
    {
        CAN_Driver_ServiceRx();
        if (CAN_Driver_PopSDOResponse(&frame))
        {
            if (!CANopen_SDO_ResponseMatches(node_id, index, subindex,
                    &frame.header, frame.data))
                continue;
            if (CANopen_SDO_IsAbort(frame.data, NULL))
                return HAL_ERROR;
            /* Expedited 2-byte upload response (unsigned16). */
            if (frame.data[0] == 0x4BU)
            {
                *value = (uint16_t)frame.data[4] |
                         ((uint16_t)frame.data[5] << 8);
                return HAL_OK;
            }
        }
    }
    return HAL_TIMEOUT;
}

HAL_StatusTypeDef CANopen_ReadU32(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t *value,
    uint32_t timeout_ms)
{
    can_driver_rx_frame_t frame;
    uint32_t start_time = HAL_GetTick();

    if (CANopen_SDO_Read(node_id, index, subindex) != HAL_OK)
    {
        return HAL_ERROR;
    }

    while ((HAL_GetTick() - start_time) < timeout_ms)
    {
        CAN_Driver_ServiceRx();
        if (CAN_Driver_PopSDOResponse(&frame))
        {
            if (CANopen_SDO_ResponseMatches(
                    node_id,
                    index,
                    subindex,
                    &frame.header,
                    frame.data))
            {
                if (CANopen_SDO_IsAbort(frame.data, NULL))
                {
                    return HAL_ERROR;
                }

                if (frame.data[0] == 0x43)
                {
                    *value =
                        ((uint32_t)frame.data[7] << 24) |
                        ((uint32_t)frame.data[6] << 16) |
                        ((uint32_t)frame.data[5] << 8)  |
                        ((uint32_t)frame.data[4]);

                    return HAL_OK;
                }
            }
        }
    }

    return HAL_TIMEOUT;
}


HAL_StatusTypeDef CANopen_SDO_Write32Confirmed(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t value,
    uint32_t timeout_ms)
{
    can_driver_rx_frame_t frame;
    uint32_t start_time = HAL_GetTick();

    if (CANopen_SDO_Write32(node_id, index, subindex, value) != HAL_OK)
        return HAL_ERROR;

    while ((HAL_GetTick() - start_time) < timeout_ms)
    {
        CAN_Driver_ServiceRx();
        if (CAN_Driver_PopSDOResponse(&frame))
        {
            if (!CANopen_SDO_ResponseMatches(
                    node_id, index, subindex,
                    &frame.header, frame.data))
                continue;

            if (CANopen_SDO_IsAbort(frame.data, NULL))
                return HAL_ERROR;

            if (frame.data[0] == 0x60U)
                return HAL_OK;
        }
    }

    return HAL_TIMEOUT;
}


HAL_StatusTypeDef CANopen_SDO_Write16Confirmed(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint16_t value,
    uint32_t timeout_ms)
{
    can_driver_rx_frame_t frame;
    uint32_t start_time = HAL_GetTick();

    if (CANopen_SDO_Write16(node_id, index, subindex, value) != HAL_OK)
        return HAL_ERROR;

    while ((HAL_GetTick() - start_time) < timeout_ms)
    {
        CAN_Driver_ServiceRx();
        if (CAN_Driver_PopSDOResponse(&frame))
        {
            if (!CANopen_SDO_ResponseMatches(
                    node_id, index, subindex,
                    &frame.header, frame.data))
                continue;

            if (CANopen_SDO_IsAbort(frame.data, NULL))
                return HAL_ERROR;

            if (frame.data[0] == 0x60U)
                return HAL_OK;
        }
    }

    return HAL_TIMEOUT;
}


HAL_StatusTypeDef CANopen_SDO_Write8Confirmed(
    uint8_t node_id, uint16_t index, uint8_t subindex,
    uint8_t value, uint32_t timeout_ms)
{
    can_driver_rx_frame_t frame;
    const uint32_t start = HAL_GetTick();
    if (CANopen_SDO_Write8(node_id, index, subindex, value) != HAL_OK)
        return HAL_ERROR;
    while ((HAL_GetTick() - start) < timeout_ms)
    {
        CAN_Driver_ServiceRx();
        if (!CAN_Driver_PopSDOResponse(&frame)) continue;
        if (!CANopen_SDO_ResponseMatches(node_id, index, subindex,
                                          &frame.header, frame.data)) continue;
        if (CANopen_SDO_IsAbort(frame.data, NULL)) return HAL_ERROR;
        if (frame.data[0] == 0x60U) return HAL_OK;
    }
    return HAL_TIMEOUT;
}
