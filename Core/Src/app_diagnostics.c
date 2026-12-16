/* app_diagnostics.c — Read-only SDO diagnostics, feedback decoding and legacy UART diagnostic helpers. Depends on HAL, PDO/SDO and axis cache. */
/* Application feedback adapters and legacy read-only CANopen diagnostics.
 * Moved from main.c without changing their implementations. */
#include "app_diagnostics.h"
#include "app_config.h"
#include "can_driver.h"
#include "canopen_sdo.h"
#include "canopen_pdo.h"
#include "cia402.h"
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart3;
extern CAN_RxHeaderTypeDef RxHeader;
extern uint8_t RxData[8];

HAL_StatusTypeDef CANopen_SDO_ReadAndPrint(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t timeout_ms)
{
    uint32_t start_time = HAL_GetTick();
    can_driver_rx_frame_t rx_frame;

    /* Validate node ID */
    if ((node_id == 0U) || (node_id > 0x7FU))
    {
        return HAL_ERROR;
    }

    /* Send SDO upload request */
    if (CANopen_SDO_Read(node_id, index, subindex) != HAL_OK)
    {
        return HAL_ERROR;
    }

    while ((HAL_GetTick() - start_time) < timeout_ms)
    {
        if (!CAN_Driver_PopSDOResponse(&rx_frame))
        {
            continue;
        }

        /* Validate response frame */
        if (!CANopen_SDO_ResponseMatches(
                node_id,
                index,
                subindex,
                &rx_frame.header,
                rx_frame.data))
        {
            continue;
        }

        RxHeader = rx_frame.header;

        memcpy(
            RxData,
            rx_frame.data,
            sizeof(RxData)
        );

        /* Check SDO abort */
        if (CANopen_SDO_IsAbort(RxData, NULL))
        {
            CANopen_HandleSDOResponse(
                node_id,
                &RxHeader,
                RxData
            );

            return HAL_ERROR;
        }

        /* Accept supported expedited upload responses */
        switch (RxData[0])
        {
            case 0x4F:
            case 0x4B:
            case 0x47:
            case 0x43:

                CANopen_HandleSDOResponse(
                    node_id,
                    &RxHeader,
                    RxData
                );

                return HAL_OK;

            default:
                return HAL_ERROR;
        }
    }

    return HAL_TIMEOUT;
}
void CANopen_UpdateAxisFromTPDO1(
    axis_t *axis,
    CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data,
    uint32_t rx_dwt_timestamp, uint32_t rx_tick_ms)
{
    uint16_t statusword;
    int8_t mode;

    if ((axis == NULL) || (axis->node_id == 0U))
    {
        return;
    }

    if (CANopen_DecodeTPDO1(
            axis->tpdo1_cob_id,
            rx_header,
            rx_data,
            &statusword,
            &mode))
    {
        axis->statusword = statusword;
        axis->cia402_state = CIA402_DecodeState(statusword);
        axis->current_mode = mode;

        axis->latest_tpdo_ms = rx_tick_ms;
        axis->tpdo1_last_seen_ms = rx_tick_ms;
        axis->tpdo1_valid = true;

        /* Precise timestamp captured in CAN RX interrupt */
        axis->tpdo1_rx_dwt = rx_dwt_timestamp;
    }
}
void CANopen_UpdateAxisFromTPDO2(
    axis_t *axis,
    CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data,
    uint32_t rx_dwt_timestamp, uint32_t rx_tick_ms)
{
    int32_t actual_position;

    if ((axis == NULL) || (axis->node_id == 0U))
    {
        return;
    }

    if (CANopen_DecodeTPDO2(
            axis->tpdo2_cob_id,
            rx_header,
            rx_data,
            &actual_position))
    {
        axis->actual_position = actual_position;

        axis->latest_tpdo_ms = rx_tick_ms;
        axis->tpdo2_last_seen_ms = rx_tick_ms;
        axis->tpdo2_valid = true;

        /* Precise timestamp captured in CAN RX interrupt */
        axis->tpdo2_rx_dwt = rx_dwt_timestamp;
    }
}
HAL_StatusTypeDef CANopen_VerifyPDOIds(uint8_t node_id)
{
    uint32_t rpdo1_cob_id = 0;
    uint32_t rpdo2_cob_id = 0;
    uint32_t tpdo1_cob_id = 0;
    uint32_t tpdo2_cob_id = 0;

    uint32_t expected_rpdo1 = AXIS_RPDO1_COB_ID(node_id);
    uint32_t expected_rpdo2 = AXIS_RPDO2_COB_ID(node_id);
    uint32_t expected_tpdo1 = AXIS_TPDO1_COB_ID(node_id);
    uint32_t expected_tpdo2 = AXIS_TPDO2_COB_ID(node_id);

    char msg[220];

    if (CANopen_ReadU32(
            node_id,
            0x1400,
            0x01,
            &rpdo1_cob_id,
            500) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (CANopen_ReadU32(
            node_id,
            0x1401,
            0x01,
            &rpdo2_cob_id,
            500) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (CANopen_ReadU32(
            node_id,
            0x1800,
            0x01,
            &tpdo1_cob_id,
            500) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (CANopen_ReadU32(
            node_id,
            0x1801,
            0x01,
            &tpdo2_cob_id,
            500) != HAL_OK)
    {
        return HAL_ERROR;
    }

    uint8_t pass =
        /* Bit 31: PDO must be valid/enabled */
        ((rpdo1_cob_id & 0x80000000UL) == 0UL) &&
        ((rpdo2_cob_id & 0x80000000UL) == 0UL) &&
        ((tpdo1_cob_id & 0x80000000UL) == 0UL) &&
        ((tpdo2_cob_id & 0x80000000UL) == 0UL) &&

        /* Bit 29: standard 11-bit CAN identifier required */
        ((rpdo1_cob_id & 0x20000000UL) == 0UL) &&
        ((rpdo2_cob_id & 0x20000000UL) == 0UL) &&
        ((tpdo1_cob_id & 0x20000000UL) == 0UL) &&
        ((tpdo2_cob_id & 0x20000000UL) == 0UL) &&

        /* Verify actual COB-IDs against expected values */
        ((rpdo1_cob_id & 0x7FFU) == expected_rpdo1) &&
        ((rpdo2_cob_id & 0x7FFU) == expected_rpdo2) &&
        ((tpdo1_cob_id & 0x7FFU) == expected_tpdo1) &&
        ((tpdo2_cob_id & 0x7FFU) == expected_tpdo2);


    int len = snprintf(
        msg,
        sizeof(msg),
        "PDO ID CHECK | Node=%u | "
        "RPDO1=0x%03lX/%03lX "
        "RPDO2=0x%03lX/%03lX "
        "TPDO1=0x%03lX/%03lX "
        "TPDO2=0x%03lX/%03lX | %s\r\n",
        node_id,
        rpdo1_cob_id & 0x7FFU,
        expected_rpdo1,
        rpdo2_cob_id & 0x7FFU,
        expected_rpdo2,
        tpdo1_cob_id & 0x7FFU,
        expected_tpdo1,
        tpdo2_cob_id & 0x7FFU,
        expected_tpdo2,
        pass ? "PASS" : "FAIL"
    );

    HAL_UART_Transmit(
        &huart3,
        (uint8_t *)msg,
        len,
        HAL_MAX_DELAY
    );

    return pass ? HAL_OK : HAL_ERROR;
}
HAL_StatusTypeDef CANopen_VerifyNodeReadOnly(uint8_t node_id)
{
    HAL_StatusTypeDef result = HAL_OK;

    /* Device type */
    if (CANopen_SDO_ReadAndPrint(node_id, 0x1000, 0x00, 500) != HAL_OK)
        result = HAL_ERROR;

    /* Identity object */
    if (CANopen_SDO_ReadAndPrint(node_id, 0x1018, 0x00, 500) != HAL_OK)
        result = HAL_ERROR;

    if (CANopen_SDO_ReadAndPrint(node_id, 0x1018, 0x01, 500) != HAL_OK)
        result = HAL_ERROR;

    if (CANopen_SDO_ReadAndPrint(node_id, 0x1018, 0x02, 500) != HAL_OK)
        result = HAL_ERROR;

    if (CANopen_SDO_ReadAndPrint(node_id, 0x1018, 0x03, 500) != HAL_OK)
        result = HAL_ERROR;

    if (CANopen_SDO_ReadAndPrint(node_id, 0x1018, 0x04, 500) != HAL_OK)
        result = HAL_ERROR;

    /* CiA402 Statusword */
    if (CANopen_SDO_ReadAndPrint(node_id, 0x6041, 0x00, 500) != HAL_OK)
        result = HAL_ERROR;

    /* Modes of Operation Display */
    if (CANopen_SDO_ReadAndPrint(node_id, 0x6061, 0x00, 500) != HAL_OK)
        result = HAL_ERROR;

    /* Nanotec drive submode */
    if (CANopen_SDO_ReadAndPrint(node_id, 0x3202, 0x00, 500) != HAL_OK)
        result = HAL_ERROR;

    /* RPDO1 communication parameters */
    if (CANopen_SDO_ReadAndPrint(node_id, 0x1400, 0x01, 500) != HAL_OK)
        result = HAL_ERROR;

    if (CANopen_SDO_ReadAndPrint(node_id, 0x1400, 0x02, 500) != HAL_OK)
        result = HAL_ERROR;

    /* RPDO2 communication parameters */
    if (CANopen_SDO_ReadAndPrint(node_id, 0x1401, 0x01, 500) != HAL_OK)
        result = HAL_ERROR;

    if (CANopen_SDO_ReadAndPrint(node_id, 0x1401, 0x02, 500) != HAL_OK)
        result = HAL_ERROR;

    /* TPDO1 communication parameters */
    if (CANopen_SDO_ReadAndPrint(node_id, 0x1800, 0x01, 500) != HAL_OK)
        result = HAL_ERROR;

    if (CANopen_SDO_ReadAndPrint(node_id, 0x1800, 0x02, 500) != HAL_OK)
        result = HAL_ERROR;

    /* TPDO2 communication parameters */
    if (CANopen_SDO_ReadAndPrint(node_id, 0x1801, 0x01, 500) != HAL_OK)
        result = HAL_ERROR;

    if (CANopen_SDO_ReadAndPrint(node_id, 0x1801, 0x02, 500) != HAL_OK)
        result = HAL_ERROR;

    return result;
}
/* Decode and print CiA402 drive state */
void CANopen_PrintCiA402State(uint16_t statusword)
{
    char msg[100];

    cia402_state_t state = CIA402_DecodeState(statusword);
    const char *state_str = CIA402_StateToString(state);

    int len = snprintf(
        msg,
        sizeof(msg),
        "CiA402 State: %s\r\n",
        state_str
    );

    HAL_UART_Transmit(
        &huart3,
        (uint8_t *)msg,
        len,
        HAL_MAX_DELAY
    );
}
HAL_StatusTypeDef CANopen_MeasureSDORTT(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t *rtt_us,
    uint32_t timeout_ms)
{
    uint32_t timeout_start = HAL_GetTick();
    uint32_t start_cycles;
    can_driver_rx_frame_t rx_frame;

    /* Validate input parameters */
    if ((node_id == 0U) ||
        (node_id > 0x7FU) ||
        (rtt_us == NULL))
    {
        return HAL_ERROR;
    }

    *rtt_us = 0U;

    /* Send SDO upload request */
    if (CANopen_SDO_Read(node_id, index, subindex) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* Start RTT measurement after successful transmission */
    start_cycles = DWT->CYCCNT;

    while ((HAL_GetTick() - timeout_start) < timeout_ms)
    {
        if (!CAN_Driver_PopSDOResponse(&rx_frame))
        {
            continue;
        }

        /* Validate response frame and object address */
        if (!CANopen_SDO_ResponseMatches(
                node_id,
                index,
                subindex,
                &rx_frame.header,
                rx_frame.data))
        {
            continue;
        }

        RxHeader = rx_frame.header;

        memcpy(
            RxData,
            rx_frame.data,
            sizeof(RxData)
        );

        /* Check SDO abort before reporting success */
        if (CANopen_SDO_IsAbort(RxData, NULL))
        {
            return HAL_ERROR;
        }

        /* Accept only supported expedited upload responses */
        switch (RxData[0])
        {
            case 0x4F:
            case 0x4B:
            case 0x47:
            case 0x43:
                break;

            default:
                return HAL_ERROR;
        }

        /* Calculate round-trip time */
        {
            uint32_t end_cycles = DWT->CYCCNT;
            uint32_t elapsed_cycles = end_cycles - start_cycles;

            *rtt_us =
                elapsed_cycles /
                (SystemCoreClock / 1000000UL);
        }

        return HAL_OK;
    }

    return HAL_TIMEOUT;
}
void CANopen_PrintExpectedIds(uint8_t node_id)
{
    char msg[220];

    int len = snprintf(
        msg,
        sizeof(msg),
        "NODE %u EXPECTED IDS | "
        "HB=0x%03X SDO_REQ=0x%03X SDO_RESP=0x%03X "
        "RPDO1=0x%03X RPDO2=0x%03X "
        "TPDO1=0x%03X TPDO2=0x%03X\r\n",
        node_id,
        0x700U + node_id,
        0x600U + node_id,
        0x580U + node_id,
        0x200U + node_id,
        0x300U + node_id,
        0x180U + node_id,
        0x280U + node_id
    );

    HAL_UART_Transmit(
        &huart3,
        (uint8_t *)msg,
        len,
        HAL_MAX_DELAY
    );
}

/* Decode SDO response */
/* Decode SDO response */
void CANopen_HandleSDOResponse(uint8_t node_id,
                               CAN_RxHeaderTypeDef *rxHeader,
                               uint8_t *rxData)
{
    char msg[160];
    uint32_t expected_id = 0x580 + node_id;
    /* Ignore frames that are not SDO responses from this node */
    if (rxHeader->StdId != expected_id)
    {
        return;
    }
    uint16_t index = ((uint16_t)rxData[2] << 8) | rxData[1];
    uint8_t subindex = rxData[3];
    /* Check for SDO abort */
    if (rxData[0] == 0x80)
    {
        uint32_t abort_code =
            ((uint32_t)rxData[7] << 24) |
            ((uint32_t)rxData[6] << 16) |
            ((uint32_t)rxData[5] << 8)  |
            ((uint32_t)rxData[4]);
        int len = snprintf(
                    msg,
                    sizeof(msg),
                    "SDO ABORT | Index: 0x%04X Sub: 0x%02X Code: 0x%08lX\r\n",
                    index,
                    subindex,
                    abort_code
                );
        HAL_UART_Transmit(&huart3,
                        (uint8_t *)msg,
				len,
				HAL_MAX_DELAY);
                return;
            }
    /* Successful SDO download/write response */
    if (rxData[0] == 0x60)
    {
        int len = snprintf(
            msg,
            sizeof(msg),
            "SDO WRITE OK | Node: %u Index: 0x%04X Sub: 0x%02X\r\n",
            node_id,
            index,
            subindex
        );

        HAL_UART_Transmit(&huart3,
                          (uint8_t *)msg,
                          len,
                          HAL_MAX_DELAY);

        return;
    }
    uint32_t value = 0;
    uint8_t data_len = 0;
    /* Decode expedited SDO upload */
    switch (rxData[0])
    {
        case 0x4F:
                /* 1 byte */
            data_len = 1;
            value = rxData[4];
            break;
        case 0x4B:
                 /* 2 bytes */
            data_len = 2;
            value = ((uint32_t)rxData[5] << 8) |
                    rxData[4];
            break;
        case 0x43:
                /* 4 bytes */
            data_len = 4;
            value =
                ((uint32_t)rxData[7] << 24) |
                ((uint32_t)rxData[6] << 16) |
                ((uint32_t)rxData[5] << 8)  |
                ((uint32_t)rxData[4]);
            break;

        case 0x47:
            /* 3-byte expedited SDO upload response */
            data_len = 3;
            value = ((uint32_t)rxData[6] << 16) |
                    ((uint32_t)rxData[5] << 8)  |
                    ((uint32_t)rxData[4]);
            break;
        default:
        {
            int len = snprintf(msg, sizeof(msg),
                "SDO RESPONSE UNKNOWN | CS: 0x%02X Index: 0x%04X Sub: 0x%02X\r\n",
                rxData[0],
                index,
                subindex);
            HAL_UART_Transmit(&huart3,
                              (uint8_t *)msg,
                              len,
                              HAL_MAX_DELAY);
            return;
        }
    }
    /* Print decoded SDO value */
    int len = snprintf(msg, sizeof(msg),
        "SDO READ OK | Node: %u Index: 0x%04X Sub: 0x%02X Len: %u Value: 0x%08lX\r\n",
        node_id,
        index,
        subindex,
        data_len,
        value);
    HAL_UART_Transmit(&huart3,
                      (uint8_t *)msg,
                      len,
                      HAL_MAX_DELAY);
/*
   * If this response is the CiA402 Statusword,
   * also decode the state.
   */
if ((index == 0x6041) &&
        (subindex == 0x00) &&
        (data_len == 2))
    {
        CANopen_PrintCiA402State((uint16_t)value);
    }
}
