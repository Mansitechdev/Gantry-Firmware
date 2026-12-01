/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "string.h"
#include <stdio.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "can_driver.h"
#include "canopen_sdo.h"
#include "canopen_pdo.h"
#include "cia402.h"
#include "axis.h"
#include "motion_control.h"
#include "lab_motion_limits.h"
#include "canopen_sync.h"
#include "sync_group.h"
#include "canopen_nmt.h"
#include "timing_log.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/*#define ENABLE_MOTION_COMMANDS 0U
#define ENABLE_Z_MOTION       0U*/
#ifndef ENABLE_MOTION_COMMANDS
#define ENABLE_MOTION_COMMANDS 0U
#endif

#ifndef ENABLE_Z_MOTION
#define ENABLE_Z_MOTION 0U
#endif
#if defined(MOTION_LAB_BUILD) && (MOTION_LAB_BUILD == 1)
#define FIRMWARE_BUILD_NAME "Motion_Lab"
#else
#define FIRMWARE_BUILD_NAME "Diagnostic"
#endif
/* =========================================================
 * X2 NODE-ID CHANGE SAFETY
 *
 * Lab-only operation.
 * Must never execute automatically at startup.
 * =========================================================
 */

#define X2_NODE_ID_ARM_MAGIC        0x58324E44UL  /* "X2ND" */
#define X2_NODE_ID_CURRENT          AXIS_X2_CURRENT_NODE_ID
#define X2_NODE_ID_TARGET           AXIS_X2_EXPECTED_NODE_ID
#define SYNC_GROUP_HEARTBEAT_TIMEOUT_MS   1500U
#define SYNC_GROUP_FEEDBACK_TIMEOUT_MS     500U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
#if defined ( __ICCARM__ ) /*!< IAR Compiler */
#pragma location=0x2007c000
ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
#pragma location=0x2007c0a0
ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */

#elif defined ( __CC_ARM )  /* MDK ARM Compiler */

__attribute__((at(0x2007c000))) ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
__attribute__((at(0x2007c0a0))) ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */

#elif defined ( __GNUC__ ) /* GNU Compiler */

ETH_DMADescTypeDef DMARxDscrTab[ETH_RX_DESC_CNT] __attribute__((section(".RxDecripSection"))); /* Ethernet Rx DMA Descriptors */
ETH_DMADescTypeDef DMATxDscrTab[ETH_TX_DESC_CNT] __attribute__((section(".TxDecripSection")));   /* Ethernet Tx DMA Descriptors */
#endif

ETH_TxPacketConfig TxConfig;

CAN_HandleTypeDef hcan1;

ETH_HandleTypeDef heth;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart3;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* USER CODE BEGIN PV */
static uint8_t console_rx_char;
static char console_buffer[64];
static volatile uint32_t console_index = 0U;
static volatile bool console_command_ready = false;
static bool motion_armed = false;
static uint32_t last_logged_cycle = 0U;
CAN_TxHeaderTypeDef TxHeader;
CAN_RxHeaderTypeDef RxHeader;
uint8_t TxData[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
uint8_t RxData[8];
uint32_t TxMailbox;
/* Current Week 9 bench configuration:
 * Physical X axis = CANopen Node 1
 * Physical Z axis = CANopen Node 3
 */

axis_t axis_x = AXIS_INIT(1U);
axis_t axis_z = AXIS_INIT(3U);

sync_group_t sync_group;

canopen_tpdo_sync_config_t x_tpdo_sync_config;
canopen_tpdo_sync_config_t z_tpdo_sync_config;
/* USER CODE END PV */
/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_ETH_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_CAN1_Init(void);
/* USER CODE BEGIN PFP */
/* USER CODE BEGIN PFP */

void CANopen_PrintExpectedIds(uint8_t node_id);

void TimingLog_TryRecordCurrentCycle(void);

void Console_Process(void);

void Console_HandleCommand(const char *cmd);

void Stage2b_HandleFailure(void);

void TimingLog_DumpUART(void);

void CANopen_HandleSDOResponse(
    uint8_t node_id,
    CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data
);

HAL_StatusTypeDef CANopen_VerifyNodeReadOnly(uint8_t node_id);

HAL_StatusTypeDef CANopen_VerifyPDOIds(uint8_t node_id);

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
static void Console_PrintScaling(uint8_t node_id)
{
    static const struct
    {
        uint16_t index;
        uint8_t subindex;
        const char *name;
    } objects[] =
    {
        {0x6091, 0x01, "Gear ratio numerator"},
        {0x6091, 0x02, "Gear ratio denominator"},
        {0x6092, 0x01, "Feed constant numerator"},
        {0x6092, 0x02, "Feed constant denominator"},
        {0x608F, 0x01, "Encoder increments"},
        {0x608F, 0x02, "Encoder revolutions"},
        {0x6064, 0x00, "Actual position"},
        {0x6062, 0x00, "Position demand"},
        {0x607A, 0x00, "Target position"},
        {0x6081, 0x00, "Profile velocity"},
        {0x6083, 0x00, "Profile acceleration"},
        {0x60FF, 0x00, "Target velocity"},
        {0x607D, 0x01, "Minimum position limit"},
        {0x607D, 0x02, "Maximum position limit"},
        {0x6065, 0x00, "Following error window"},
        {0x6066, 0x00, "Following error timeout"},
        {0x605A, 0x00, "Quick-stop option"},
        {0x605B, 0x00, "Shutdown option"},
        {0x605C, 0x00, "Disable operation option"},
        {0x605D, 0x00, "Halt option"}
    };

    char msg[120];

    for (uint32_t i = 0;
         i < sizeof(objects) / sizeof(objects[0]);
         i++)
    {
        int len = snprintf(
            msg,
            sizeof(msg),
            "Node %u | %s | 0x%04X:%02X\r\n",
            node_id,
            objects[i].name,
            objects[i].index,
            objects[i].subindex
        );

        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)msg,
            len,
            HAL_MAX_DELAY
        );

        HAL_StatusTypeDef status =
            CANopen_SDO_ReadAndPrint(
                node_id,
                objects[i].index,
                objects[i].subindex,
                500
            );

        if (status != HAL_OK)
        {
            const char *error =
                (status == HAL_TIMEOUT)
                ? "SDO TIMEOUT\r\n"
                : "SDO READ FAILED / ABORT\r\n";

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)error,
                strlen(error),
                HAL_MAX_DELAY
            );
        }
    }
}
void CANopen_UpdateAxisFromTPDO1(
    axis_t *axis,
    CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data,
    uint32_t rx_dwt_timestamp
);

void CANopen_UpdateAxisFromTPDO2(
    axis_t *axis,
    CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data,
    uint32_t rx_dwt_timestamp
);

void CANopen_HandleSDOResponse(
    uint8_t node_id,
    CAN_RxHeaderTypeDef *rxHeader,
    uint8_t *rxData
);

void CANopen_PrintCiA402State(uint16_t statusword);

void DWT_Init(void);

HAL_StatusTypeDef CANopen_MeasureSDORTT(
    uint8_t node_id,
    uint16_t index,
    uint8_t subindex,
    uint32_t *rtt_us,
    uint32_t timeout_ms
);
/* USER CODE END PFP */
/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void CANopen_UpdateAxisFromTPDO1(
    axis_t *axis,
    CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data,
    uint32_t rx_dwt_timestamp)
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

        axis->latest_tpdo_ms = HAL_GetTick();

        /* Precise timestamp captured in CAN RX interrupt */
        axis->tpdo1_rx_dwt = rx_dwt_timestamp;
    }
}
void CANopen_UpdateAxisFromTPDO2(
    axis_t *axis,
    CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data,
    uint32_t rx_dwt_timestamp)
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

        uint32_t now_ms = HAL_GetTick();

        axis->latest_tpdo_ms = now_ms;
        axis->tpdo2_last_seen_ms = now_ms;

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
void DWT_Init(void)
{
    /* Enable trace subsystem */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* Unlock DWT on Cortex-M7 */
    *((volatile uint32_t *)0xE0001FB0) = 0xC5ACCE55;

    /* Reset cycle counter */
    DWT->CYCCNT = 0;

    /* Enable cycle counter */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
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
void TimingLog_TryRecordCurrentCycle(void)
{
    const canopen_sync_state_t *sync =
        CANopen_SYNC_GetState();

    if (!TimingLog_IsRunning())
    {
        return;
    }

    if ((sync == NULL) || (!sync->enabled))
    {
        return;
    }

    if (sync->cycle_count == 0U)
    {
        return;
    }

    if (sync->cycle_count == last_logged_cycle)
    {
        return;
    }

    /*
     * Both TPDO2 frames must belong to the current
     * SYNC cycle.
     *
     * Unsigned subtraction also handles DWT wraparound.
     */
    uint32_t cycle_window_cycles =
        (SystemCoreClock / 1000U) *
        sync->period_ms;

    uint32_t x_delay =
        axis_x.tpdo2_rx_dwt -
        sync->scheduled_ts;

    uint32_t z_delay =
        axis_z.tpdo2_rx_dwt -
        sync->scheduled_ts;

    if (x_delay >= cycle_window_cycles)
    {
        return;
    }

    if (z_delay >= cycle_window_cycles)
    {
        return;
    }

    timing_log_entry_t entry = {0};

    entry.cycle =
        sync->cycle_count;

    entry.sync_request_dwt =
        sync->scheduled_ts;

    entry.sync_tx_complete_dwt =
        sync->tx_complete_ts;

    entry.x1_tpdo2_rx_dwt =
        axis_x.tpdo2_rx_dwt;

    entry.x2_tpdo2_rx_dwt =
        axis_z.tpdo2_rx_dwt;

    entry.x1_position =
        axis_x.actual_position;

    entry.x2_position =
        axis_z.actual_position;

    entry.flags = 0U;

    if (TimingLog_Record(&entry))
    {
        last_logged_cycle =
            sync->cycle_count;
    }
}
bool Motion_IsPermitted(const axis_t *axis)
{
#if ENABLE_MOTION_COMMANDS == 0U
    (void)axis;
    return false;
#else
    if ((axis == NULL) || (!motion_armed))
    {
        return false;
    }

    if (axis == &axis_x)
    {
        return true;
    }

#if ENABLE_Z_MOTION != 0U
    if (axis == &axis_z)
    {
        return true;
    }
#endif

    return false;
#endif
}

static bool Motion_TargetWithinDriveLimits(
    uint8_t node_id,
    int32_t target)
{
    uint32_t raw_min = 0U;
    uint32_t raw_max = 0U;
    int32_t min_position;
    int32_t max_position;

    if (CANopen_ReadU32(
            node_id, 0x607D, 0x01,
            &raw_min, 500U) != HAL_OK)
        return false;

    if (CANopen_ReadU32(
            node_id, 0x607D, 0x02,
            &raw_max, 500U) != HAL_OK)
        return false;

    min_position = (int32_t)raw_min;
    max_position = (int32_t)raw_max;

    /* Reject missing, invalid or inconsistent limits. */
    if (min_position >= max_position)
        return false;

    return (target >= min_position) &&
           (target <= max_position);
}

static bool Motion_CalculateBoundedTarget(
    int32_t current_position,
    int32_t delta,
    int32_t *target_position)
{
    if (target_position == NULL)
        return false;

    /* Reject zero and displacement beyond the configured bound. */
    if ((delta == 0) ||
        ((int64_t)delta < -(int64_t)MOTION_LAB_MAX_DELTA) ||
        ((int64_t)delta >  (int64_t)MOTION_LAB_MAX_DELTA))
        return false;

    /* Use 64-bit arithmetic to prevent signed overflow. */
    int64_t target =
        (int64_t)current_position + (int64_t)delta;

    if ((target < INT32_MIN) || (target > INT32_MAX))
        return false;

    *target_position = (int32_t)target;

    return true;
}
/* Per-axis RAM-only observations. Invalidated by drive BOOT-UP. */
static bool ref_observation_valid[2] = {false, false};
static int32_t ref_observed_position[2] = {0, 0};
#define x_ref_observation_valid ref_observation_valid[0]
#define x_ref_observed_position ref_observed_position[0]

static void Console_AxisRefObservation(const char *cmd, axis_t *axis)
{
    const unsigned idx = (axis == &axis_x) ? 0U : 1U;
    const char label = (idx == 0U) ? 'X' : 'Z';
    const bool clear = strstr(cmd, "ref clear") != NULL;
    const bool status = strstr(cmd, "ref status") != NULL;
    const bool capture = strstr(cmd, "ref capture") != NULL;
    char msg[200];
    uint32_t first = 0U, second = 0U;
    uint16_t sw = 0U;
    bool allowed = false;
    if (clear) {
        ref_observation_valid[idx] = false;
        axis->homed = false;
        axis->bench_reference_validated = false;
        snprintf(msg, sizeof(msg), "%c REF | cleared HOMED=0 NO_MOTION\r\n", label);
    } else if (status) {
        snprintf(msg, sizeof(msg),
                 "%c REF | captured=%u position=%ld homed=%u validated=%u NO_MOTION\r\n",
                 label, (unsigned)ref_observation_valid[idx],
                 (long)ref_observed_position[idx],
                 (unsigned)axis->homed, (unsigned)axis->bench_reference_validated);
    } else {
    	allowed = (axis->nmt_state == 0x05U ||
    	           axis->nmt_state == 0x7FU) &&
                  Motion_GetAuthState(axis) == MOTION_AUTH_DISABLED &&
                  !axis->safety_gate_ok &&
                  CANopen_ReadStatusword(axis->node_id, &sw, 500U) == HAL_OK &&
                  CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED &&
                  CANopen_ReadU32(axis->node_id, 0x6064U, 0U, &first, 500U) == HAL_OK;
        if (allowed) {
            HAL_Delay(50U);
            allowed = CANopen_ReadU32(axis->node_id, 0x6064U, 0U,
                                     &second, 500U) == HAL_OK;
        }
        const int64_t drift = (int64_t)(int32_t)second - (int64_t)(int32_t)first;
        allowed = allowed && drift >= -1 && drift <= 1;
        if (capture) {
            ref_observation_valid[idx] = allowed;
            axis->homed = false;
            axis->bench_reference_validated = false;
            if (allowed) ref_observed_position[idx] = (int32_t)second;
            snprintf(msg, sizeof(msg),
                     "%c REF CAPTURE | ok=%u position=%ld stable=%u HOMED=0 NO_MOTION\r\n",
                     label, (unsigned)allowed, (long)(int32_t)second,
                     (unsigned)(drift >= -1 && drift <= 1));
        } else {
            const int64_t offset = (int64_t)(int32_t)second -
                                   (int64_t)ref_observed_position[idx];
            const bool match = allowed && ref_observation_valid[idx] &&
                               offset >= -1 && offset <= 1;
            if (!match) ref_observation_valid[idx] = false;
            snprintf(msg, sizeof(msg),
                     "%c REF VERIFY | match=%u current=%ld recorded=%ld HOMED=0 NO_MOTION\r\n",
                     label, (unsigned)match, (long)(int32_t)second,
                     (long)ref_observed_position[idx]);
        }
    }
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
}

/* Read-only X preflight. Does not establish homing or permit actuation. */
static void Console_XPreflight(void)
{
    uint16_t sw = 0U;
    uint8_t mode = 0U;
    uint32_t actual = 0U, target = 0U;
    uint32_t min_raw = 0U, max_raw = 0U, accel = 0U;
    HAL_StatusTypeDef a = CANopen_ReadStatusword(1U, &sw, 500U);
    HAL_StatusTypeDef b = CANopen_ReadU8(1U, 0x6061U, 0x00U, &mode, 500U);
    HAL_StatusTypeDef c = CANopen_ReadU32(1U, 0x6064U, 0x00U, &actual, 500U);
    HAL_StatusTypeDef d = CANopen_ReadU32(1U, 0x607AU, 0x00U, &target, 500U);
    HAL_StatusTypeDef e = CANopen_ReadU32(1U, 0x607DU, 0x01U, &min_raw, 500U);
    HAL_StatusTypeDef f = CANopen_ReadU32(1U, 0x607DU, 0x02U, &max_raw, 500U);
    HAL_StatusTypeDef g = CANopen_ReadU32(1U, 0x6083U, 0x00U, &accel, 500U);
    const bool readable = a == HAL_OK && b == HAL_OK && c == HAL_OK &&
                          d == HAL_OK && e == HAL_OK && f == HAL_OK && g == HAL_OK;
    const int32_t low = (int32_t)min_raw;
    const int32_t high = (int32_t)max_raw;
    const int32_t x = (int32_t)actual;
    const int32_t t = (int32_t)target;
    const int64_t diff = (int64_t)t - (int64_t)x;
    const bool limits_ok = low < high && x >= low && x <= high &&
                           t >= low && t <= high;
    const bool target_ok = diff >= -1 && diff <= 1;
    const bool disabled = a == HAL_OK &&
        CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED;
    const bool preflight_ok = readable && disabled && limits_ok && target_ok &&
        axis_x.homed && axis_x.bench_reference_validated &&
        LAB_ACTUATION_APPROVED != 0U;
    char msg[300];
    int len = snprintf(msg, sizeof(msg),
        "X PREFLIGHT | reads=%u status=0x%04X mode=%lu actual=%ld target=%ld "
        "limits=[%ld,%ld] accel=%lu homed=%u ref=%u actuation=%u "
        "READY=%u (READ ONLY)\r\n",
        (unsigned)readable, (unsigned)sw, (unsigned long)mode,
        (long)x, (long)t, (long)low, (long)high,
        (unsigned long)accel, (unsigned)axis_x.homed,
        (unsigned)axis_x.bench_reference_validated,
        (unsigned)(LAB_ACTUATION_APPROVED != 0U),
        (unsigned)preflight_ok);
    if (len > 0)
        HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg) - 1),
            HAL_MAX_DELAY);

    /* Separate communication success from motion readiness.  This report
     * only diagnoses prerequisites; it never sets homed/reference flags,
     * writes CANopen objects, or opens any motor authorization gate. */
    int64_t distance_low = (int64_t)x - (int64_t)low;
    int64_t distance_high = (int64_t)high - (int64_t)x;
    len = snprintf(msg, sizeof(msg),
        "X BLOCKERS | sdo=%u disabled=%u limits_valid=%u "
        "actual_in_limits=%u target_in_limits=%u target_match=%u "
        "homed=%u ref=%u lock=%u\r\n",
        (unsigned)readable, (unsigned)disabled,
        (unsigned)(readable && low < high),
        (unsigned)(readable && low < high && x >= low && x <= high),
        (unsigned)(readable && low < high && t >= low && t <= high),
        (unsigned)(readable && target_ok),
        (unsigned)axis_x.homed, (unsigned)axis_x.bench_reference_validated,
        (unsigned)(LAB_ACTUATION_APPROVED == 0U));
    if (len > 0)
        HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg) - 1),
            HAL_MAX_DELAY);

    /* Signed 64-bit distance calculations avoid overflowing around a
     * 32-bit encoder wrap.  Negative distance denotes a limit violation. */
    len = snprintf(msg, sizeof(msg),
        "X OFFSETS | target_minus_actual=%ld "
        "actual_minus_min=%ld max_minus_actual=%ld "
        "(DRIVE UNITS; NOT MM)\r\n",
        (long)diff, (long)distance_low,
        (long)distance_high);
    if (len > 0)
        HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg) - 1),
            HAL_MAX_DELAY);
}
/* X-only homing diagnostics: SDO UPLOADS ONLY. Never set homed or ref. */
static void Console_XHomingPreflight(void)
{
    uint16_t sw = 0U;
    uint8_t method = 0U, mode = 0U;
    uint32_t actual = 0U, target = 0U, inputs = 0U, raw_inputs = 0U;
    uint32_t min_raw = 0U, max_raw = 0U;
    bool sw_ok = CANopen_ReadStatusword(1U, &sw, 500U) == HAL_OK;
    bool method_ok = CANopen_ReadU8(1U, 0x6098U, 0U, &method, 500U) == HAL_OK;
    bool mode_ok = CANopen_ReadU8(1U, 0x6061U, 0U, &mode, 500U) == HAL_OK;
    bool actual_ok = CANopen_ReadU32(1U, 0x6064U, 0U, &actual, 500U) == HAL_OK;
    bool target_ok = CANopen_ReadU32(1U, 0x607AU, 0U, &target, 500U) == HAL_OK;
    bool min_ok = CANopen_ReadU32(1U, 0x607DU, 1U, &min_raw, 500U) == HAL_OK;
    bool max_ok = CANopen_ReadU32(1U, 0x607DU, 2U, &max_raw, 500U) == HAL_OK;
    bool inputs_ok = CANopen_ReadU32(1U, 0x60FDU, 0U, &inputs, 500U) == HAL_OK;
    bool raw_ok = CANopen_ReadU32(1U, 0x3240U, 5U, &raw_inputs, 500U) == HAL_OK;
    bool reads = sw_ok && method_ok && mode_ok && actual_ok && target_ok &&
                 min_ok && max_ok && inputs_ok && raw_ok;
    bool disabled = sw_ok &&
        CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED;
    bool nmt_ok = axis_x.nmt_state == 0x05U;
    bool stationary_observation_only = disabled && !motion_armed &&
        Motion_GetAuthState(&axis_x) == MOTION_AUTH_DISABLED &&
        !axis_x.safety_gate_ok;
    char msg[256];
    int len = snprintf(msg, sizeof(msg),
        "X HOMING PREFLIGHT | reads=%u nmt=%02X sw=%04X disabled=%u "
        "method=%d mode=%u actual=%ld target=%ld limits=[%ld,%ld] "
        "inputs=%08lX raw=%08lX\r\n",
        (unsigned)reads, (unsigned)axis_x.nmt_state, (unsigned)sw,
        (unsigned)disabled, (int)(int8_t)method, (unsigned)mode,
        (long)(int32_t)actual, (long)(int32_t)target,
        (long)(int32_t)min_raw, (long)(int32_t)max_raw,
        (unsigned long)inputs, (unsigned long)raw_inputs);
    if (len > 0)
        HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg) - 1),
            HAL_MAX_DELAY);

    /* Safety status is descriptive, not authorization. Method 35 does not
     * demonstrate a verified machine reference or safe physical limits. */
    len = snprintf(msg, sizeof(msg),
        "X HOMING BLOCKERS | reads=%u nmt_operational=%u "
        "disabled_and_disarmed=%u method35=%u homed=%u ref=%u "
        "HOMING_AUTHORIZED=0 (READ ONLY; NO MOTION)\r\n",
        (unsigned)reads, (unsigned)nmt_ok,
        (unsigned)stationary_observation_only,
        (unsigned)(method_ok && method == 35U),
        (unsigned)axis_x.homed,
        (unsigned)axis_x.bench_reference_validated);
    if (len > 0)
        HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg) - 1),
            HAL_MAX_DELAY);
}

/* Stage 2 X-only homing review FSM. This FSM is intentionally read-only.
 * It must NEVER issue CiA 402 enable, opmode writes, or homing start RPDOs.
 * It must NEVER mark an axis homed or validate a physical reference. */
typedef enum {
    X_HOME_REVIEW_CHECK_COMM = 0,
    X_HOME_REVIEW_CHECK_DISABLED,
    X_HOME_REVIEW_CHECK_METHOD,
    X_HOME_REVIEW_CHECK_REFERENCE,
    X_HOME_REVIEW_LOCKED
} x_home_review_state_t;

static void Console_XHomingStage2(void)
{
    x_home_review_state_t state = X_HOME_REVIEW_CHECK_COMM;
    uint16_t sw = 0U;
    uint8_t method = 0U;
    uint8_t mode = 0U;
    uint32_t actual = 0U;
    bool comm_ok = false;
    bool disabled_ok = false;
    bool method_ok = false;
    bool reference_ok = false;

    /* Sequential read-only review: short-circuit on failed prerequisites. */
    comm_ok = CANopen_ReadStatusword(1U, &sw, 500U) == HAL_OK &&
              CANopen_ReadU8(1U, 0x6098U, 0U, &method, 500U) == HAL_OK &&
              CANopen_ReadU8(1U, 0x6061U, 0U, &mode, 500U) == HAL_OK &&
              CANopen_ReadU32(1U, 0x6064U, 0U, &actual, 500U) == HAL_OK;
    if (comm_ok)
    {
        state = X_HOME_REVIEW_CHECK_DISABLED;
        disabled_ok = axis_x.nmt_state == 0x05U &&
                      CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED &&
                      !motion_armed &&
                      Motion_GetAuthState(&axis_x) == MOTION_AUTH_DISABLED &&
                      !axis_x.safety_gate_ok;
    }
    if (comm_ok && disabled_ok)
    {
        state = X_HOME_REVIEW_CHECK_METHOD;
        method_ok = method == 35U;
    }
    if (comm_ok && disabled_ok && method_ok)
    {
        state = X_HOME_REVIEW_CHECK_REFERENCE;
        /* Observation alone is NOT a machine reference. */
        reference_ok = axis_x.bench_reference_validated;
    }
    /* No EXECUTE state exists. Even fully passing checks stay locked. */
    if (comm_ok && disabled_ok && method_ok && reference_ok)
        state = X_HOME_REVIEW_LOCKED;

    char msg[240];
    int len = snprintf(msg, sizeof(msg),
        "X HOMING STAGE2 | state=%u comm=%u disabled=%u method35=%u "
        "reference=%u sw=%04X mode=%u actual=%ld "
        "HOMING_AUTHORIZED=0 NO_WRITE NO_ENABLE NO_MOTION\r\n",
        (unsigned)state, (unsigned)comm_ok, (unsigned)disabled_ok,
        (unsigned)method_ok, (unsigned)reference_ok, (unsigned)sw,
        (unsigned)mode, (long)(int32_t)actual);
    if (len > 0)
        HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg) - 1),
            HAL_MAX_DELAY);
}

#if (LAB_Z_PREP_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U) && \
    (LAB_Z_WINDOW_CONFIRMED == 1U) && (CAN_TX_LEVEL == CAN_TX_LEVEL_MOTION)
static bool Console_ZPrepIdle(void)
{
    return !motion_armed && !axis_x.safety_gate_ok && !axis_z.safety_gate_ok &&
        Motion_GetAuthState(&axis_x) == MOTION_AUTH_DISABLED &&
        Motion_GetAuthState(&axis_z) == MOTION_AUTH_DISABLED && axis_z.nmt_state == 0x7FU;
}
static bool Console_ZPrepStationary(bool allow_ready, uint32_t *p, uint16_t *sw)
{
    uint32_t first = 0U, second = 0U, vel = 0U;
    if (!Console_ZPrepIdle()) return false;
    for (unsigned i = 0U; i < 2U; ++i)
    {
        if (CANopen_ReadStatusword(3U, sw, 500U) != HAL_OK ||
            !(CIA402_DecodeState(*sw) == CIA402_STATE_SWITCH_ON_DISABLED ||
              (allow_ready && CIA402_DecodeState(*sw) == CIA402_STATE_READY_TO_SWITCH_ON)) ||
            CANopen_ReadU32(3U, 0x606CU, 0U, &vel, 500U) != HAL_OK || vel != 0U ||
            CANopen_ReadU32(3U, 0x6064U, 0U, i == 0U ? &first : &second, 500U) != HAL_OK)
            return false;
        if (i == 0U) HAL_Delay(50U);
    }
    *p = second;
    return Console_ZPrepIdle() && first == second && Motion_ZBenchWindowContains((int32_t)second);
}
static bool Console_ZPrepWrite32(uint16_t index, uint8_t sub, uint32_t value,
                                 uint32_t expected_pos, bool *attempted)
{
    uint32_t pos = 0U, readback = 0U;
    uint16_t sw = 0U;
    if (!ref_observation_valid[1] || !Console_ZPrepStationary(false, &pos, &sw) ||
        pos != expected_pos || (int32_t)pos != ref_observed_position[1] ||
        !CAN_Driver_ArmZPrepWrite(index, sub, value)) return false;
    *attempted = true;
    HAL_StatusTypeDef ack = CANopen_SDO_Write32Confirmed(3U, index, sub, value, 500U);
    CAN_Driver_CancelZPrepWrite();
    return ack == HAL_OK && CANopen_ReadU32(3U, index, sub, &readback, 500U) == HAL_OK &&
        readback == value && Console_ZPrepStationary(false, &pos, &sw) && pos == expected_pos;
}
#endif

void Console_HandleCommand(const char *cmd)
{
    /* CSP capability and timing inventory: SDO READS ONLY.  The existing
     * RPDO layout is not sufficient evidence that CSP is safe to enable.
     * Never change a drive object, NMT state, or the motion gate here. */
    if (strcmp(cmd, "csp inspect") == 0 ||
        strcmp(cmd, "csp inspect x") == 0 ||
        strcmp(cmd, "csp inspect z") == 0)
    {
        const bool only_x = strcmp(cmd, "csp inspect x") == 0;
        const bool only_z = strcmp(cmd, "csp inspect z") == 0;
        for (unsigned axis_index = 0U; axis_index < 2U; ++axis_index)
        {
            if ((axis_index == 0U && only_z) ||
                (axis_index == 1U && only_x)) continue;
            axis_t *axis = axis_index == 0U ? &axis_x : &axis_z;
            const char *label = axis_index == 0U ? "X" : "Z";
            uint32_t supported = 0U, following_window = 0U;
            uint32_t actual = 0U, target = 0U;
            uint8_t period_units = 0U, period_index_raw = 0U;
            uint8_t mode_display_raw = 0U;
            uint16_t sw = 0U;
            const bool ok_modes = CANopen_ReadU32(axis->node_id, 0x6502U, 0U,
                                                  &supported, 500U) == HAL_OK;
            const bool ok_units = CANopen_ReadU8(axis->node_id, 0x60C2U, 1U,
                                                &period_units, 500U) == HAL_OK;
            const bool ok_index = CANopen_ReadU8(axis->node_id, 0x60C2U, 2U,
                                                &period_index_raw, 500U) == HAL_OK;
            const bool ok_follow = CANopen_ReadU32(axis->node_id, 0x6065U, 0U,
                                                   &following_window, 500U) == HAL_OK;
            const bool ok_actual = CANopen_ReadU32(axis->node_id, 0x6064U, 0U,
                                                   &actual, 500U) == HAL_OK;
            const bool ok_target = CANopen_ReadU32(axis->node_id, 0x607AU, 0U,
                                                   &target, 500U) == HAL_OK;
            const bool ok_mode = CANopen_ReadU8(axis->node_id, 0x6061U, 0U,
                                                &mode_display_raw, 500U) == HAL_OK;
            const bool ok_sw = CANopen_ReadStatusword(axis->node_id,
                                                       &sw, 500U) == HAL_OK;
            const int8_t exponent = (int8_t)period_index_raw;
            const bool csp_supported = ok_modes && (supported & (1UL << 7)) != 0U;
            const bool period_20ms = ok_units && ok_index &&
                                     period_units == 20U && exponent == -3;
            char message[350];
            int length = snprintf(message, sizeof(message),
                "CSP INSPECT | axis=%s node=%u modes_ok=%u supported=0x%08lX "
                "csp_bit7=%u period_ok=%u period_units=%u period_exp=%d "
                "period_20ms=%u follow_ok=%u follow_window=%lu "
                "mode_ok=%u mode=%d sw_ok=%u sw=0x%04X "
                "pos_ok=%u actual=%ld target_ok=%u stored=%ld "
                "nmt=0x%02X NO_WRITE NO_ENABLE NO_MOTION\r\n",
                label, (unsigned)axis->node_id,
                (unsigned)ok_modes, (unsigned long)supported,
                (unsigned)csp_supported, (unsigned)(ok_units && ok_index),
                (unsigned)period_units, (int)exponent, (unsigned)period_20ms,
                (unsigned)ok_follow, (unsigned long)following_window,
                (unsigned)ok_mode, (int)(int8_t)mode_display_raw,
                (unsigned)ok_sw, (unsigned)sw,
                (unsigned)ok_actual, (long)(int32_t)actual,
                (unsigned)ok_target, (long)(int32_t)target,
                (unsigned)axis->nmt_state);
            if (length > 0)
                HAL_UART_Transmit(&huart3, (uint8_t *)message,
                    (uint16_t)((length < (int)sizeof(message)) ? length :
                               (int)sizeof(message) - 1), HAL_MAX_DELAY);
        }
        return;
    }
    /* CSP interpolation-period configuration. Never sets mode, controlword,
     * NMT state, target, or SYNC. Must be a dedicated CONFIG/nonactuating build. */
    if (strncmp(cmd, "csp period set ", 15) == 0)
    {
        char axis_char = 0, extra = 0;
        unsigned requested = 0U;
        const bool parsed = sscanf(cmd, "csp period set %c %u %c",
                                   &axis_char, &requested, &extra) == 2 &&
                            (axis_char == 'x' || axis_char == 'z') && requested == 20U;
        if (!parsed)
        {
            const char *msg = "CSP PERIOD | usage: csp period set x|z 20; NO_WRITE\r\n";
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
            return;
        }
#if (LAB_CSP_PERIOD_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U) && \
    (CAN_TX_LEVEL == CAN_TX_LEVEL_CONFIG)
        axis_t *axis = axis_char == 'x' ? &axis_x : &axis_z;
        uint16_t sw = 0U;
        uint8_t previous_units = 0U, previous_exp = 0U;
        uint8_t new_units = 0U, new_exp = 0U;
        uint32_t supported = 0U;
        const bool safe = !motion_armed && !axis->safety_gate_ok &&
            axis->nmt_state == 0x7FU &&
            Motion_GetAuthState(axis) == MOTION_AUTH_DISABLED &&
            CANopen_ReadStatusword(axis->node_id, &sw, 500U) == HAL_OK &&
            CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED &&
            CANopen_ReadU32(axis->node_id, 0x6502U, 0U, &supported, 500U) == HAL_OK &&
            (supported & (1UL << 7)) != 0U &&
            CANopen_ReadU8(axis->node_id, 0x60C2U, 1U, &previous_units, 500U) == HAL_OK &&
            CANopen_ReadU8(axis->node_id, 0x60C2U, 2U, &previous_exp, 500U) == HAL_OK;
        HAL_StatusTypeDef units_ack = HAL_ERROR, exp_ack = HAL_ERROR;
        bool verified = false;
        if (safe)
        {
            /* Do not rewrite an already correct value. */
            if (previous_exp == 0xFDU) exp_ack = HAL_OK;
            else if (CAN_Driver_ArmCSPPeriodWrite(axis->node_id, 2U, 0xFDU))
            {
                exp_ack = CANopen_SDO_Write8Confirmed(axis->node_id, 0x60C2U,
                                                        2U, 0xFDU, 500U);
                CAN_Driver_CancelCSPPeriodWrite();
            }
            if (exp_ack == HAL_OK)
            {
                if (previous_units == 20U) units_ack = HAL_OK;
                else if (CAN_Driver_ArmCSPPeriodWrite(axis->node_id, 1U, 20U))
                {
                    units_ack = CANopen_SDO_Write8Confirmed(axis->node_id,
                                          0x60C2U, 1U, 20U, 500U);
                    CAN_Driver_CancelCSPPeriodWrite();
                }
            }
            verified = units_ack == HAL_OK && exp_ack == HAL_OK &&
                CANopen_ReadU8(axis->node_id, 0x60C2U, 1U, &new_units, 500U) == HAL_OK &&
                CANopen_ReadU8(axis->node_id, 0x60C2U, 2U, &new_exp, 500U) == HAL_OK &&
                new_units == 20U && new_exp == 0xFDU &&
                CANopen_ReadStatusword(axis->node_id, &sw, 500U) == HAL_OK &&
                CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED;
        }
        CAN_Driver_CancelCSPPeriodWrite();
        char msg[260];
        int len = snprintf(msg, sizeof(msg),
            "CSP PERIOD SET | axis=%c node=%u safe=%u old=%u/%d "
            "exp_ack=%d units_ack=%d new=%u/%d verified=%u "
            "NO_ENABLE NO_MOTION\r\n",
            axis_char, (unsigned)axis->node_id, (unsigned)safe,
            (unsigned)previous_units, (int)(int8_t)previous_exp,
            (int)exp_ack, (int)units_ack, (unsigned)new_units,
            (int)(int8_t)new_exp, (unsigned)verified);
        if (len > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg)-1), HAL_MAX_DELAY);
#else
        const char *msg = "CSP PERIOD BLOCKED | dedicated CONFIG build required; NO_WRITE NO_MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
#endif
        return;
    }
    /* No CSP write/enable/streaming path exists in this stage.  In particular,
     * do not allow a 100-unit request to bypass the unconfirmed X window. */

    /* CSP X HOLD: read-only preflight.
     * No mode changes, SYNC, target streaming or motor enable.
     */
    if (strcmp(cmd, "csp x hold") == 0)
    {
        uint32_t supported = 0U;
        uint32_t actual_raw = 0U;
        uint32_t target_raw = 0U;
        uint8_t units = 0U;
        uint8_t exponent = 0U;
        uint16_t sw = 0U;

        bool reads_ok =
            CANopen_ReadU32(1U, 0x6502U, 0U,
                            &supported, 500U) == HAL_OK &&
            CANopen_ReadU8(1U, 0x60C2U, 1U,
                           &units, 500U) == HAL_OK &&
            CANopen_ReadU8(1U, 0x60C2U, 2U,
                           &exponent, 500U) == HAL_OK &&
            CANopen_ReadU32(1U, 0x6064U, 0U,
                            &actual_raw, 500U) == HAL_OK &&
            CANopen_ReadU32(1U, 0x607AU, 0U,
                            &target_raw, 500U) == HAL_OK &&
            CANopen_ReadStatusword(1U, &sw, 500U) == HAL_OK;

        bool config_ok =
            reads_ok &&
            (supported & (1UL << 7)) != 0U &&
            units == 20U &&
            (int8_t)exponent == -3;

        bool disabled =
            reads_ok &&
            CIA402_DecodeState(sw) ==
                CIA402_STATE_SWITCH_ON_DISABLED;

        bool safe =
            config_ok &&
            disabled &&
            !motion_armed &&
            !axis_x.safety_gate_ok &&
            Motion_GetAuthState(&axis_x) ==
                MOTION_AUTH_DISABLED &&
            axis_x.nmt_state == 0x7FU;

        char msg[280];

        int len = snprintf(msg, sizeof(msg),
            "CSP X HOLD PREFLIGHT | "
            "reads=%u config=%u disabled=%u "
            "safe=%u actual=%ld stored=%ld "
            "nmt=0x%02X "
            "HOLD_IMPLEMENTED=0 "
            "BLOCKED NO_WRITE NO_ENABLE NO_MOTION\r\n",
            (unsigned)reads_ok,
            (unsigned)config_ok,
            (unsigned)disabled,
            (unsigned)safe,
            (long)(int32_t)actual_raw,
            (long)(int32_t)target_raw,
            (unsigned)axis_x.nmt_state);

        if (len > 0)
            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                (uint16_t)((len < (int)sizeof(msg)) ?
                            len : (int)sizeof(msg) - 1),
                HAL_MAX_DELAY);

        return;
    }

    /* Z preparation PREVIEW ONLY. Never writes an SDO or enables a drive.
     * This diagnostic is usable with both actuation and Z locked. */
    if (strcmp(cmd, "zprep") == 0)
    {
        uint16_t sw = 0U;
        uint32_t actual = 0U, target = 0U, vel = 0U;
        uint32_t limit_min = 0U, limit_max = 0U;
        const bool ok_sw = CANopen_ReadStatusword(3U, &sw, 500U) == HAL_OK;
        const bool ok_actual = CANopen_ReadU32(3U, 0x6064U, 0U, &actual, 500U) == HAL_OK;
        const bool ok_target = CANopen_ReadU32(3U, 0x607AU, 0U, &target, 500U) == HAL_OK;
        const bool ok_vel = CANopen_ReadU32(3U, 0x60FFU, 0U, &vel, 500U) == HAL_OK;
        const bool ok_min = CANopen_ReadU32(3U, 0x607DU, 1U, &limit_min, 500U) == HAL_OK;
        const bool ok_max = CANopen_ReadU32(3U, 0x607DU, 2U, &limit_max, 500U) == HAL_OK;
        const bool disabled = ok_sw &&
            CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED;
        const bool no_limits = ok_min && ok_max && limit_min == 0U && limit_max == 0U;
        char msg[260];
        int len = snprintf(msg, sizeof(msg),
            "ZPREP REVIEW | reads=%u sw=0x%04X disabled=%u actual=%ld "
            "target=%ld vel=%ld limits=[%ld,%ld] DRIVE_LIMITS=%s "
            "window=%u ACTUATION=%u BLOCKED NO_WRITE NO_MOTION\r\n",
            (unsigned)(ok_sw && ok_actual && ok_target && ok_vel && ok_min && ok_max),
            (unsigned)sw, (unsigned)disabled, (long)(int32_t)actual,
            (long)(int32_t)target, (long)(int32_t)vel,
            (long)(int32_t)limit_min, (long)(int32_t)limit_max,
            no_limits ? "OFF" : ((ok_min && ok_max) ? "PRESENT" : "UNREADABLE"),
            (unsigned)LAB_Z_WINDOW_CONFIRMED, (unsigned)LAB_ACTUATION_APPROVED);
        if (len > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg)-1), HAL_MAX_DELAY);
        return;
    }
    /* Z preparation is separate from motion authorization. PRE-OP only.
     * Physical load support and torque inhibition are external prerequisites. */
    if (strcmp(cmd, "zprep disable") == 0 || strcmp(cmd, "zprep commit") == 0)
    {
#if (LAB_Z_PREP_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U) && \
    (LAB_Z_WINDOW_CONFIRMED == 1U) && (CAN_TX_LEVEL == CAN_TX_LEVEL_MOTION)
        const bool disable = strcmp(cmd, "zprep disable") == 0;
        uint16_t sw = 0U, cw = 0U;
        uint32_t p = 0U, lo = 0U, hi = 0U, target = 0U, vel = 0U;
        unsigned stage = 0U;
        bool attempted = false, verified = false;
        axis_z.bench_reference_validated = false;
        if (disable) ref_observation_valid[1] = false;
        bool safe = Console_ZPrepStationary(disable, &p, &sw);
        if (safe && disable)
        {
            stage = 1U;
            if (CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED)
                verified = true;
            else if (CAN_Driver_ArmZPrepWrite(0x6040U, 0U, 0U))
            {
                attempted = true;
                HAL_StatusTypeDef ack = CANopen_SDO_Write16Confirmed(3U, 0x6040U, 0U, 0U, 500U);
                CAN_Driver_CancelZPrepWrite();
                HAL_Delay(50U);
                uint32_t p_after = 0U;
                verified = ack == HAL_OK &&
                    Console_ZPrepStationary(false, &p_after, &sw) && p_after == p &&
                    CANopen_ReadU16(3U, 0x6040U, 0U, &cw, 500U) == HAL_OK && cw == 0U;
            }
        }
        else if (safe && !disable)
        {
            stage = 2U;
            safe = ref_observation_valid[1] && (int32_t)p == ref_observed_position[1] &&
                CANopen_ReadU16(3U, 0x6040U, 0U, &cw, 500U) == HAL_OK &&
                (cw & 0x0010U) == 0U &&
                CANopen_ReadU32(3U, 0x607DU, 1U, &lo, 500U) == HAL_OK &&
                CANopen_ReadU32(3U, 0x607DU, 2U, &hi, 500U) == HAL_OK;
            const bool limits_off = lo == 0U && hi == 0U;
            const bool limits_match = (int32_t)lo == LAB_Z_BENCH_MIN && (int32_t)hi == LAB_Z_BENCH_MAX;
            /* Never overwrite different existing or partially configured limits. */
            if (safe && (limits_off || limits_match))
            {
                stage = 3U;
                safe = Console_ZPrepWrite32(0x60FFU, 0U, 0U, p, &attempted);
                if (safe) { stage = 4U; safe = Console_ZPrepWrite32(0x607AU, 0U, p, p, &attempted); }
                if (safe && limits_off)
                {
                    stage = 5U;
                    safe = Console_ZPrepWrite32(0x607DU, 2U, (uint32_t)(int32_t)LAB_Z_BENCH_MAX, p, &attempted);
                    if (safe) { stage = 6U; safe = Console_ZPrepWrite32(0x607DU, 1U, (uint32_t)(int32_t)LAB_Z_BENCH_MIN, p, &attempted); }
                }
                if (safe)
                {
                    stage = 7U;
                    uint32_t p_after = 0U;
                    verified = CANopen_ReadU32(3U, 0x607AU, 0U, &target, 500U) == HAL_OK && target == p &&
                        CANopen_ReadU32(3U, 0x60FFU, 0U, &vel, 500U) == HAL_OK && vel == 0U &&
                        CANopen_ReadU32(3U, 0x607DU, 1U, &lo, 500U) == HAL_OK && (int32_t)lo == LAB_Z_BENCH_MIN &&
                        CANopen_ReadU32(3U, 0x607DU, 2U, &hi, 500U) == HAL_OK && (int32_t)hi == LAB_Z_BENCH_MAX &&
                        Console_ZPrepStationary(false, &p_after, &sw) && p_after == p;
                }
            }
        }
        CAN_Driver_CancelZPrepWrite();
        if (!verified) ref_observation_valid[1] = false;
        char msg[280];
        int len = snprintf(msg, sizeof(msg),
            "ZPREP %s | stage=%u attempted=%u sw=0x%04X actual=%ld target=%ld vel=%ld limits=[%ld,%ld] VERIFIED=%u UNCERTAIN=%u ACTUATION=0\r\n",
            disable ? "DISABLE" : "COMMIT", stage, (unsigned)attempted, (unsigned)sw,
            (long)(int32_t)p, (long)(int32_t)target, (long)(int32_t)vel,
            (long)(int32_t)lo, (long)(int32_t)hi, (unsigned)verified,
            (unsigned)(attempted && !verified));
        if (len > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg)-1), HAL_MAX_DELAY);
#else
        const char *msg = "ZPREP BLOCKED | build/window/actuation gate; NO_WRITE NO_MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
#endif
        return;
    }
    /* Read the actual RPDO and TPDO maps rather than trusting default layouts. */
    if (strcmp(cmd, "pdo map x") == 0 || strcmp(cmd, "pdo map z") == 0)
    {
        const uint8_t node = (cmd[8] == 'x') ? 1U : 3U;
        char msg[128];
        for (uint8_t kind = 0U; kind < 4U; ++kind)
        {
            const uint16_t comm_index = (kind < 2U) ? (uint16_t)(0x1400U + kind) :
                                        (uint16_t)(0x1800U + (kind - 2U));
            const uint16_t map_index = (kind < 2U) ? (uint16_t)(0x1600U + kind) :
                                       (uint16_t)(0x1A00U + (kind - 2U));
            uint8_t transmission = 0U, count = 0U;
            const bool type_ok = CANopen_ReadU8(node, comm_index, 2U,
                                                &transmission, 500U) == HAL_OK;
            const bool count_ok = CANopen_ReadU8(node, map_index, 0U,
                                                 &count, 500U) == HAL_OK;
            int len = snprintf(msg, sizeof(msg),
                "PDO MAP | node=%u comm=0x%04X type=%s%u map=0x%04X entries=%s%u NO_WRITE\r\n",
                (unsigned)node, (unsigned)comm_index, type_ok ? "" : "ERR:",
                (unsigned)transmission, (unsigned)map_index,
                count_ok ? "" : "ERR:", (unsigned)count);
            if (len > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg)-1), HAL_MAX_DELAY);
            if (count_ok && count <= 8U)
            {
                for (uint8_t sub = 1U; sub <= count; ++sub)
                {
                    uint32_t entry = 0U;
                    const bool entry_ok = CANopen_ReadU32(node, map_index, sub,
                                                           &entry, 500U) == HAL_OK;
                    len = snprintf(msg, sizeof(msg),
                        "PDO ENTRY | node=%u map=0x%04X sub=%u ok=%u raw=0x%08lX NO_WRITE\r\n",
                        (unsigned)node, (unsigned)map_index, (unsigned)sub,
                        (unsigned)entry_ok, (unsigned long)entry);
                    if (len > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                        (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg)-1), HAL_MAX_DELAY);
                    if (!entry_ok) break;
                }
            }
        }
        return;
    }
    if (strncmp(cmd, "pdo type ", 9) == 0)
    {
        char axis_char = 0, extra = 0;
        unsigned int pdo = 0U, type = 0U;
        const bool parsed = sscanf(cmd, "pdo type %c %u %u %c",
                                   &axis_char, &pdo, &type, &extra) == 3 &&
            (axis_char == 'x' || axis_char == 'z') &&
            (pdo == 1U || pdo == 2U) && (type == 1U || type == 255U);
        if (!parsed)
        {
            const char *msg = "PDO TYPE | usage: pdo type x|z 1|2 1|255; NO_WRITE\r\n";
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
            return;
        }
#if (LAB_PDO_TYPE_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U) && \
    (CAN_TX_LEVEL == CAN_TX_LEVEL_CONFIG)
        axis_t *a = axis_char == 'x' ? &axis_x : &axis_z;
        const uint16_t index = (uint16_t)(0x1400U + (pdo - 1U));
        uint16_t sw = 0U;
        uint8_t old_type = 0U, new_type = 0U;
        const bool safe = !motion_armed && !a->safety_gate_ok &&
            Motion_GetAuthState(a) == MOTION_AUTH_DISABLED &&
            a->nmt_state == 0x7FU &&
            CANopen_ReadStatusword(a->node_id, &sw, 500U) == HAL_OK &&
            CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED &&
            CANopen_ReadU8(a->node_id, index, 2U, &old_type, 500U) == HAL_OK;
        HAL_StatusTypeDef written = HAL_ERROR;
        bool verified = false;
        if (safe)
        {
            written = CANopen_SDO_Write8Confirmed(a->node_id, index, 2U,
                                                   (uint8_t)type, 500U);
            verified = CANopen_ReadU8(a->node_id, index, 2U,
                                       &new_type, 500U) == HAL_OK &&
                written == HAL_OK && new_type == type &&
                CANopen_ReadStatusword(a->node_id, &sw, 500U) == HAL_OK &&
                CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED;
        }
        char msg[190];
        int len = snprintf(msg, sizeof(msg),
            "PDO TYPE | node=%u rpdo=%u previous=%u requested=%u ack=%d "
            "readback=%u verified=%u NO_MOTION\r\n",
            (unsigned)a->node_id, pdo, (unsigned)old_type, type,
            (int)written, (unsigned)new_type, (unsigned)verified);
        if (len > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg)-1), HAL_MAX_DELAY);
#else
        const char *msg = "PDO TYPE BLOCKED | dedicated configuration build required; NO_WRITE\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
#endif
        return;
    }
    /* Bench X timed Halt: distinct from the blocking move x path.
     * The normal build rejects it before any motor command can be issued. */
    if (strncmp(cmd, "halttest ", 9) == 0)
    {
#if (LAB_X_HALTTEST_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 1U)
        long d = 0L, wait = 0L;
        char extra = '\0';
        if (sscanf(cmd, "halttest x %ld %ld %c", &d, &wait, &extra) != 2 ||
            d == 0L || d < -(long)MOTION_LAB_MAX_DELTA ||
            d > (long)MOTION_LAB_MAX_DELTA || wait < 20L || wait > 500L)
        {
            const char *msg = "HALTTEST REJECTED | syntax: halttest x <delta> <20..500ms> NO_MOTION\r\n";
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
            return;
        }
        uint32_t raw_pos = 0U;
        int32_t target = 0;
        if (!Motion_IsPermitted(&axis_x) ||
            Motion_GetAuthState(&axis_x) != MOTION_AUTH_READY ||
            !axis_x.bench_reference_validated ||
            axis_x.cia402_state != CIA402_STATE_OPERATION_ENABLED ||
            CANopen_ReadU32(axis_x.node_id, 0x6064U, 0U,
                            &raw_pos, 200U) != HAL_OK ||
            !Motion_CalculateBoundedTarget((int32_t)raw_pos, (int32_t)d, &target) ||
            !Motion_XBenchWindowContains((int32_t)raw_pos) ||
            !Motion_XBenchWindowContains(target) ||
            !Motion_TargetWithinDriveLimits(axis_x.node_id, target))
        {
            const char *msg = "HALTTEST REJECTED | X guards/reference/limits NO_MOTION\r\n";
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
            return;
        }
        motion_halt_test_report_t r;
        axis_x.safety_gate_ok = true;
        motion_result_t outcome = Motion_HaltTestX(target,
            MOTION_LAB_MAX_VELOCITY, (uint32_t)wait, &r);
        axis_x.safety_gate_ok = false;
        char msg[210];
        int n = snprintf(msg, sizeof(msg),
            "HALTTEST X | result=%d stage=%u start=%ld target=%ld stop=%ld "
            "halt=%u verified=%u request_ms=%lu done_ms=%lu STOP_NOT_SAFETY_RATED\r\n",
            (int)outcome, (unsigned)r.stage, (long)r.start_position,
            (long)r.target_position, (long)r.stop_position,
            (unsigned)r.halt_sent, (unsigned)r.stop_verified,
            (unsigned long)(r.halt_request_ms-r.start_ms),
            (unsigned long)(r.stop_done_ms-r.start_ms));
        if (n > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((n < (int)sizeof(msg)) ? n : (int)sizeof(msg)-1), HAL_MAX_DELAY);
#else
        const char *msg = "HALTTEST X BLOCKED | LAB_X_HALTTEST_ENABLE=0; NO_WRITE NO_MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
#endif
        return;
    }
    /* A read-only feasibility preview for coordinated profile-position moves.
     * This is intentionally NOT a move implementation. Z stop/feedback must be
     * validated before dual-axis CAN writes can be authorized. */
    if (strncmp(cmd, "move xz ", 8) == 0)
    {
        long dx = 0L, dz = 0L;
        char extra = '\0';
        if (sscanf(cmd, "move xz %ld %ld %c", &dx, &dz, &extra) != 2 ||
            dx == 0L || dz == 0L ||
            dx < -(long)MOTION_LAB_MAX_DELTA ||
            dx > (long)MOTION_LAB_MAX_DELTA ||
            dz < -(long)MOTION_LAB_MAX_DELTA ||
            dz > (long)MOTION_LAB_MAX_DELTA)
        {
            const char *msg =
                "XZ PREFLIGHT REJECTED | syntax: move xz <dx> <dz>, bounded nonzero deltas; NO_WRITE NO_MOTION\r\n";
            HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                              (uint16_t)strlen(msg), HAL_MAX_DELAY);
            return;
        }
        axis_t *axes[2] = {&axis_x, &axis_z};
        long deltas[2] = {dx, dz};
        for (unsigned i = 0U; i < 2U; i++)
        {
            axis_t *a = axes[i];
            uint32_t pos = 0U, stored = 0U, min_raw = 0U, max_raw = 0U;
            uint16_t sw = 0U;
            int32_t requested = 0;
            bool feedback = CANopen_ReadStatusword(a->node_id, &sw, 500U) == HAL_OK &&
                CANopen_ReadU32(a->node_id, 0x6064U, 0U, &pos, 500U) == HAL_OK &&
                CANopen_ReadU32(a->node_id, 0x607AU, 0U, &stored, 500U) == HAL_OK &&
                CANopen_ReadU32(a->node_id, 0x607DU, 1U, &min_raw, 500U) == HAL_OK &&
                CANopen_ReadU32(a->node_id, 0x607DU, 2U, &max_raw, 500U) == HAL_OK;
            bool target_ok = feedback && Motion_CalculateBoundedTarget(
                (int32_t)pos, (int32_t)deltas[i], &requested);
            bool window = target_ok && Motion_BenchWindowContains(a, (int32_t)pos) &&
                Motion_BenchWindowContains(a, requested);
            bool drive_limits = target_ok &&
                ((int32_t)min_raw < (int32_t)max_raw) &&
                (int32_t)pos >= (int32_t)min_raw &&
                (int32_t)pos <= (int32_t)max_raw &&
                requested >= (int32_t)min_raw &&
                requested <= (int32_t)max_raw;
            bool reference = a->bench_reference_validated;
            char msg[280];
            int n = snprintf(msg, sizeof(msg),
                "XZ PREFLIGHT | axis=%c reads=%u sw=0x%04X actual=%ld "
                "stored=%ld requested=%ld ref=%u window=%u drive_limits=%u "
                "limits=[%ld,%ld] ACTUATION=%u PRECHECK_ONLY\r\n",
                (i == 0U) ? 'X' : 'Z', (unsigned)feedback,
                (unsigned)sw, (long)(int32_t)pos, (long)(int32_t)stored,
                (long)requested, (unsigned)reference, (unsigned)window,
                (unsigned)drive_limits, (long)(int32_t)min_raw,
                (long)(int32_t)max_raw, (unsigned)LAB_ACTUATION_APPROVED);
            if (n > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                (uint16_t)((n < (int)sizeof(msg)) ? n : (int)sizeof(msg)-1),
                HAL_MAX_DELAY);
        }
#if (LAB_XZ_COORDINATED_ENABLE == 1U)
        motion_xz_report_t r;
        motion_result_t outcome = Motion_ProfilePositionXZ((int32_t)dx, (int32_t)dz,
            MOTION_LAB_MAX_VELOCITY, 5000U, &r);
        char result_msg[280];
        int n = snprintf(result_msg, sizeof(result_msg),
            "XZ EXPERIMENT | result=%d stage=%u HAL=%d X=%ld/%ld Z=%ld/%ld "
            "samples=%u,%u halt_req=%u,%u stop_verified=%u,%u Z_STOP_UNVERIFIED\r\n",
            (int)outcome, (unsigned)r.stage, (int)r.hal_status,
            (long)r.x_position, (long)r.x_target,
            (long)r.z_position, (long)r.z_target,
            (unsigned)r.x_samples_ok, (unsigned)r.z_samples_ok,
            (unsigned)r.x_halt_requested, (unsigned)r.z_halt_requested,
            (unsigned)r.x_stop_observed, (unsigned)r.z_stop_observed);
        if (n > 0) HAL_UART_Transmit(&huart3, (uint8_t *)result_msg,
            (uint16_t)((n < (int)sizeof(result_msg)) ? n : (int)sizeof(result_msg)-1), HAL_MAX_DELAY);
#else
        const char *blocked =
            "XZ MOVE BLOCKED | LAB_XZ_COORDINATED_ENABLE=0; NO_WRITE NO_MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)blocked,
                          (uint16_t)strlen(blocked), HAL_MAX_DELAY);
#endif
        return;
    }
    if (strncmp(cmd, "movesync ", 9) == 0)
    {
        /* Read-only SYNC readiness report. Never sends setpoints or SYNC.
         * A type-1 PDO does not by itself prove deterministic motion: TX
         * completion, per-cycle TPDO freshness, and a verified dual stop are
         * also required. Inspect live configuration, not cached assumptions. */
        long dx = 0L, dz = 0L;
        char extra = '\0';
        if (sscanf(cmd, "movesync %ld %ld %c", &dx, &dz, &extra) != 2 ||
            dx == 0L || dz == 0L ||
            dx < -(long)MOTION_LAB_MAX_DELTA ||
            dx > (long)MOTION_LAB_MAX_DELTA ||
            dz < -(long)MOTION_LAB_MAX_DELTA ||
            dz > (long)MOTION_LAB_MAX_DELTA)
        {
            const char *msg = "MOVESYNC REJECTED | syntax: movesync <dx> <dz>, bounded nonzero deltas; NO_WRITE NO_MOTION\r\n";
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
            return;
        }
        axis_t *axes[2] = { &axis_x, &axis_z };
        const long deltas[2] = { dx, dz };
        bool all_ready = true;
        for (unsigned i = 0U; i < 2U; ++i)
        {
            axis_t *a = axes[i];
            uint32_t actual_raw = 0U, stored_raw = 0U;
            uint32_t min_raw = 0U, max_raw = 0U;
            uint8_t rpdo1_type = 0xFFU, rpdo2_type = 0xFFU;
            uint8_t tpdo2_type = 0xFFU;
            HAL_StatusTypeDef h1 = CANopen_ReadU8(a->node_id, 0x1400U, 2U, &rpdo1_type, 200U);
            HAL_StatusTypeDef h2 = CANopen_ReadU8(a->node_id, 0x1401U, 2U, &rpdo2_type, 200U);
            HAL_StatusTypeDef h3 = CANopen_ReadU8(a->node_id, 0x1801U, 2U, &tpdo2_type, 200U);
            HAL_StatusTypeDef hp = CANopen_ReadU32(a->node_id, 0x6064U, 0U, &actual_raw, 200U);
            HAL_StatusTypeDef ht = CANopen_ReadU32(a->node_id, 0x607AU, 0U, &stored_raw, 200U);
            HAL_StatusTypeDef hmin = CANopen_ReadU32(a->node_id, 0x607DU, 1U, &min_raw, 200U);
            HAL_StatusTypeDef hmax = CANopen_ReadU32(a->node_id, 0x607DU, 2U, &max_raw, 200U);
            bool reads_ok = (h1 == HAL_OK && h2 == HAL_OK && h3 == HAL_OK &&
                hp == HAL_OK && ht == HAL_OK && hmin == HAL_OK && hmax == HAL_OK);
            int32_t actual = (int32_t)actual_raw;
            int64_t target64 = (int64_t)actual + (int64_t)deltas[i];
            bool fits_i32 = target64 >= INT32_MIN && target64 <= INT32_MAX;
            bool window_ok = reads_ok && fits_i32 &&
                Motion_BenchWindowContains(a, actual) &&
                Motion_BenchWindowContains(a, (int32_t)target64);
            bool drive_limits_off = (i == 1U && min_raw == 0U && max_raw == 0U);
            bool limits_ok = reads_ok && fits_i32 &&
                (drive_limits_off ||
                 ((int32_t)min_raw < (int32_t)max_raw &&
                  actual >= (int32_t)min_raw && actual <= (int32_t)max_raw &&
                  target64 >= (int64_t)(int32_t)min_raw &&
                  target64 <= (int64_t)(int32_t)max_raw));
            bool synced_types = reads_ok && rpdo1_type == 1U &&
                rpdo2_type == 1U && tpdo2_type == 1U;
            uint32_t now_ms = HAL_GetTick();
            uint32_t feedback_age = now_ms - a->tpdo2_last_seen_ms;
            bool feedback_fresh = (a->tpdo2_last_seen_ms != 0U &&
                feedback_age <= SYNC_GROUP_FEEDBACK_TIMEOUT_MS);
            bool ref_ok = a->bench_reference_validated;
            bool ready = synced_types && window_ok && limits_ok && ref_ok &&
                feedback_fresh && a->nmt_state == 0x05U;
            if (!ready) all_ready = false;
            char msg[320];
            int n = snprintf(msg, sizeof(msg),
                "MOVESYNC PRECHECK | axis=%c reads=%u rpdo1=%u rpdo2=%u tpdo2=%u "
                "type1=%u pos=%ld stored=%ld requested=%ld ref=%u window=%u "
                "limits=%u DRIVE_LIMITS=%s tpdo_age_ms=%lu tpdo_fresh=%u "
                "nmt=0x%02X ready=%u NO_WRITE NO_MOTION\r\n",
                i == 0U ? 'X' : 'Z', (unsigned)reads_ok,
                (unsigned)rpdo1_type, (unsigned)rpdo2_type, (unsigned)tpdo2_type,
                (unsigned)synced_types, (long)actual, (long)(int32_t)stored_raw,
                (long)(fits_i32 ? target64 : 0), (unsigned)ref_ok,
                (unsigned)window_ok, (unsigned)limits_ok,
                drive_limits_off ? "OFF" : "ON", (unsigned long)feedback_age,
                (unsigned)feedback_fresh, (unsigned)a->nmt_state,
                (unsigned)ready);
            if (n > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                (uint16_t)((n < (int)sizeof(msg)) ? n : (int)sizeof(msg)-1), HAL_MAX_DELAY);
        }
        char msg[180];
        int n = snprintf(msg, sizeof(msg),
            "MOVESYNC BLOCKED | readiness=%u SYNC_TX_ORDER_AND_PER_CYCLE_FEEDBACK_NOT_IMPLEMENTED; NO_WRITE NO_MOTION\r\n",
            (unsigned)all_ready);
        if (n > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
            (uint16_t)((n < (int)sizeof(msg)) ? n : (int)sizeof(msg)-1), HAL_MAX_DELAY);
        return;
    }
    if (strcmp(cmd, "x homing stage2") == 0)
    {
        Console_XHomingStage2();
        return;
    }
    if (strcmp(cmd, "x homing preflight") == 0)
    {
        Console_XHomingPreflight();
        return;
    }
    if (strcmp(cmd, "home x") == 0)
    {
        /* Intentional hard stop: no CAN transmissions, no enable and no
         * homing flag changes. A separate audited implementation is required. */
        const char *msg =
            "X HOME BLOCKED | NOT IMPLEMENTED; NO WRITE, NO ENABLE, NO MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                          (uint16_t)strlen(msg), HAL_MAX_DELAY);
        return;
    }
    if (strcmp(cmd, "x target reconcile") == 0)
    {
#if (LAB_X_TARGET_RECONCILE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U)
        uint16_t sw = 0U;
        uint8_t mode = 0U;
        uint16_t controlword = 0U;
        uint32_t pos_a = 0U, pos_b = 0U;
        uint32_t min_raw = 0U, max_raw = 0U, target_raw = 0U;
        HAL_StatusTypeDef write_result = HAL_ERROR;
        HAL_StatusTypeDef readback_result = HAL_ERROR;
        bool write_attempted = false;
        bool post_safe = false;
        /* The first pass is read-only: no motor command is generated. */
        bool safe = !motion_armed &&
            Motion_GetAuthState(&axis_x) == MOTION_AUTH_DISABLED &&
            !axis_x.safety_gate_ok && axis_x.nmt_state == 0x05U &&
            CANopen_ReadStatusword(1U, &sw, 500U) == HAL_OK &&
            CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED &&
            (sw & 0x0008U) == 0U &&
            CANopen_ReadU8(1U, 0x6061U, 0U, &mode, 500U) == HAL_OK &&
            mode == 3U &&
            CANopen_ReadU16(1U, 0x6040U, 0U, &controlword, 500U) == HAL_OK &&
            (controlword & 0x0010U) == 0U &&
            CANopen_ReadU32(1U, 0x6064U, 0U, &pos_a, 500U) == HAL_OK &&
            CANopen_ReadU32(1U, 0x607DU, 1U, &min_raw, 500U) == HAL_OK &&
            CANopen_ReadU32(1U, 0x607DU, 2U, &max_raw, 500U) == HAL_OK;
        if (safe)
        {
            HAL_Delay(50U);
            safe = CANopen_ReadU32(1U, 0x6064U, 0U, &pos_b, 500U) == HAL_OK;
        }
        int64_t drift = (int64_t)(int32_t)pos_b - (int64_t)(int32_t)pos_a;
        safe = safe && drift >= -1 && drift <= 1 &&
            (int32_t)min_raw < (int32_t)max_raw &&
            (int32_t)pos_b >= (int32_t)min_raw &&
            (int32_t)pos_b <= (int32_t)max_raw;
        if (safe)
        {
            /* Recheck drive state immediately before arming the one-shot
             * download; a previous read does not guarantee current state. */
            safe = !motion_armed &&
                Motion_GetAuthState(&axis_x) == MOTION_AUTH_DISABLED &&
                !axis_x.safety_gate_ok && axis_x.nmt_state == 0x05U &&
                CANopen_ReadStatusword(1U, &sw, 500U) == HAL_OK &&
                CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED &&
                (sw & 0x0008U) == 0U &&
                CANopen_ReadU8(1U, 0x6061U, 0U, &mode, 500U) == HAL_OK &&
                mode == 3U &&
                CANopen_ReadU16(1U, 0x6040U, 0U, &controlword, 500U) == HAL_OK &&
                (controlword & 0x0010U) == 0U;
        }
        if (safe)
        {
            /* Console is the sole SDO transaction owner during this command.
             * This does not provide general cross-task SDO serialization. */
            can_driver_rx_frame_t discarded;
            while (CAN_Driver_PopSDOResponse(&discarded)) {}
            if (CAN_Driver_ArmXTargetWrite(pos_b))
            {
                write_attempted = true;
                write_result = CANopen_SDO_Write32Confirmed(
                    1U, 0x607AU, 0U, pos_b, 500U);
            }
            CAN_Driver_CancelXTargetWrite();

            /* Even after a timeout, a write may have reached the drive.
             * Read back whenever transmission was attempted; do not retry. */
            if (write_attempted)
            {
                can_driver_rx_frame_t stale;
                while (CAN_Driver_PopSDOResponse(&stale)) {}
                readback_result = CANopen_ReadU32(
                    1U, 0x607AU, 0U, &target_raw, 500U);
                post_safe = CANopen_ReadStatusword(1U, &sw, 500U) == HAL_OK &&
                    CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED &&
                    (sw & 0x0008U) == 0U &&
                    CANopen_ReadU8(1U, 0x6061U, 0U, &mode, 500U) == HAL_OK &&
                    mode == 3U &&
                    !motion_armed &&
                    Motion_GetAuthState(&axis_x) == MOTION_AUTH_DISABLED &&
                    !axis_x.safety_gate_ok;
            }
        }
        /* Report VERIFIED only when acknowledgment, readback, and subsequent
         * disabled-state observation all agree. Timeout is never success. */
        bool verified = safe && write_attempted && write_result == HAL_OK &&
                        readback_result == HAL_OK && target_raw == pos_b &&
                        post_safe;
        bool uncertain = write_attempted && !verified;
        char msg[240];
        int len = snprintf(msg, sizeof(msg),
            "X TARGET RECONCILE | checks=%u attempted=%u write=%d "
            "readback=%d actual=%ld target=%ld post_disabled=%u "
            "verified=%u uncertain=%u ACTUATION=0\r\n",
            (unsigned)safe, (unsigned)write_attempted,
            (int)write_result, (int)readback_result,
            (long)(int32_t)pos_b, (long)(int32_t)target_raw,
            (unsigned)post_safe, (unsigned)verified, (unsigned)uncertain);
        if (len > 0)
            HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg) - 1),
                HAL_MAX_DELAY);
#else
        const char *msg =
            "X TARGET RECONCILE BLOCKED | compiled off; NO WRITE, NO MOTION\r\n";
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
#endif
        return;
    }
    if (strcmp(cmd, "x first motion audit") == 0)
    {
        uint16_t sw = 0U;
        uint8_t mode = 0U;
        uint32_t actual = 0U, target = 0U;
        const bool ok =
            CANopen_ReadStatusword(1U, &sw, 500U) == HAL_OK &&
            CANopen_ReadU8(1U, 0x6061U, 0U, &mode, 500U) == HAL_OK &&
            CANopen_ReadU32(1U, 0x6064U, 0U, &actual, 500U) == HAL_OK &&
            CANopen_ReadU32(1U, 0x607AU, 0U, &target, 500U) == HAL_OK;
        const int64_t difference = (int64_t)(int32_t)target -
                                   (int64_t)(int32_t)actual;
        const bool match = ok && difference >= -1 && difference <= 1;
        const bool disabled = ok &&
            CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED;
        const bool in_window = ok &&
            Motion_XBenchWindowContains((int32_t)actual) &&
            Motion_XBenchWindowContains((int32_t)target);
        char msg[250];
        int len = snprintf(msg, sizeof(msg),
            "X FIRST MOTION AUDIT | reads=%u nmt=%02X disabled=%u "
            "mode=%u actual=%ld target=%ld match=%u "
            "window_confirmed=%u window=[%ld,%ld] in_window=%u "
            "homed=%u ref=%u actuation=%u NO_WRITE NO_MOTION\r\n",
            (unsigned)ok, (unsigned)axis_x.nmt_state,
            (unsigned)disabled, (unsigned)mode,
            (long)(int32_t)actual, (long)(int32_t)target,
            (unsigned)match, (unsigned)LAB_X_BENCH_WINDOW_CONFIRMED,
            (long)LAB_X_BENCH_MIN, (long)LAB_X_BENCH_MAX,
            (unsigned)in_window, (unsigned)axis_x.homed,
            (unsigned)axis_x.bench_reference_validated,
            (unsigned)(LAB_ACTUATION_APPROVED != 0U));
        if (len > 0)
            HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                (uint16_t)((len < (int)sizeof(msg)) ? len : (int)sizeof(msg)-1),
                HAL_MAX_DELAY);
        return;
    }
    if (strcmp(cmd, "x ref capture") == 0 ||
        strcmp(cmd, "x ref verify") == 0 ||
        strcmp(cmd, "x ref status") == 0 ||
        strcmp(cmd, "x ref clear") == 0 ||
        strcmp(cmd, "z ref capture") == 0 ||
        strcmp(cmd, "z ref verify") == 0 ||
        strcmp(cmd, "z ref status") == 0 ||
        strcmp(cmd, "z ref clear") == 0)
    {
        Console_AxisRefObservation(cmd, (cmd[0] == 'x') ? &axis_x : &axis_z);
        return;
    }
    if (strcmp(cmd, "x preflight") == 0)
    {
        Console_XPreflight();
        return;
    }

	if (strcmp(cmd, "auth status") == 0)
	{
	    char msg[120];

	    int len = snprintf(
	        msg,
	        sizeof(msg),
	        "AUTH STATUS | X=%d | Z=%d | Armed=%d | XGate=%d | ZGate=%d\r\n",
	        (int)Motion_GetAuthState(&axis_x),
	        (int)Motion_GetAuthState(&axis_z),
	        (int)motion_armed,
	        (int)axis_x.safety_gate_ok,
	        (int)axis_z.safety_gate_ok
	    );

	    HAL_UART_Transmit(
	        &huart3,
	        (uint8_t *)msg,
	        (uint16_t)len,
	        HAL_MAX_DELAY
	    );
	    return;
	}
	if (strcmp(cmd, "tx mailbox test") == 0)
	{
	    if (hcan1.Init.Mode != CAN_MODE_LOOPBACK)
	    {
	        const char *msg =
	            "MAILBOX TEST BLOCKED | LOOPBACK REQUIRED\r\n";

	        HAL_UART_Transmit(
	            &huart3,
	            (uint8_t *)msg,
	            (uint16_t)strlen(msg),
	            100U
	        );
	        return;
	    }

	    CAN_TxHeaderTypeDef header = {0};
	    uint8_t data[8] = {0};
	    uint32_t mailbox = 0U;

	    uint32_t free_before[4] = {0};
	    uint32_t free_after[4] = {0};
	    HAL_StatusTypeDef status[4];

	    header.StdId = 0x303U;
	    header.IDE = CAN_ID_STD;
	    header.RTR = CAN_RTR_DATA;
	    header.DLC = 8U;
	    header.TransmitGlobalTime = DISABLE;

	    for (unsigned i = 0U; i < 4U; ++i)
	    {
	    	HAL_StatusTypeDef wait_status =
	    	    CAN_Driver_WaitTxFree(2U);

	    	if (wait_status != HAL_OK)
	    	{
	    	    free_before[i] =
	    	        HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);

	    	    free_after[i] = free_before[i];
	    	    status[i] = wait_status;
	    	    continue;
	    	}
	    	free_before[i] =
	            HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);

	        status[i] = CAN_Driver_Transmit(
	            &hcan1,
	            &header,
	            data,
	            &mailbox
	        );

	        free_after[i] =
	            HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
	    }

	    for (unsigned i = 0U; i < 4U; ++i)
	    {
	        char msg[140];

	        snprintf(
	            msg,
	            sizeof(msg),
	            "MAILBOX TEST | frame=%u before=%lu "
	            "after=%lu hal=%d\r\n",
	            i + 1U,
	            (unsigned long)free_before[i],
	            (unsigned long)free_after[i],
	            (int)status[i]
	        );

	        HAL_UART_Transmit(
	            &huart3,
	            (uint8_t *)msg,
	            (uint16_t)strlen(msg),
	            100U
	        );
	        HAL_Delay(100U);

	        char final_msg[180];

	        snprintf(
	            final_msg,
	            sizeof(final_msg),
	            "MAILBOX FINAL | free=%lu TSR=0x%08lX "
	            "ESR=0x%08lX PCLK1=%lu\r\n",
	            (unsigned long)HAL_CAN_GetTxMailboxesFreeLevel(&hcan1),
	            (unsigned long)hcan1.Instance->TSR,
	            (unsigned long)hcan1.Instance->ESR,
	            (unsigned long)HAL_RCC_GetPCLK1Freq()
	        );

	        HAL_UART_Transmit(
	            &huart3,
	            (uint8_t *)final_msg,
	            (uint16_t)strlen(final_msg),
	            100U
	        );
	    }

	    return;
	}
	if (strcmp(cmd, "tx diag") == 0)
	{
	    can_driver_tx_diag_t diag = {0};
	    char msg[240];

	    if (CAN_Driver_GetLastTxFailure(&diag))
	    {
	        snprintf(
	            msg,
	            sizeof(msg),
	            "CAN TX FAIL | t=%lu id=0x%03lX "
	            "dlc=%lu free_mb=%lu herr=0x%08lX "
	            "state=%lu policy_ok=%lu hal=%lu\r\n",
	            (unsigned long)diag.timestamp,
	            (unsigned long)diag.cob_id,
	            (unsigned long)diag.dlc,
	            (unsigned long)diag.free_mb,
	            (unsigned long)diag.herr,
	            (unsigned long)diag.can_state,
	            (unsigned long)diag.policy_ok,
	            (unsigned long)diag.hal_status
	        );
	    }
	    else
	    {
	        snprintf(
	            msg,
	            sizeof(msg),
	            "CAN TX DIAG | NO FAILURE RECORDED\r\n"
	        );
	    }

	    HAL_UART_Transmit(
	        &huart3,
	        (uint8_t *)msg,
	        (uint16_t)strlen(msg),
	        100U
	    );

	    return;
	}
	if (strcmp(cmd, "auth test fault x") == 0)
	{
	    Motion_AuthFault(&axis_x);

	    const char *msg =
	        "AUTH TEST | X fault latched | NO MOTION\r\n";

	    HAL_UART_Transmit(
	        &huart3,
	        (uint8_t *)msg,
	        strlen(msg),
	        HAL_MAX_DELAY);

	    return;
	}

	if (strcmp(cmd, "auth test init x") == 0)
	{
	    bool result = Motion_AuthBeginInitialization(&axis_x);

	    char msg[100];
	    int len = snprintf(
	        msg,
	        sizeof(msg),
	        "AUTH INIT TEST | X result=%u | State=%d | NO MOTION\r\n",
	        (unsigned int)result,
	        (int)Motion_GetAuthState(&axis_x)
	    );

	    HAL_UART_Transmit(
	        &huart3,
	        (uint8_t *)msg,
	        (uint16_t)len,
	        HAL_MAX_DELAY);

	    return;
	}

	if (strcmp(cmd, "auth test fault z") == 0)
	{
	    Motion_AuthFault(&axis_z);

	    const char *msg =
	        "AUTH TEST | Z fault latched | NO MOTION\r\n";

	    HAL_UART_Transmit(
	        &huart3,
	        (uint8_t *)msg,
	        strlen(msg),
	        HAL_MAX_DELAY);

	    return;
	}




#if ENABLE_MOTION_COMMANDS == 0U
	if ((strcmp(cmd, "prep x") == 0) ||
	    (strcmp(cmd, "prep z") == 0) ||
	    (strcmp(cmd, "start x") == 0) ||
	    (strcmp(cmd, "start z") == 0) ||
	    (strcmp(cmd, "sync start20") == 0) ||
	    (strcmp(cmd, "sync start10") == 0) ||
	    (strcmp(cmd, "sync start5") == 0) ||
	    (strcmp(cmd, "sync start2") == 0) ||
	    (strcmp(cmd, "measure start20") == 0) ||
	    (strcmp(cmd, "measure start10") == 0) ||
	    (strcmp(cmd, "measure start5") == 0) ||
		(strcmp(cmd, "tpdo sync x") == 0) ||
		(strcmp(cmd, "tpdo sync z") == 0) ||
		(strcmp(cmd, "tpdo sync on") == 0) ||
		(strcmp(cmd, "tpdo sync restore") == 0) ||
		(strcmp(cmd, "restore tpdo x") == 0) ||
		(strcmp(cmd, "restore tpdo z") == 0))
    {
        const char *msg =
            "BLOCKED: Drive preparation disabled.\r\n";

        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)msg,
            strlen(msg),
            HAL_MAX_DELAY
        );

        return;
    }
#endif

    /* Manual X bench-reference review: no homing and no drive writes.
     * A captured encoder reading is NOT a physical home. This command
     * requires a separately reviewed current-session coordinate window.
     * It never changes axis->homed or opens the motion safety gate. */
    if (strcmp(cmd, "x bench ref check") == 0 ||
        strcmp(cmd, "z bench ref check") == 0)
    {
        axis_t *axis = (strstr(cmd, "refok z") != NULL || cmd[0] == 'z') ? &axis_z : &axis_x;
        const unsigned ri = (axis == &axis_x) ? 0U : 1U;
        const char label = (ri == 0U) ? 'X' : 'Z';
        uint16_t sw = 0U;
        uint32_t pos_first = 0U, pos_second = 0U, target = 0U;
        bool reads =
            CANopen_ReadStatusword(axis->node_id, &sw, 500U) == HAL_OK &&
            CANopen_ReadU32(axis->node_id, 0x6064U, 0U, &pos_first, 500U) == HAL_OK &&
            CANopen_ReadU32(axis->node_id, 0x607AU, 0U, &target, 500U) == HAL_OK;
        if (reads)
        {
            HAL_Delay(50U);
            reads = CANopen_ReadU32(axis->node_id, 0x6064U, 0U,
                                   &pos_second, 500U) == HAL_OK;
        }
        const int64_t drift = (int64_t)(int32_t)pos_second -
                              (int64_t)(int32_t)pos_first;
        const int64_t ref_error = (int64_t)(int32_t)pos_second -
                                  (int64_t)ref_observed_position[ri];
        const int64_t target_error = (int64_t)(int32_t)target -
                                     (int64_t)(int32_t)pos_second;
        bool checked = reads && !motion_armed &&
            Motion_GetAuthState(axis) == MOTION_AUTH_DISABLED &&
            !axis->safety_gate_ok && axis->nmt_state == 0x05U &&
            CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED &&
            ref_observation_valid[ri] && drift >= -1 && drift <= 1 &&
            ref_error >= -1 && ref_error <= 1 &&
            target_error >= -1 && target_error <= 1 &&
            Motion_BenchWindowContains(axis, (int32_t)pos_second) &&
            Motion_BenchWindowContains(axis, (int32_t)target) &&
            Motion_TargetWithinDriveLimits(axis->node_id, (int32_t)pos_second) &&
            Motion_TargetWithinDriveLimits(axis->node_id, (int32_t)target);
        /* Do not turn a passing software check into homing or motion approval.
         * Physical reference/stop validation is a separate lab process. */
        axis->bench_reference_validated = false;
        char msg[220];
        int len = snprintf(msg, sizeof(msg),
            "%c BENCH REF CHECK | reads=%u observed=%u stable=%u "
            "window=%u actual=%ld target=%ld checks=%u "
            "homed=0 validated=0 ACTUATION=%u NO_WRITE NO_MOTION\r\n",
            label, (unsigned)reads, (unsigned)ref_observation_valid[ri],
            (unsigned)(reads && drift >= -1 && drift <= 1),
            (unsigned)(ri == 0U ? LAB_X_BENCH_WINDOW_CONFIRMED : LAB_Z_WINDOW_CONFIRMED),
            (long)(int32_t)pos_second, (long)(int32_t)target,
            (unsigned)checked, (unsigned)LAB_ACTUATION_APPROVED);
        if (len > 0)
            HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                (uint16_t)((len < (int)sizeof(msg)) ? len :
                           (int)sizeof(msg)-1), HAL_MAX_DELAY);
        return;
    }

    /* Explicit X-only MANUAL bench reference validation, not homing.
     * No drive writes. Only validate the current-session encoder observation
     * while the drive is disabled, inside the approved coordinate window. */
    if (strcmp(cmd, "refok x") == 0 ||
        strcmp(cmd, "refok z") == 0)
    {
        axis_t *axis = (strstr(cmd, "refok z") != NULL || cmd[0] == 'z') ? &axis_z : &axis_x;
        const unsigned ri = (axis == &axis_x) ? 0U : 1U;
        const char label = (ri == 0U) ? 'X' : 'Z';
        uint16_t sw = 0U;
        uint32_t p1 = 0U, p2 = 0U, target = 0U;
        axis->bench_reference_validated = false; /* fail closed */
        bool reads =
            CANopen_ReadStatusword(axis->node_id, &sw, 500U) == HAL_OK &&
            CANopen_ReadU32(axis->node_id, 0x6064U, 0U, &p1, 500U) == HAL_OK &&
            CANopen_ReadU32(axis->node_id, 0x607AU, 0U, &target, 500U) == HAL_OK;
        if (reads)
        {
            HAL_Delay(50U);
            reads = CANopen_ReadU32(axis->node_id, 0x6064U, 0U, &p2, 500U) == HAL_OK;
        }
        int64_t drift = (int64_t)(int32_t)p2 - (int64_t)(int32_t)p1;
        int64_t reference_error = (int64_t)(int32_t)p2 -
                                  (int64_t)ref_observed_position[ri];
        int64_t target_error = (int64_t)(int32_t)target -
                               (int64_t)(int32_t)p2;
        bool verified = reads && !motion_armed && !axis->homed &&
            (ri == 0U ? LAB_X_BENCH_WINDOW_CONFIRMED : LAB_Z_WINDOW_CONFIRMED) == 1U &&
            ref_observation_valid[ri] && !axis->safety_gate_ok &&
            axis->nmt_state == 0x05U &&
            Motion_GetAuthState(axis) == MOTION_AUTH_DISABLED &&
            CIA402_DecodeState(sw) == CIA402_STATE_SWITCH_ON_DISABLED &&
            drift >= -1 && drift <= 1 &&
            reference_error >= -1 && reference_error <= 1 &&
            target_error >= -1 && target_error <= 1 &&
            Motion_BenchWindowContains(axis, (int32_t)p2) &&
            Motion_BenchWindowContains(axis, (int32_t)target) &&
            Motion_TargetWithinDriveLimits(axis->node_id, (int32_t)p2) &&
            Motion_TargetWithinDriveLimits(axis->node_id, (int32_t)target);
        axis->bench_reference_validated = verified;
        char msg[180];
        int len = snprintf(msg, sizeof(msg),
            "REF %c MANUAL | reads=%u validated=%u actual=%ld target=%ld "
            "homed=%u actuation=%u NO_WRITE NO_MOTION\r\n",
            label, (unsigned)reads, (unsigned)verified,
            (long)(int32_t)p2, (long)(int32_t)target,
            (unsigned)axis->homed, (unsigned)LAB_ACTUATION_APPROVED);
        if (len > 0)
            HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                (uint16_t)((len < (int)sizeof(msg)) ? len :
                           (int)sizeof(msg) - 1), HAL_MAX_DELAY);
        return;
    }

    /* Firmware review: legacy motion commands remain disabled. */
    if ((strcmp(cmd, "move x tiny") == 0) ||
        (strcmp(cmd, "move z tiny") == 0) ||
        (strcmp(cmd, "test z rpdo2") == 0) ||
        (strcmp(cmd, "test x timed") == 0) ||
        (strcmp(cmd, "test x n30") == 0))
    {
        const char *msg =
            "BLOCKED: Legacy motion commands disabled.\r\n";

        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)msg,
            strlen(msg),
            HAL_MAX_DELAY
        );
        return;
    }
    /* Supervised CiA 402 enable; never auto-executes at boot. */
    if ((strcmp(cmd, "enable x") == 0) || (strcmp(cmd, "enable z") == 0))
    {
        axis_t *axis = (cmd[7] == 'x') ? &axis_x : &axis_z;
        uint32_t actual_submode = 0U, actual_raw = 0U, stored_raw = 0U;
        uint16_t statusword = 0U;
        char msg[160];
        motion_result_t result = MOTION_RESULT_COMM_ERROR;
        bool checked = false;
        /* The old stored X target was outside its measured limits. Do not
         * enable torque until the present and stored targets are reconciled. */
        if (LAB_ACTUATION_APPROVED != 0U &&
            Motion_IsPermitted(axis) &&
            Motion_GetAuthState(axis) == MOTION_AUTH_DISABLED &&
            axis->bench_reference_validated &&
            ((axis == &axis_x && LAB_X_BENCH_WINDOW_CONFIRMED == 1U) ||
             (axis == &axis_z && LAB_Z_WINDOW_CONFIRMED == 1U)) &&
            CANopen_ReadU32(axis->node_id, 0x3202U, 0x00U,
                            &actual_submode, 500U) == HAL_OK &&
            CANopen_ReadU32(axis->node_id, 0x6064U, 0x00U,
                            &actual_raw, 500U) == HAL_OK &&
            CANopen_ReadU32(axis->node_id, 0x607AU, 0x00U,
                            &stored_raw, 500U) == HAL_OK &&
            Motion_TargetWithinDriveLimits(axis->node_id, (int32_t)actual_raw) &&
            Motion_TargetWithinDriveLimits(axis->node_id, (int32_t)stored_raw) &&
            (Motion_BenchWindowContains(axis, (int32_t)actual_raw) &&
             Motion_BenchWindowContains(axis, (int32_t)stored_raw)))
        {
            int64_t target_error =
                (int64_t)(int32_t)stored_raw - (int64_t)(int32_t)actual_raw;
            /* Reject an unexpected jump in the drive's previous target. */
            if (target_error >= -1 && target_error <= 1)
            {
                axis->drive_submode_0x3202 = actual_submode;
                checked = true;
                result = Motion_EnableAxis(axis, 1, actual_submode, 1000U);
            }
        }
        HAL_StatusTypeDef sw_status = CANopen_ReadStatusword(
            axis->node_id, &statusword, 100U);
        int len = snprintf(msg, sizeof(msg),
            "ENABLE | node=%u checks=%u result=%d status=%s0x%04X gate=%u\r\n",
            (unsigned int)axis->node_id, (unsigned int)checked,
            (int)result, (sw_status == HAL_OK) ? "" : "UNREADABLE ",
            (unsigned int)statusword, (unsigned int)axis->safety_gate_ok);
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, HAL_MAX_DELAY);
        return;
    }
    /* Software controlled shutdown; not a hardware emergency stop. */
    if ((strcmp(cmd, "disable x") == 0) || (strcmp(cmd, "disable z") == 0))
    {
        axis_t *axis = (cmd[8] == 'x') ? &axis_x : &axis_z;
        uint16_t statusword = 0U;
        uint32_t actual_submode = 0U;
        HAL_StatusTypeDef tx = HAL_ERROR;
        /* The stop frame bypasses the motion gate, but remains restricted
         * to an exact RPDO1 controlword and verified drive submode. */
        if (CANopen_ReadU32(axis->node_id, 0x3202U, 0x00U,
                            &actual_submode, 200U) == HAL_OK)
        {
            axis->drive_submode_0x3202 = actual_submode;
            tx = CANopen_SendRPDO1(axis->rpdo1_cob_id, 0x0006U,
                                   1, actual_submode);
        }
        if (tx == HAL_OK)
            Motion_AuthDisable(axis);
        HAL_StatusTypeDef sw = CANopen_ReadStatusword(axis->node_id,
                                                      &statusword, 100U);
        char msg[140];
        int len = snprintf(msg, sizeof(msg),
            "DISABLE | node=%u tx=%d status_read=%d status=0x%04X\r\n",
            (unsigned int)axis->node_id, (int)tx,
            (int)sw, (unsigned int)statusword);
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, HAL_MAX_DELAY);
        return;
    }
    /* Bench-only bounded relative move (motion is explicitly gated). */
    if ((strncmp(cmd, "move x ", 7) == 0) ||
        (strncmp(cmd, "move z ", 7) == 0))
    {
        axis_t *axis = (cmd[5] == 'x') ? &axis_x : &axis_z;
        char *endptr = NULL;
        long parsed_delta = strtol(cmd + 7, &endptr, 10);
        uint32_t position_raw = 0U;
        int32_t current_position = 0;
        int32_t target_position = 0;
        char msg[240];
        motion_result_t result;

        if ((endptr == cmd + 7) || (*endptr != '\0') ||
            (parsed_delta == 0L) ||
            (parsed_delta < -(long)MOTION_LAB_MAX_DELTA) ||
            (parsed_delta > (long)MOTION_LAB_MAX_DELTA))
        {
            int len = snprintf(msg, sizeof(msg),
                "MOVE REJECTED | Delta must be nonzero and within +/-%ld drive units\r\n",
                (long)MOTION_LAB_MAX_DELTA);
            HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, HAL_MAX_DELAY);
            return;
        }
        /* Do not read position or issue a movement command when unauthorized. */
        if (!Motion_IsPermitted(axis) ||
            Motion_GetAuthState(axis) != MOTION_AUTH_READY ||
            axis->cia402_state != CIA402_STATE_OPERATION_ENABLED ||
            !axis->bench_reference_validated ||
            LAB_ACTUATION_APPROVED == 0U)
        {
            const char *error =
                "MOVE REJECTED | Not armed/READY/reference-approved; NO MOTION\r\n";
            HAL_UART_Transmit(&huart3, (uint8_t *)error, strlen(error), HAL_MAX_DELAY);
            return;
        }
        if (CANopen_ReadU32(axis->node_id, 0x6064U, 0x00U,
                &position_raw, 500U) != HAL_OK)
        {
            const char *error = "MOVE REJECTED | 0x6064 unreadable; NO MOTION\r\n";
            HAL_UART_Transmit(&huart3, (uint8_t *)error, strlen(error), HAL_MAX_DELAY);
            return;
        }
        current_position = (int32_t)position_raw;
        if (!Motion_CalculateBoundedTarget(current_position,
                (int32_t)parsed_delta, &target_position) ||
            !Motion_TargetWithinDriveLimits(axis->node_id, target_position) ||
            (!Motion_BenchWindowContains(axis, current_position) ||
             !Motion_BenchWindowContains(axis, target_position)))
        {
            const char *error = "MOVE REJECTED | Out of bounds; NO MOTION\r\n";
            HAL_UART_Transmit(&huart3, (uint8_t *)error, strlen(error), HAL_MAX_DELAY);
            return;
        }
        /* Open permission only for this checked, synchronous call. */
        axis->safety_gate_ok = true;
        result = Motion_ProfilePosition(axis, target_position,
                                        MOTION_LAB_MAX_VELOCITY, 5000U);
        axis->safety_gate_ok = false;
        if (result != MOTION_RESULT_OK)
            Motion_AuthFault(axis);
        motion_profile_diagnostic_t diag = Motion_GetLastProfileDiagnostic();
        int len = snprintf(msg, sizeof(msg),
            "MOVE X/Z | node=%u start=%ld delta=%ld target=%ld vel=%u result=%d stage=%u hal=%d err=%ld actual_vel=%ld samples=%u\r\n",
            (unsigned int)axis->node_id, (long)current_position,
            parsed_delta, (long)target_position,
            (unsigned int)MOTION_LAB_MAX_VELOCITY, (int)result,
            (unsigned int)diag.stage, (int)diag.hal_status,
            (long)diag.position_error, (long)diag.velocity,
            (unsigned int)diag.samples_ok);
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, HAL_MAX_DELAY);
        return;
    }
    if (strcmp(cmd, "scaling x") == 0)
    {
        Console_PrintScaling(axis_x.node_id);
        return;
    }

    if (strcmp(cmd, "scaling z") == 0)
    {
        Console_PrintScaling(axis_z.node_id);
        return;
    }
    else if (strcmp(cmd, "x stop feedback") == 0)
    {
        /* READ ONLY. Does not send Halt, Quick Stop, or an enable command. */
        motion_x_stop_report_t sample;
        bool ok = Motion_XReadStopFeedback(&sample);
        char msg[230];
        int len = snprintf(msg, sizeof(msg),
            "X STOP FEEDBACK | reads=%u sw=%04X vel=%ld pos1=%ld "
            "pos2=%ld vel_zero=%u stable=%u bit10=%u "
            "STOP_VERIFIED=0 NO_WRITE NO_MOTION\r\n",
            (unsigned)ok, (unsigned)sample.statusword,
            (long)sample.velocity, (long)sample.position_first,
            (long)sample.position_second,
            (unsigned)sample.velocity_near_zero,
            (unsigned)sample.position_stable,
            (unsigned)sample.status_bit10);
        HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                          (uint16_t)len, HAL_MAX_DELAY);
        return;
    }
    else if (strcmp(cmd, "halt x") == 0 ||
             strcmp(cmd, "halt z") == 0)
    {
        axis_t *axis =
            (strcmp(cmd, "halt x") == 0)
            ? &axis_x : &axis_z;

        motion_result_t result = Motion_HaltAxis(axis);

        char msg[100];
        int len = snprintf(
            msg,
            sizeof(msg),
            "HALT | Node=%u | result=%d\r\n",
            axis->node_id,
            (int)result
        );

        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)msg,
            len,
            HAL_MAX_DELAY
        );
        if (axis == &axis_x)
        {
            motion_x_stop_report_t stop = Motion_GetLastXStopReport();
            char detail[180];
            int n = snprintf(detail, sizeof(detail),
                "X STOP RESULT | halt=%u quick_stop=%u quick_tx=%u "
                "verified=%u feedback=%u NO_ESTOP_CLAIM\r\n",
                (unsigned)stop.halt_attempted,
                (unsigned)stop.quick_stop_attempted,
                (unsigned)stop.quick_stop_tx_ok,
                (unsigned)stop.stop_verified,
                (unsigned)stop.feedback_ok);
            HAL_UART_Transmit(&huart3, (uint8_t *)detail,
                              (uint16_t)n, HAL_MAX_DELAY);
        }
        return;
    }
	if (strcmp(cmd, "sync start20") == 0)
	{
	    if (SyncGroup_CanStart(
	            &sync_group,
	            HAL_GetTick()))
	    {
	        SyncGroup_Start(
	            &sync_group,
	            HAL_GetTick());

	        if (CANopen_SYNC_Start(20U) != HAL_OK)
	        {
	            SyncGroup_Abort(
	                &sync_group,
	                SYNC_GROUP_FLAG_NONE);

	            CANopen_SYNC_Stop();

	            motion_armed = false;
	            axis_x.safety_gate_ok = false;
	            axis_z.safety_gate_ok = false;
	        }
	    }
	}
	if (strcmp(cmd, "arm") == 0)
	{
	#if ENABLE_MOTION_COMMANDS == 0U
	    const char *msg =
	        "BLOCKED: Motion disabled at compile time.\r\n";

	    HAL_UART_Transmit(
	        &huart3,
	        (uint8_t *)msg,
	        strlen(msg),
	        HAL_MAX_DELAY
	    );

	    return;
	#else
	    motion_armed = true;

	    const char *msg = "MOTION ARMED\r\n";

	    HAL_UART_Transmit(
	        &huart3,
	        (uint8_t *)msg,
	        strlen(msg),
	        HAL_MAX_DELAY
	    );

	    return;
	#endif
	}
	else if (strcmp(cmd, "disarm") == 0)
	{
		motion_armed = false;
		/* Revoke authorization for both axes independently. */
		Motion_AuthDisable(&axis_x);
		Motion_AuthDisable(&axis_z);
	    const char *msg = "MOTION DISARMED\r\n";

	    HAL_UART_Transmit(
	        &huart3,
	        (uint8_t *)msg,
	        strlen(msg),
	        HAL_MAX_DELAY
	    );

	    return;
	}
	else if (strcmp(cmd, "sync start10") == 0)
	{
	    if (SyncGroup_CanStart(
	            &sync_group,
	            HAL_GetTick()))
	    {
	        SyncGroup_Start(
	            &sync_group,
	            HAL_GetTick());

	        if (CANopen_SYNC_Start(10U) != HAL_OK)
	        {
	            SyncGroup_Abort(
	                &sync_group,
	                SYNC_GROUP_FLAG_NONE);
	            CANopen_SYNC_Stop();

	                motion_armed = false;
	                axis_x.safety_gate_ok = false;
	                axis_z.safety_gate_ok = false;
	        }
	    }
	}
	else if (strcmp(cmd, "sync start5") == 0)
	{
	    if (SyncGroup_CanStart(
	            &sync_group,
	            HAL_GetTick()))
	    {
	        SyncGroup_Start(
	            &sync_group,
	            HAL_GetTick());

	        if (CANopen_SYNC_Start(5U) != HAL_OK)
	        {
	            SyncGroup_Abort(
	                &sync_group,
	                SYNC_GROUP_FLAG_NONE);
	            CANopen_SYNC_Stop();

	            motion_armed = false;
	            axis_x.safety_gate_ok = false;
	            axis_z.safety_gate_ok = false;
	        }
	    }
	}
	else if (strcmp(cmd, "sync start2") == 0)
	{
	    if (SyncGroup_CanStart(
	            &sync_group,
	            HAL_GetTick()))
	    {
	        SyncGroup_Start(
	            &sync_group,
	            HAL_GetTick());

	        if (CANopen_SYNC_Start(2U) != HAL_OK)
	        {
	            SyncGroup_Abort(
	                &sync_group,
	                SYNC_GROUP_FLAG_NONE);
	            CANopen_SYNC_Stop();

	            motion_armed = false;
	            axis_x.safety_gate_ok = false;
	            axis_z.safety_gate_ok = false;
	        }
	    }
	}
	else if (strcmp(cmd, "sync status") == 0)
	{
	    uint32_t now = HAL_GetTick();

	    SyncGroup_Update(&sync_group, now);

	    char msg[320];

	    int len = snprintf(
	        msg,
	        sizeof(msg),
	        "\r\n=== X/Z SYNC STATUS ===\r\n"
	        "Group: %s\r\n"
	        "Flags: 0x%08lX\r\n"
			"X Node: %u | Heartbeat age: %lu ms | Homed: %u | BenchRef: %u | Gate: %u\r\n"
	        "Z Node: %u | Heartbeat age: %lu ms | Homed: %u | BenchRef: %u | Gate: %u\r\n"
	        "X feedback age: %lu ms\r\n"
	        "Z feedback age: %lu ms\r\n"
	        "Heartbeat timeout: %lu ms\r\n"
	        "Feedback timeout: %lu ms\r\n",
	        SyncGroup_StateToString(sync_group.state),
	        (unsigned long)sync_group.flags,
	        (unsigned int)axis_x.node_id,
	        (unsigned long)(axis_x.heartbeat_last_seen_ms ?
	            now - axis_x.heartbeat_last_seen_ms : 0U),
	        (unsigned int)axis_x.homed,
			(unsigned int)axis_x.bench_reference_validated,
	        (unsigned int)axis_x.safety_gate_ok,
	        (unsigned int)axis_z.node_id,
	        (unsigned long)(axis_z.heartbeat_last_seen_ms ?
	            now - axis_z.heartbeat_last_seen_ms : 0U),
	        (unsigned int)axis_z.homed,
			(unsigned int)axis_z.bench_reference_validated,
	        (unsigned int)axis_z.safety_gate_ok,
	        (unsigned long)sync_group.x1_feedback_age_ms,
	        (unsigned long)sync_group.x2_feedback_age_ms,
	        (unsigned long)sync_group.heartbeat_timeout_ms,
	        (unsigned long)sync_group.feedback_timeout_ms
	    );

	    if (len > 0)
	    {
	        uint16_t tx_len =
	            (len < (int)sizeof(msg)) ?
	            (uint16_t)len :
	            (uint16_t)(sizeof(msg) - 1U);

	        HAL_UART_Transmit(
	            &huart3,
	            (uint8_t *)msg,
	            tx_len,
	            HAL_MAX_DELAY
	        );
	    }

	    return;
	}

	else if (strcmp(cmd, "log start") == 0)
	{
	    last_logged_cycle = 0U;
	    TimingLog_Start();
	}
    else if (strcmp(cmd, "log stop") == 0)
    {
        TimingLog_Stop();
    }
    else if (strcmp(cmd, "log clear") == 0)
    {
        TimingLog_Clear();
        last_logged_cycle = 0U;
    }
    else if (strcmp(cmd, "log dump") == 0)
    {
        TimingLog_DumpUART();
    }
    else if (strcmp(cmd, "heartbeat config") == 0)
    {
        CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1017, 0x00, 500);
        CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x1017, 0x00, 500);
    }
    else if (strcmp(cmd, "homing inputs x") == 0)
    {
        CANopen_SDO_ReadAndPrint(1U, 0x60FD, 0x00, 500);
        CANopen_SDO_ReadAndPrint(1U, 0x3240, 0x05, 500);
        CANopen_SDO_ReadAndPrint(1U, 0x3240, 0x01, 500);
        CANopen_SDO_ReadAndPrint(1U, 0x3240, 0x02, 500);
        CANopen_SDO_ReadAndPrint(1U, 0x3240, 0x08, 500);
        CANopen_SDO_ReadAndPrint(1U, 0x3242, 0x02, 500);
        CANopen_SDO_ReadAndPrint(1U, 0x6098, 0x00, 500);
    }
    else if (strcmp(cmd, "homing config") == 0)
    {
        /* X-axis homing parameters */
        CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x6098, 0x00, 500);
        CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x6099, 0x01, 500);
        CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x6099, 0x02, 500);
        CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x609A, 0x00, 500);

        /* Z-axis homing parameters */
        CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6098, 0x00, 500);
        CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6099, 0x01, 500);
        CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6099, 0x02, 500);
        CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x609A, 0x00, 500);
    }
    else if (strcmp(cmd, "verify 1") == 0)
    {
        CANopen_PrintExpectedIds(axis_x.node_id);
        (void)CANopen_VerifyNodeReadOnly(axis_x.node_id);
        (void)CANopen_VerifyPDOIds(axis_x.node_id);
    }
    else if (strcmp(cmd, "verify 3") == 0)
    {
        CANopen_PrintExpectedIds(axis_z.node_id);
        (void)CANopen_VerifyNodeReadOnly(axis_z.node_id);
        (void)CANopen_VerifyPDOIds(axis_z.node_id);
    }
    else if (strcmp(cmd, "move x tiny") == 0)
    {
        motion_result_t result;
        char msg[100];

        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)"MOVE X COMMAND RECEIVED\r\n",
            strlen("MOVE X COMMAND RECEIVED\r\n"),
            HAL_MAX_DELAY
        );

        result = Motion_EnableAxis(
            &axis_x,
            1,
            axis_x.drive_submode_0x3202,
            1000U
        );

        int len = snprintf(
            msg,
            sizeof(msg),
            "Motion_EnableAxis result = %d\r\n",
            (int)result
        );

        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)msg,
            len,
            HAL_MAX_DELAY
        );

        if (result == MOTION_RESULT_OK)
        {
            result = Motion_ProfilePosition(
                &axis_x,
                7,
                8,
                5000U
            );

            len = snprintf(
                msg,
                sizeof(msg),
                "Motion_ProfilePosition result = %d\r\n",
                (int)result
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );
        }
    }

    else if (strcmp(cmd, "check x") == 0)
    {
        CANopen_SDO_ReadAndPrint(
            axis_x.node_id,
            0x6041,
            0x00,
            500
        );

        CANopen_SDO_ReadAndPrint(
            axis_x.node_id,
            0x6061,
            0x00,
            500
        );

        /* Read Quick Stop Option Code (0x605A:00) */
        CANopen_SDO_ReadAndPrint(
            axis_x.node_id,
            0x605A,
            0x00,
            500
        );
        CANopen_SDO_ReadAndPrint(
            axis_x.node_id,
            0x3202,
            0x00,
            500
        );

        CANopen_SDO_ReadAndPrint(
            axis_x.node_id,
            0x60FF,
            0x00,
            500
        );

        CANopen_SDO_ReadAndPrint(
            axis_x.node_id,
            0x6064,
            0x00,
            500
        );
    }

    else if (strcmp(cmd, "prep x") == 0)
    {
        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)"PREP X RECEIVED\r\n",
            strlen("PREP X RECEIVED\r\n"),
            HAL_MAX_DELAY
        );

        /* Force Profile Velocity target to zero */
        (void)CANopen_SDO_Write32(
            axis_x.node_id,
            0x60FF,
            0x00,
            0
        );

        HAL_Delay(50);

        /* Verify zero */
        CANopen_SDO_ReadAndPrint(
            axis_x.node_id,
            0x60FF,
            0x00,
            500
        );

        /* Fresh mode */
        CANopen_SDO_ReadAndPrint(
            axis_x.node_id,
            0x6061,
            0x00,
            500
        );

        /* Fresh submode */
        CANopen_SDO_ReadAndPrint(
            axis_x.node_id,
            0x3202,
            0x00,
            500
        );

        /* Fresh statusword */
        CANopen_SDO_ReadAndPrint(
            axis_x.node_id,
            0x6041,
            0x00,
            500
        );

        /* Fresh actual position */
        CANopen_SDO_ReadAndPrint(
            axis_x.node_id,
            0x6064,
            0x00,
            500
        );
    }
    else if (strcmp(cmd, "tpdo sync x") == 0)
    {
        uint32_t now_ms = HAL_GetTick();

        HAL_StatusTypeDef rx =
            CANopen_TPDOSyncConfig_Request(
                &x_tpdo_sync_config,
                now_ms
            );

        char msg[80];

        int len = snprintf(
            msg,
            sizeof(msg),
            "TPDO SYNC X REQUEST | X=%d\r\n",
            (int)rx
        );

        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)msg,
            len,
            HAL_MAX_DELAY
        );
    }
    else if (strcmp(cmd, "prep z") == 0)
    {
        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)"PREP Z RECEIVED\r\n",
            strlen("PREP Z RECEIVED\r\n"),
            HAL_MAX_DELAY
        );

        /* Force Z velocity target to zero */
        (void)CANopen_SDO_Write32(
            axis_z.node_id,
            0x60FF,
            0x00,
            0
        );

        HAL_Delay(50);

        CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x60FF, 0x00, 500);
        CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6061, 0x00, 500);
        CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x3202, 0x00, 500);
        CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6041, 0x00, 500);
        CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6064, 0x00, 500);
    }
    else if (strcmp(cmd, "start x") == 0)
    {
        CAN_TxHeaderTypeDef nmt_header = {0};
        uint32_t mailbox;
        uint8_t nmt_data[2];

        nmt_header.StdId = 0x000;
        nmt_header.ExtId = 0;
        nmt_header.IDE = CAN_ID_STD;
        nmt_header.RTR = CAN_RTR_DATA;
        nmt_header.DLC = 2;
        nmt_header.TransmitGlobalTime = DISABLE;

        /* NMT Start Remote Node */
        nmt_data[0] = 0x01;
        nmt_data[1] = axis_x.node_id;
        HAL_StatusTypeDef tx_status = CAN_Driver_Transmit(
            &hcan1,
            &nmt_header,
            nmt_data,
            &mailbox
        );

        const char *msg =
            (tx_status == HAL_OK)
            ? "NMT START X QUEUED | Await node-state confirmation\r\n"
            : "NMT START X FAILED | CAN TX rejected or unavailable\r\n";

        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)msg,
            (uint16_t)strlen(msg),
            HAL_MAX_DELAY
        );
    }
        else if (strcmp(cmd, "start z") == 0)
            {
                CAN_TxHeaderTypeDef nmt_header = {0};
                uint32_t mailbox;
                uint8_t nmt_data[2];

                nmt_header.StdId = 0x000;
                nmt_header.ExtId = 0;
                nmt_header.IDE = CAN_ID_STD;
                nmt_header.RTR = CAN_RTR_DATA;
                nmt_header.DLC = 2;
                nmt_header.TransmitGlobalTime = DISABLE;

                /* NMT Start Remote Node */
                nmt_data[0] = 0x01;
                nmt_data[1] = axis_z.node_id;

                if (CAN_Driver_Transmit(
                        &hcan1,
                        &nmt_header,
                        nmt_data,
                        &mailbox) == HAL_OK)
                {
                    HAL_UART_Transmit(
                        &huart3,
                        (uint8_t *)"NMT START z SENT\r\n",
                        strlen("NMT START z SENT\r\n"),
                        HAL_MAX_DELAY
                    );
                }
    }
        else if (strcmp(cmd, "check z") == 0)
        {
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x60FF, 0x00, 500);
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6041, 0x00, 500);
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6064, 0x00, 500);
        }
        else if (strcmp(cmd, "move z tiny") == 0)
        {
            motion_result_t result;
            char msg[100];

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)"MOVE Z COMMAND RECEIVED\r\n",
                strlen("MOVE Z COMMAND RECEIVED\r\n"),
                HAL_MAX_DELAY
            );

            result = Motion_EnableAxis(
                &axis_z,
                1,
                axis_z.drive_submode_0x3202,
                1000U
            );

            int len = snprintf(
                msg,
                sizeof(msg),
                "Motion_EnableAxis Z result = %d\r\n",
                (int)result
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );

            if (result == MOTION_RESULT_OK)
            {
                result = Motion_ProfilePosition(
                    &axis_z,
                    7,      /* current was 1, so +6 counts */
                    8,
                    5000U
                );

                len = snprintf(
                    msg,
                    sizeof(msg),
                    "Motion_ProfilePosition Z result = %d\r\n",
                    (int)result
                );

                HAL_UART_Transmit(
                    &huart3,
                    (uint8_t *)msg,
                    len,
                    HAL_MAX_DELAY
                );
            }
        }
        else if (strcmp(cmd, "diag z") == 0)
        {
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6041, 0x00, 500);
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6061, 0x00, 500);
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6064, 0x00, 500);

            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x607A, 0x00, 500);
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6081, 0x00, 500);

            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6091, 0x01, 500);
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6091, 0x02, 500);
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6092, 0x01, 500);
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x6092, 0x02, 500);

            /* RPDO2 mapping */
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x1601, 0x00, 500);
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x1601, 0x01, 500);
            CANopen_SDO_ReadAndPrint(axis_z.node_id, 0x1601, 0x02, 500);
        }
        else if (strcmp(cmd, "test z rpdo2") == 0)
        {
            char msg[100];

            int len = snprintf(
                msg,
                sizeof(msg),
                "Z RPDO2 COB-ID = 0x%03X\r\n",
                axis_z.rpdo2_cob_id
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );

            HAL_StatusTypeDef result =
                CANopen_SendRPDO2(
                    axis_z.rpdo2_cob_id,
                    7,
                    8
                );

            len = snprintf(
                msg,
                sizeof(msg),
                "RPDO2 send result = %d\r\n",
                (int)result
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );

            HAL_Delay(100);

            CANopen_SDO_ReadAndPrint(
                axis_z.node_id,
                0x607A,
                0x00,
                500
            );

            CANopen_SDO_ReadAndPrint(
                axis_z.node_id,
                0x6081,
                0x00,
                500
            );
        }
        else if (strcmp(cmd, "tpdo sync on") == 0)
        {
            uint32_t now_ms = HAL_GetTick();

            HAL_StatusTypeDef rx =
                CANopen_TPDOSyncConfig_Request(
                    &x_tpdo_sync_config,
                    now_ms
                );

            HAL_StatusTypeDef rz =
                CANopen_TPDOSyncConfig_Request(
                    &z_tpdo_sync_config,
                    now_ms
                );

            char msg[100];

            int len = snprintf(
                msg,
                sizeof(msg),
                "TPDO SYNC REQUEST | X=%d Z=%d\r\n",
                (int)rx,
                (int)rz
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );
        }
        else if (strcmp(cmd, "check tpdo sync") == 0)
        {
            CANopen_SDO_ReadAndPrint(
                axis_x.node_id,
                0x1800,
                0x02,
                500
            );

            CANopen_SDO_ReadAndPrint(
                axis_x.node_id,
                0x1801,
                0x02,
                500
            );

            CANopen_SDO_ReadAndPrint(
                axis_z.node_id,
                0x1800,
                0x02,
                500
            );

            CANopen_SDO_ReadAndPrint(
                axis_z.node_id,
                0x1801,
                0x02,
                500
            );
        }
        else if (strcmp(cmd, "tpdo sync restore") == 0)
        {
            uint32_t now_ms = HAL_GetTick();

            HAL_StatusTypeDef rx =
                CANopen_TPDOSyncConfig_RequestRestore(
                    &x_tpdo_sync_config,
                    now_ms
                );

            HAL_StatusTypeDef rz =
                CANopen_TPDOSyncConfig_RequestRestore(
                    &z_tpdo_sync_config,
                    now_ms
                );

            char msg[100];

            int len = snprintf(
                msg,
                sizeof(msg),
                "TPDO RESTORE REQUEST | X=%d Z=%d\r\n",
                (int)rx,
                (int)rz
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );
        }
        else if (strcmp(cmd, "tpdo status") == 0)
        {
            char msg[180];

            int len = snprintf(
                msg,
                sizeof(msg),
                "TPDO STATUS | "
                "X state=%d err=%d sync=%d | "
                "Z state=%d err=%d sync=%d\r\n",
                (int)x_tpdo_sync_config.state,
                (int)x_tpdo_sync_config.error,
                (int)x_tpdo_sync_config.synchronous_configured,
                (int)z_tpdo_sync_config.state,
                (int)z_tpdo_sync_config.error,
                (int)z_tpdo_sync_config.synchronous_configured
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );
        }
        else if (strcmp(cmd, "tpdo sync z") == 0)
        {
            uint32_t now_ms = HAL_GetTick();

            HAL_StatusTypeDef rz =
                CANopen_TPDOSyncConfig_Request(
                    &z_tpdo_sync_config,
                    now_ms
                );

            char msg[80];

            int len = snprintf(
                msg,
                sizeof(msg),
                "TPDO SYNC Z REQUEST | Z=%d\r\n",
                (int)rz
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );
        }
        else if (strcmp(cmd, "measure start20") == 0)
        {
            TimingLog_Clear();
            TimingLog_Start();

            if (CANopen_SYNC_Start(20U) == HAL_OK)
            {
                HAL_UART_Transmit(
                    &huart3,
                    (uint8_t *)"MEASURE 20MS STARTED\r\n",
                    strlen("MEASURE 20MS STARTED\r\n"),
                    HAL_MAX_DELAY
                );
            }
            else
            {
                TimingLog_Stop();

                HAL_UART_Transmit(
                    &huart3,
                    (uint8_t *)"MEASURE 20MS START FAILED\r\n",
                    strlen("MEASURE 20MS START FAILED\r\n"),
                    HAL_MAX_DELAY
                );
            }
        }
        else if (strcmp(cmd, "measure start10") == 0)
        {
            TimingLog_Clear();
            TimingLog_Start();

            if (CANopen_SYNC_Start(10U) == HAL_OK)
            {
                HAL_UART_Transmit(
                    &huart3,
                    (uint8_t *)"MEASURE 10MS STARTED\r\n",
                    strlen("MEASURE 10MS STARTED\r\n"),
                    HAL_MAX_DELAY
                );
            }
            else
            {
                TimingLog_Stop();

                HAL_UART_Transmit(
                    &huart3,
                    (uint8_t *)"MEASURE 10MS START FAILED\r\n",
                    strlen("MEASURE 10MS START FAILED\r\n"),
                    HAL_MAX_DELAY
                );
            }
        }
        else if (strcmp(cmd, "measure stop") == 0)
        {
            CANopen_SYNC_Stop();
            TimingLog_Stop();

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)"MEASURE STOPPED\r\n",
                strlen("MEASURE STOPPED\r\n"),
                HAL_MAX_DELAY
            );
        }
        else if (strcmp(cmd, "measure status") == 0)
        {
            const canopen_sync_state_t *sync = CANopen_SYNC_GetState();

            char msg[220];

            int len = snprintf(
                msg,
                sizeof(msg),
                "MEASURE STATUS | en=%d cycle=%lu period=%lu "
                "sched=%lu tx=%lu | "
                "Xrx=%lu Xpos=%ld | "
                "Zrx=%lu Zpos=%ld | "
                "log=%d count=%lu\r\n",

                sync ? (int)sync->enabled : -1,
                sync ? (unsigned long)sync->cycle_count : 0UL,
                sync ? (unsigned long)sync->period_ms : 0UL,
                sync ? (unsigned long)sync->scheduled_ts : 0UL,
                sync ? (unsigned long)sync->tx_complete_ts : 0UL,

                (unsigned long)axis_x.tpdo2_rx_dwt,
                (long)axis_x.actual_position,

                (unsigned long)axis_z.tpdo2_rx_dwt,
                (long)axis_z.actual_position,

                (int)TimingLog_IsRunning(),
                (unsigned long)TimingLog_GetCount()
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );
        }
        else if (strcmp(cmd, "restore tpdo x") == 0)
        {
            char msg[100];

            CANopen_NMT_Send(
                axis_x.node_id,
                CANOPEN_NMT_PRE_OPERATIONAL
            );

            HAL_Delay(100);

            HAL_StatusTypeDef r1 =
                CANopen_SDO_Write8(
                    axis_x.node_id,
                    0x1800,
                    0x02,
                    0xFF
                );

            HAL_Delay(50);

            HAL_StatusTypeDef r2 =
                CANopen_SDO_Write8(
                    axis_x.node_id,
                    0x1801,
                    0x02,
                    0xFF
                );

            HAL_Delay(50);

            int len = snprintf(
                msg,
                sizeof(msg),
                "RESTORE X | TPDO1=%d TPDO2=%d\r\n",
                (int)r1,
                (int)r2
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );

            CANopen_NMT_Send(
                axis_x.node_id,
                CANOPEN_NMT_START
            );

            HAL_Delay(100);

            CANopen_SDO_ReadAndPrint(
                axis_x.node_id,
                0x1800,
                0x02,
                500
            );

            CANopen_SDO_ReadAndPrint(
                axis_x.node_id,
                0x1801,
                0x02,
                500
            );
        }
        else if (strcmp(cmd, "restore tpdo z") == 0)
        {
            char msg[100];

            CANopen_NMT_Send(
                axis_z.node_id,
                CANOPEN_NMT_PRE_OPERATIONAL
            );

            HAL_Delay(100);

            HAL_StatusTypeDef r1 =
                CANopen_SDO_Write8(
                    axis_z.node_id,
                    0x1800,
                    0x02,
                    0xFF
                );

            HAL_Delay(50);

            HAL_StatusTypeDef r2 =
                CANopen_SDO_Write8(
                    axis_z.node_id,
                    0x1801,
                    0x02,
                    0xFF
                );

            HAL_Delay(50);

            int len = snprintf(
                msg,
                sizeof(msg),
                "RESTORE Z | TPDO1=%d TPDO2=%d\r\n",
                (int)r1,
                (int)r2
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );

            CANopen_NMT_Send(
                axis_z.node_id,
                CANOPEN_NMT_START
            );

            HAL_Delay(100);

            CANopen_SDO_ReadAndPrint(
                axis_z.node_id,
                0x1800,
                0x02,
                500
            );

            CANopen_SDO_ReadAndPrint(
                axis_z.node_id,
                0x1801,
                0x02,
                500
            );
        }
        else if (strcmp(cmd, "test x timed") == 0)
        {
            motion_result_t result;
            motion_timing_result_t timing;
            char msg[220];

            result = Motion_EnableAxis(
                &axis_x,
                1,
                axis_x.drive_submode_0x3202,
                1000U
            );

            if (result != MOTION_RESULT_OK)
            {
                int len = snprintf(
                    msg,
                    sizeof(msg),
                    "TIMED X ENABLE FAIL | result=%d\r\n",
                    (int)result
                );

                HAL_UART_Transmit(
                    &huart3,
                    (uint8_t *)msg,
                    len,
                    HAL_MAX_DELAY
                );

                return;
            }

            result = Motion_ProfilePositionTimed(
                &axis_x,
                46,
                8U,
                5000U,
                &timing
            );

            int len = snprintf(
                msg,
                sizeof(msg),
                "TIMED X | result=%d start=%ld target=%ld final=%ld "
                "ack=%lu us first=%lu us reached=%lu us settled=%lu us\r\n",
                (int)result,
                (long)timing.start_position,
                (long)timing.target_position,
                (long)timing.final_position,
                (unsigned long)timing.ack_us,
                (unsigned long)timing.first_motion_us,
                (unsigned long)timing.target_reached_us,
                (unsigned long)timing.settled_us
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );
        }
        else if (strcmp(cmd, "test x n30") == 0)
        {
            motion_result_t result;
            motion_timing_result_t timing;

            uint32_t position_raw = 0U;
            int32_t base_position;
            int32_t target;

            char msg[240];

            /* Read fresh starting position */
            if (CANopen_ReadU32(
                    axis_x.node_id,
                    0x6064,
                    0x00,
                    &position_raw,
                    500U) != HAL_OK)
            {
                const char *fail =
                    "X N30 ABORT | could not read starting position\r\n";

                HAL_UART_Transmit(
                    &huart3,
                    (uint8_t *)fail,
                    strlen(fail),
                    HAL_MAX_DELAY
                );

                return;
            }

            base_position = (int32_t)position_raw;

            /* Enable X once */
            result = Motion_EnableAxis(
                &axis_x,
                1,
                axis_x.drive_submode_0x3202,
                1000U
            );

            if (result != MOTION_RESULT_OK)
            {
                int len = snprintf(
                    msg,
                    sizeof(msg),
                    "X N30 ABORT | enable result=%d\r\n",
                    (int)result
                );

                HAL_UART_Transmit(
                    &huart3,
                    (uint8_t *)msg,
                    len,
                    HAL_MAX_DELAY
                );

                return;
            }

            int len = snprintf(
                msg,
                sizeof(msg),
                "X_N30_BEGIN,base=%ld,delta=5,N=30\r\n",
                (long)base_position
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)msg,
                len,
                HAL_MAX_DELAY
            );

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)
                "trial,start,target,final,result,ack_us,first_us,reached_us,settled_us\r\n",
                strlen(
                "trial,start,target,final,result,ack_us,first_us,reached_us,settled_us\r\n"),
                HAL_MAX_DELAY
            );

            for (uint32_t i = 0U; i < 30U; i++)
            {
                /*
                 * Trial 1: base + 5
                 * Trial 2: base
                 * Trial 3: base + 5
                 * ...
                 */
                if ((i % 2U) == 0U)
                    target = base_position + 5;
                else
                    target = base_position;

                result = Motion_ProfilePositionTimed(
                    &axis_x,
                    target,
                    8U,
                    5000U,
                    &timing
                );

                len = snprintf(
                    msg,
                    sizeof(msg),
                    "%lu,%ld,%ld,%ld,%d,%lu,%lu,%lu,%lu\r\n",
                    (unsigned long)(i + 1U),
                    (long)timing.start_position,
                    (long)timing.target_position,
                    (long)timing.final_position,
                    (int)result,
                    (unsigned long)timing.ack_us,
                    (unsigned long)timing.first_motion_us,
                    (unsigned long)timing.target_reached_us,
                    (unsigned long)timing.settled_us
                );

                HAL_UART_Transmit(
                    &huart3,
                    (uint8_t *)msg,
                    len,
                    HAL_MAX_DELAY
                );

                /* Abort immediately on any failed trial */
                if (result != MOTION_RESULT_OK)
                {
                    const char *abort =
                        "X_N30_ABORT\r\n";

                    HAL_UART_Transmit(
                        &huart3,
                        (uint8_t *)abort,
                        strlen(abort),
                        HAL_MAX_DELAY
                    );

                    return;
                }

                HAL_Delay(100);
            }

            const char *done =
                "X_N30_COMPLETE\r\n";

            HAL_UART_Transmit(
                &huart3,
                (uint8_t *)done,
                strlen(done),
                HAL_MAX_DELAY
            );
        }
        else if (strcmp(cmd, "measure start5") == 0)
        {
            TimingLog_Clear();
            TimingLog_Start();

            if (CANopen_SYNC_Start(5U) == HAL_OK)
            {
                HAL_UART_Transmit(
                    &huart3,
                    (uint8_t *)"MEASURE 5MS STARTED\r\n",
                    strlen("MEASURE 5MS STARTED\r\n"),
                    HAL_MAX_DELAY
                );
            }
            else
            {
                TimingLog_Stop();

                HAL_UART_Transmit(
                    &huart3,
                    (uint8_t *)"MEASURE 5MS START FAILED\r\n",
                    strlen("MEASURE 5MS START FAILED\r\n"),
                    HAL_MAX_DELAY
                );
            }
        }
}
void Console_Process(void)
{
    if (!console_command_ready)
    {
        return;
    }

    Console_HandleCommand(console_buffer);

    console_index = 0U;
    console_command_ready = false;

}
void Stage2b_HandleFailure(void)
{
    static bool failure_handled = false;

    if (sync_group.state != SYNC_GROUP_STATE_ABORTED)
    {
        failure_handled = false;
        return;
    }

    if (failure_handled)
    {
        return;
    }
    /*
     * Immediately stop generation of further cyclic traffic.
     */
    CANopen_SYNC_Stop();
    /*
     * Freeze timing capture at the point of failure.
     */
    TimingLog_Stop();

    Motion_AuthFault(&axis_x);
    Motion_AuthFault(&axis_z);

    motion_armed = false;
    failure_handled = true;

}
void TimingLog_DumpUART(void)
{
    if (TimingLog_IsRunning())
    {
        return;
    }

    uint32_t count = TimingLog_GetCount();

    char msg[220];
    int len = snprintf(
        msg,
        sizeof(msg),
        "LOG_BEGIN,count=%lu\r\n"
        "cycle,sync_req,sync_tx,x1_rx,x2_rx,x1_pos,x2_pos,flags\r\n",
        (unsigned long)count
    );

    HAL_UART_Transmit(
        &huart3,
        (uint8_t *)msg,
        len,
        HAL_MAX_DELAY
    );

    for (uint32_t i = 0U; i < count; i++)
    {
        const timing_log_entry_t *entry =
            TimingLog_GetEntry(i);

        if (entry == NULL)
        {
            continue;
        }

        len = snprintf(
            msg,
            sizeof(msg),
            "%lu,%lu,%lu,%lu,%lu,%ld,%ld,%u\r\n",
            (unsigned long)entry->cycle,
            (unsigned long)entry->sync_request_dwt,
            (unsigned long)entry->sync_tx_complete_dwt,
            (unsigned long)entry->x1_tpdo2_rx_dwt,
            (unsigned long)entry->x2_tpdo2_rx_dwt,
            (long)entry->x1_position,
            (long)entry->x2_position,
            entry->flags
        );

        HAL_UART_Transmit(
            &huart3,
            (uint8_t *)msg,
            len,
            HAL_MAX_DELAY
        );
    }

    char end_msg[] = "LOG_END\r\n";

    HAL_UART_Transmit(
        &huart3,
        (uint8_t *)end_msg,
        strlen(end_msg),
        HAL_MAX_DELAY
    );
}
/* USER CODE END 0 */
/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ETH_Init();
  MX_TIM6_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */
  DWT_Init();
  TimingLog_Init();
  CANopen_SYNC_Init();
  HAL_UART_Receive_IT(
      &huart3,
      &console_rx_char,
      1U
  );
  SyncGroup_Init(
      &sync_group,
      &axis_x,
      &axis_z,
      SYNC_GROUP_HEARTBEAT_TIMEOUT_MS,
      SYNC_GROUP_FEEDBACK_TIMEOUT_MS
  );
  CANopen_TPDOSyncConfig_Init(
      &x_tpdo_sync_config,
      axis_x.node_id
  );

  CANopen_TPDOSyncConfig_Init(
      &z_tpdo_sync_config,
      axis_z.node_id
  );
  uint32_t dwt_before = DWT->CYCCNT;
  HAL_Delay(10);
  uint32_t dwt_after = DWT->CYCCNT;

  char dwt_msg[120];

  int dwt_len = snprintf(
      dwt_msg,
      sizeof(dwt_msg),
      "DWT TEST | before=%lu after=%lu delta=%lu\r\n",
      (unsigned long)dwt_before,
      (unsigned long)dwt_after,
      (unsigned long)(dwt_after - dwt_before)
  );

  HAL_UART_Transmit(
      &huart3,
      (uint8_t *)dwt_msg,
      dwt_len,
      HAL_MAX_DELAY
  );
  HAL_TIM_Base_Start_IT(&htim6);
  if (CAN_Driver_Start(&hcan1) != HAL_OK)
  {
      Error_Handler();
  }

  HAL_Delay(100);
  /* =========================================================
   * STAGE 2a EXPECTED CANopen IDs
   *
   * Informational only.
   * Does not communicate with or modify either drive.
   * =========================================================
   */

  CANopen_PrintExpectedIds(axis_x.node_id);
  CANopen_PrintExpectedIds(axis_z.node_id);
  /* X AXIS CHARACTERIZATION - READ ONLY
   * Physical X axis = Node 1.
   */
  /* Device type */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1000, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1018, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1018, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1018, 0x02, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1018, 0x03, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1018, 0x04, 500);

  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x6041, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x6061, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x605A, 0x00, 500);
  /* X-axis stopping configuration — read only */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x605D, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x6084, 0x00, 500);
  /* Quick Stop Deceleration — read only */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x6085, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x3202, 0x00, 500);
  uint32_t drive_submode = 0;

  if (CANopen_ReadU32(
          axis_x.node_id,
          0x3202,
          0x00,
          &drive_submode,
          500) == HAL_OK)
  {
      axis_x.drive_submode_0x3202 = drive_submode;
  }
  /* =========================================================
  * X PDO MAPPING DISCOVERY - READ ONLY *
  * =========================================================
   */

  /* RPDO1 communication */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1400, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1400, 0x02, 500);

  /* RPDO1 mapping */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1600, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1600, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1600, 0x02, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1600, 0x03, 500);

  /* TPDO1 communication */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1800, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1800, 0x02, 500);

  /* TPDO1 mapping */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A00, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A00, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A00, 0x02, 500);

  /* RPDO2 communication */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1401, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1401, 0x02, 500);

  /* RPDO2 mapping */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1601, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1601, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1601, 0x02, 500);

  /* TPDO2 communication */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1801, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1801, 0x02, 500);

  /* TPDO2 mapping */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A01, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A01, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A01, 0x02, 500);
  HAL_Delay(100);
  /* =========================================================
   * X STM32 SDO RTT BASELINE
   * Node 1 = X
   * Object 0x6041:00 Statusword
   * N = 20
   * READ ONLY
   * =========================================================
   */

  uint32_t x_rtt_us = 0;
  uint32_t x_rtt_sum = 0;
  uint32_t x_rtt_min = 0xFFFFFFFF;
  uint32_t x_rtt_max = 0;
  uint32_t x_rtt_ok = 0;

  char x_rtt_msg[120];

  for (uint32_t i = 0; i < 20; i++)
  {
	  if (CANopen_MeasureSDORTT(
	          axis_x.node_id,
	          0x6041,
	          0x00,
	          &x_rtt_us,
	          500) == HAL_OK)
      {
          int len = snprintf(
              x_rtt_msg,
              sizeof(x_rtt_msg),
              "X SDO RTT %lu = %lu us\r\n",
              (unsigned long)(i + 1),
              (unsigned long)x_rtt_us
          );

          HAL_UART_Transmit(
              &huart3,
              (uint8_t *)x_rtt_msg,
              len,
              HAL_MAX_DELAY
          );

          x_rtt_sum += x_rtt_us;

          if (x_rtt_us < x_rtt_min)
              x_rtt_min = x_rtt_us;

          if (x_rtt_us > x_rtt_max)
              x_rtt_max = x_rtt_us;

          x_rtt_ok++;
      }

      HAL_Delay(20);
  }

  if (x_rtt_ok > 0)
  {
      uint32_t x_rtt_avg = x_rtt_sum / x_rtt_ok;

      int len = snprintf(
          x_rtt_msg,
          sizeof(x_rtt_msg),
          "X STM32 RTT RESULT | N=%lu MIN=%lu us AVG=%lu us MAX=%lu us\r\n",
          (unsigned long)x_rtt_ok,
          (unsigned long)x_rtt_min,
          (unsigned long)x_rtt_avg,
          (unsigned long)x_rtt_max
      );

      HAL_UART_Transmit(
          &huart3,
          (uint8_t *)x_rtt_msg,
          len,
          HAL_MAX_DELAY
      );
  }
#if 0
  /* Put Node 1 into Pre-Operational */
  TxHeader.StdId = 0x000;
  TxHeader.ExtId = 0;
  TxHeader.RTR = CAN_RTR_DATA;
  TxHeader.IDE = CAN_ID_STD;
  TxHeader.DLC = 2;
  TxHeader.TransmitGlobalTime = DISABLE;

  TxData[0] = 0x80;
  TxData[1] = axis_x.node_id;

  HAL_CAN_AddTxMessage(
      &hcan1,
      &TxHeader,
      TxData,
      &TxMailbox
  );
  HAL_Delay(100);


  /* =========================================================
   * STM32 SDO RTT BASELINE
   * Node 1 is Pre-Operational
   * Read-only: 0x6041 Statusword
   * =========================================================
   */

  #define SDO_RTT_SAMPLES 20

  uint32_t rtt_us = 0;
  uint32_t rtt_sum = 0;
  uint32_t rtt_min = 0xFFFFFFFF;
  uint32_t rtt_max = 0;
  uint32_t rtt_ok = 0;

  char rtt_msg[120];

  for (uint32_t i = 0; i < SDO_RTT_SAMPLES; i++)
  {
      if (CANopen_MeasureSDORTT(
    		    axis_x.node_id,
    		    0x6041,
              0x00,
              &rtt_us,
              500) == HAL_OK)
      {
          int len = snprintf(
              rtt_msg,
              sizeof(rtt_msg),
              "SDO RTT %lu = %lu us\r\n",
              (unsigned long)(i + 1),
              (unsigned long)rtt_us
          );

          HAL_UART_Transmit(
              &huart3,
              (uint8_t *)rtt_msg,
              len,
              HAL_MAX_DELAY
          );

          rtt_sum += rtt_us;

          if (rtt_us < rtt_min)
              rtt_min = rtt_us;

          if (rtt_us > rtt_max)
              rtt_max = rtt_us;

          rtt_ok++;
      }

      HAL_Delay(20);
  }

  if (rtt_ok > 0)
  {
      uint32_t rtt_avg = rtt_sum / rtt_ok;

      int len = snprintf(
          rtt_msg,
          sizeof(rtt_msg),
          "SDO RTT RESULT | N=%lu MIN=%lu us AVG=%lu us MAX=%lu us\r\n",
          (unsigned long)rtt_ok,
          (unsigned long)rtt_min,
          (unsigned long)rtt_avg,
          (unsigned long)rtt_max
      );

      HAL_UART_Transmit(
          &huart3,
          (uint8_t *)rtt_msg,
          len,
          HAL_MAX_DELAY
      );
  }
  /* NMT Start Node 1 */
  /* =========================================================
   * SYNC OBJECT DISCOVERY - READ ONLY
   * Node 1 is still Pre-Operational
   * =========================================================
   */

  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1005, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1006, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1007, 0x00, 500);

  HAL_Delay(100);
  /* your existing NMT code */
  /* =========================================================
   * TEMPORARY PDO FEEDBACK TIMERS
   * Node 1 is still Pre-Operational here.
   * =========================================================
   */

  /* TPDO1 Event Timer = 100 ms */
  CANopen_SDO_Write16(axis_x.node_id, 0x1800, 0x05, 100);
  HAL_Delay(50);

  /* TPDO2 Event Timer = 100 ms */
  CANopen_SDO_Write16(axis_x.node_id, 0x1801, 0x05, 100);
  HAL_Delay(50);

  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x6041, 0x00, 500);

  char startup_msg[] = "STM32 PDO TEST READY\r\n";
  HAL_UART_Transmit(
      &huart3,
      (uint8_t *)startup_msg,
      strlen(startup_msg),
      HAL_MAX_DELAY
  );

  HAL_Delay(100);

  /* Start Node 1 */
  TxHeader.StdId = 0x000;
  TxHeader.ExtId = 0;
  TxHeader.RTR = CAN_RTR_DATA;
  TxHeader.IDE = CAN_ID_STD;
  TxHeader.DLC = 2;
  TxHeader.TransmitGlobalTime = DISABLE;

  TxData[0] = 0x01;
  TxData[1] = axis_x.node_id;

  HAL_CAN_AddTxMessage(
      &hcan1,
      &TxHeader,
      TxData,
      &TxMailbox
  );
  /* Give Node 1 a moment to enter Operational */
  HAL_Delay(100);


  /* =========================================================
   * ONE-SHOT TPDO1 RTR REQUEST
   * Requests TPDO1 COB-ID 0x181.
   * Does not command motor motion.
   * =========================================================
   */
  CAN_TxHeaderTypeDef rtrHeader = {0};
  uint32_t rtrMailbox;
  uint8_t rtrData[1] = {0};

  rtrHeader.StdId = axis_x.tpdo1_cob_id;
  rtrHeader.ExtId = 0;
  rtrHeader.IDE = CAN_ID_STD;
  rtrHeader.RTR = CAN_RTR_REMOTE;
  rtrHeader.DLC = 0;
  rtrHeader.TransmitGlobalTime = DISABLE;

  HAL_CAN_AddTxMessage(
      &hcan1,
      &rtrHeader,
      rtrData,
      &rtrMailbox
  );
#endif
#if 0
  /* =========================================================
   * ARCHIVED PDO DISCOVERY
   *
   * Mapping discovery already completed.
   * Keep available for diagnostics only.
   * Do not run automatically at startup.
   * =========================================================
   */

  /* RPDO1 communication */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1400, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1400, 0x02, 500);

  /* RPDO1 mapping */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1600, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1600, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1600, 0x02, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1600, 0x03, 500);

  /* TPDO1 communication */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1800, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1800, 0x02, 500);

  /* TPDO1 mapping */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A00, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A00, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A00, 0x02, 500);
  /* =========================================================
   * RPDO2 / TPDO2 READ-ONLY DISCOVERY
   * =========================================================
   */

  /* RPDO2 communication parameters */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1401, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1401, 0x02, 500);

  /* RPDO2 mapping */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1601, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1601, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1601, 0x02, 500);

  /* TPDO2 communication parameters */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1801, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1801, 0x02, 500);

  /* TPDO2 mapping */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A01, 0x00, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A01, 0x01, 500);
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x1A01, 0x02, 500);
#endif
  /* Vendor-specific RPDO1 object — READ ONLY */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x3202, 0x00, 500);
  /* Verify current mode */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x6061, 0x00, 500);

#if 0
/* Old Profile Velocity safety write - disabled for passive Stage 2b boot */
CANopen_SDO_Write32(axis_x.node_id, 0x60FF, 0x00, 0);
HAL_Delay(50);
#endif
  /* Verify Profile Velocity target really is zero */
  uint32_t velocity_target = 0xFFFFFFFF;
  if (CANopen_ReadU32(axis_x.node_id, 0x60FF, 0x00,
                      &velocity_target, 500) == HAL_OK)
  {
      char verify_msg[100];

      int verify_len = snprintf(
          verify_msg,
          sizeof(verify_msg),
          "SAFETY CHECK | 0x60FF = 0x%08lX\r\n",
          velocity_target
      );

      HAL_UART_Transmit(
          &huart3,
          (uint8_t *)verify_msg,
          verify_len,
          HAL_MAX_DELAY
      );
  }
  else
  {
      char fail_msg[] =
          "SAFETY CHECK FAILED | Could not verify 0x60FF\r\n";

      HAL_UART_Transmit(
          &huart3,
          (uint8_t *)fail_msg,
          strlen(fail_msg),
          HAL_MAX_DELAY
      );
  }

  /* Re-read Motor Drive Submode Select */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x3202, 0x00, 500);

  /* Read current Statusword */
  CANopen_SDO_ReadAndPrint(axis_x.node_id, 0x6041, 0x00, 500);
  /* =========================================================
   * ARCHIVED / KNOWN-GOOD SDO PROFILE POSITION TEST
   *
   * Disabled while validating PDO communication.
   * Re-enable only when intentionally testing the old
   * SDO-driven motion path.
   * =========================================================
   */
  /* KEEP ALL YOUR EXISTING PROFILE POSITION CODE HERE */
  /* =========================================================
   * TEMPORARY LAB CHECK - Z AXIS / NODE 3
   * READ ONLY
   * =========================================================
   */
  CANopen_PrintExpectedIds(axis_z.node_id);
  (void)CANopen_VerifyNodeReadOnly(axis_z.node_id);
  (void)CANopen_VerifyPDOIds(axis_z.node_id);
  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
#if 0
/* =========================================================
 * LAB-ONLY PROFILE POSITION MOTION TEST
 *
 * Disabled by default.
 * Firmware must never start motion automatically after boot.
 * =========================================================
 */

motion_result_t motion_result;

/* Enable X through CiA402 state-driven transitions */
motion_result = Motion_EnableAxis(
    &axis_x,
    1,                              /* Profile Position mode */
    axis_x.drive_submode_0x3202,
    1000);

if (motion_result == MOTION_RESULT_OK)
{
    /*
     * Execute Profile Position command.
     * Handshake is handled inside Motion_ProfilePosition():
     *
     * new setpoint
     * → acknowledge = 1
     * → clear new setpoint
     * → acknowledge = 0
     * → target reached
     */
    motion_result = Motion_ProfilePosition(
        &axis_x,
        41,
        8,
        5000);
}

/*
 * Any timeout / communication error / drive fault leaves
 * safety_gate_ok false and prevents another motion command.
 */

#endif
  while (1)
  {
	  Console_Process();
	  SyncGroup_Update(
	      &sync_group,
	      HAL_GetTick()
	  );
	  CANopen_SYNC_CheckTimeout();
	  /* Propagate a latched SYNC TX fault to the group. */
	  if (CANopen_SYNC_HasTxFault())
	  {
	      SyncGroup_Abort(
	          &sync_group,
	          SYNC_GROUP_FLAG_SYNC_TX_FAILED
	      );
	  }

	  Stage2b_HandleFailure();

	  uint32_t now_ms = HAL_GetTick();

	  (void)CANopen_TPDOSyncConfig_Process(
	      &x_tpdo_sync_config,
	      &axis_x,
	      now_ms,
	      500U
	  );

	  (void)CANopen_TPDOSyncConfig_Process(
	      &z_tpdo_sync_config,
	      &axis_z,
	      now_ms,
	      500U
	  );
    /* USER CODE BEGIN 3 */
	  can_driver_rx_frame_t rx_frame;

	  if (CAN_Driver_PopRxTimestamped(&rx_frame))
	  {
	      RxHeader = rx_frame.header;

	      memcpy(
	          RxData,
	          rx_frame.data,
	          sizeof(RxData)
	      );

	      uint32_t rx_dwt_timestamp =
	          rx_frame.dwt_timestamp;
	      if ((RxHeader.IDE == CAN_ID_STD) &&
	          (RxHeader.RTR == CAN_RTR_DATA) &&
	          (RxHeader.StdId >= 0x700U) &&
	          (RxHeader.StdId <= 0x77FU) &&
	          (RxHeader.DLC == 1U))

	      {
	          uint8_t node_id = (uint8_t)(RxHeader.StdId - 0x700);
	          uint8_t nmt_state = RxData[0];
	          static uint32_t last_hb_ms[128] = {0};

	          uint32_t heartbeat_now_ms = HAL_GetTick();
	          uint32_t period_ms = 0;

	          if (last_hb_ms[node_id] != 0)
	          {
	        	  period_ms = heartbeat_now_ms - last_hb_ms[node_id];
	          }
	          last_hb_ms[node_id] = heartbeat_now_ms;
	          if ((axis_x.node_id != 0U) &&
	              (node_id == axis_x.node_id))
	          {
	              axis_x.heartbeat_last_seen_ms = heartbeat_now_ms;
	              axis_x.nmt_state = nmt_state;

	              /* A drive restart invalidates the previous position reference. */
	              if (nmt_state == 0x00U)
	              {
	                  /* Drive restart: previous reference is no longer trusted. */
	                  axis_x.homed = false;
	                  axis_x.bench_reference_validated = false;
                  x_ref_observation_valid = false;

	                  /* Revoke authorization without inventing a new fault.
	                     Existing latched software faults remain latched. */
                  motion_armed = false;
                  Motion_AuthDisable(&axis_x);
	              }
	          }

	          if ((axis_z.node_id != 0U) &&
	              (node_id == axis_z.node_id))
	          {
	              axis_z.heartbeat_last_seen_ms = heartbeat_now_ms;
	              axis_z.nmt_state = nmt_state;
              if (nmt_state == 0x00U) {
                  axis_z.homed = false;
                  axis_z.bench_reference_validated = false;
                  ref_observation_valid[1] = false;
                  Motion_AuthDisable(&axis_z);
              }
	          }
	          const char *state_str;

	          switch (nmt_state)
	          {
	              case 0x00:
	                  state_str = "BOOT-UP";
	                  break;

	              case 0x04:
	                  state_str = "STOPPED";
	                  break;

	              case 0x05:
	                  state_str = "OPERATIONAL";
	                  break;

	              case 0x7F:
	                  state_str = "PRE-OPERATIONAL";
	                  break;

	              default:
	                  state_str = "UNKNOWN";
	                  break;
	          }

	          if ((node_id == axis_x.node_id) ||
	              (node_id == axis_z.node_id))
	          {
	              char hb_msg[120];

	              int hb_len = snprintf(
	                  hb_msg,
	                  sizeof(hb_msg),
	                  "HEARTBEAT | Node=%u | CAN ID=0x%03lX | State=0x%02X (%s) | t=%lu ms | period=%lu ms\r\n",
	                  node_id,
	                  RxHeader.StdId,
	                  nmt_state,
	                  state_str,
	                  (unsigned long)heartbeat_now_ms,
	                  (unsigned long)period_ms
	              );

	              HAL_UART_Transmit(
	                  &huart3,
	                  (uint8_t *)hb_msg,
	                  hb_len,
	                  HAL_MAX_DELAY
	              );
	          }
	      }
	      if (0)
	      {
	          for (uint8_t i = 0; i < RxHeader.DLC; i++)
	          {
	              char byte_msg[8];

	              int byte_len = snprintf(
	                  byte_msg,
	                  sizeof(byte_msg),
	                  " %02X",
	                  RxData[i]
	              );

	              HAL_UART_Transmit(
	                  &huart3,
	                  (uint8_t *)byte_msg,
	                  byte_len,
	                  HAL_MAX_DELAY
	              );
	          }

	          char newline[] = "\r\n";

	          HAL_UART_Transmit(
	              &huart3,
	              (uint8_t *)newline,
	              2,
	              HAL_MAX_DELAY
	          );
	      }
	      CANopen_UpdateAxisFromTPDO1(
	          &axis_x,
	          &RxHeader,
	          RxData,
	          rx_dwt_timestamp);

	      CANopen_UpdateAxisFromTPDO1(
	          &axis_z,
	          &RxHeader,
	          RxData,
	          rx_dwt_timestamp);

	      CANopen_UpdateAxisFromTPDO2(
	          &axis_x,
	          &RxHeader,
	          RxData,
	          rx_dwt_timestamp);

	      CANopen_UpdateAxisFromTPDO2(
	          &axis_z,
	          &RxHeader,
	          RxData,
	          rx_dwt_timestamp);
	      TimingLog_TryRecordCurrentCycle();
		  }
  /* USER CODE END 3 */
}
}
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 3;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  /*hcan1.Init.Mode = CAN_MODE_LOOPBACK;*/
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = ENABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief ETH Initialization Function
  * @param None
  * @retval None
  */
static void MX_ETH_Init(void)
{

  /* USER CODE BEGIN ETH_Init 0 */

  /* USER CODE END ETH_Init 0 */

   static uint8_t MACAddr[6];

  /* USER CODE BEGIN ETH_Init 1 */

  /* USER CODE END ETH_Init 1 */
  heth.Instance = ETH;
  MACAddr[0] = 0x00;
  MACAddr[1] = 0x80;
  MACAddr[2] = 0xE1;
  MACAddr[3] = 0x00;
  MACAddr[4] = 0x00;
  MACAddr[5] = 0x00;
  heth.Init.MACAddr = &MACAddr[0];
  heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
  heth.Init.TxDesc = DMATxDscrTab;
  heth.Init.RxDesc = DMARxDscrTab;
  heth.Init.RxBuffLen = 1524;

  /* USER CODE BEGIN MACADDRESS */

  /* USER CODE END MACADDRESS */

  if (HAL_ETH_Init(&heth) != HAL_OK)
  {
    Error_Handler();
  }

  memset(&TxConfig, 0 , sizeof(ETH_TxPacketConfig));
  TxConfig.Attributes = ETH_TX_PACKETS_FEATURES_CSUM | ETH_TX_PACKETS_FEATURES_CRCPAD;
  TxConfig.ChecksumCtrl = ETH_CHECKSUM_IPHDR_PAYLOAD_INSERT_PHDR_CALC;
  TxConfig.CRCPadCtrl = ETH_CRC_PAD_INSERT;
  /* USER CODE BEGIN ETH_Init 2 */

  /* USER CODE END ETH_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 95;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}
/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        char c = (char)console_rx_char;

        if ((c == '\r') || (c == '\n'))
        {
            if ((console_index > 0U) &&
                (!console_command_ready))
            {
                console_buffer[console_index] = '\0';
                console_command_ready = true;
            }
        }
        else if (!console_command_ready)
        {
            if (console_index <
                (sizeof(console_buffer) - 1U))
            {
                console_buffer[console_index++] = c;
            }
            else
            {
                console_index = 0U;
            }
        }

        HAL_UART_Receive_IT(
            &huart3,
            &console_rx_char,
            1U
        );
    }
}
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0);
    }
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX1);
    }
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX2);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        CANopen_SYNC_TimerTick();

        static uint32_t count = 0;

        count++;

        if (count >= 500)
        {
            count = 0;
            HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
        }
    }
}

void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        CANopen_SYNC_OnTxAbort(CAN_TX_MAILBOX0);
    }
}

void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        CANopen_SYNC_OnTxAbort(CAN_TX_MAILBOX1);
    }
}

void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        CANopen_SYNC_OnTxAbort(CAN_TX_MAILBOX2);
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        CANopen_SYNC_OnCanError(
            HAL_CAN_GetError(hcan)
        );
    }
}


/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
