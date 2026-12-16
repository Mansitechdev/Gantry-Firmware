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
#include "app_config.h"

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
#include "pdo_mode.h"
#include "timing_log.h"
#include "csp_production.h"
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
#if CSP_CYCLE_PERIOD_MS == 10U
#define FIRMWARE_BUILD_NAME "lab-w16-csp-period10"
#elif CSP_CYCLE_PERIOD_MS == 5U
#define FIRMWARE_BUILD_NAME "lab-w16-csp-period5"
#elif CSP_CYCLE_PERIOD_MS == 2U
#define FIRMWARE_BUILD_NAME "lab-w16-csp-period2"
#elif CSP_CYCLE_PERIOD_MS == 1U
#define FIRMWARE_BUILD_NAME "lab-w16-csp-period1"
#endif
/* Review build: production commands stay locked until supervised safety review. */
#ifndef CSP_PRODUCTION_ENABLE
#define CSP_PRODUCTION_ENABLE 0
#endif
#if CSP_PRODUCTION_ENABLE != 0 && CSP_PRODUCTION_ENABLE != 1
#error "CSP_PRODUCTION_ENABLE must be 0 or 1"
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
static volatile bool console_overflow = false;
static bool motion_armed = false;
static volatile uint8_t csp_active_mask;
static volatile bool csp_cancel_requested;
static bool csp_starting;
static uint32_t csp_start_tick;
static volatile bool console_skip_lf;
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

axis_t axis_x = AXIS_INIT(APP_X_NODE_ID);
axis_t axis_z = AXIS_INIT(APP_Z_NODE_ID);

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
		{0x605D, 0x00, "Halt option"},

		/* Read-only torque capability and configuration diagnostics. */
		{0x6502, 0x00, "Supported drive modes"},
		{0x3202, 0x00, "Drive submode"},
		{0x6071, 0x00, "Target torque"},
		{0x6072, 0x00, "Maximum torque"},
		{0x6073, 0x00, "Maximum current"},
		{0x6076, 0x00, "Motor rated torque"},
		{0x6077, 0x00, "Actual torque"},
		{0x6080, 0x00, "Maximum motor speed"},
		{0x6087, 0x00, "Torque slope"},
		{0x60B2, 0x00, "Torque offset"}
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
    uint32_t rx_dwt_timestamp, uint32_t rx_tick_ms
);

void CANopen_UpdateAxisFromTPDO2(
    axis_t *axis,
    CAN_RxHeaderTypeDef *rx_header,
    uint8_t *rx_data,
    uint32_t rx_dwt_timestamp, uint32_t rx_tick_ms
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
    if (!TimingLog_IsRunning()) return;
    canopen_sync_cycle_t cycle = {0};
    if (!CANopen_SYNC_GetCompletedCycle(&cycle) || cycle.cycle == last_logged_cycle)
        return;
    uint32_t now = DWT->CYCCNT;
    uint32_t clocks_per_ms = SystemCoreClock / 1000U;
    uint32_t now_ms = HAL_GetTick();
    if (!axis_x.tpdo1_valid || !axis_z.tpdo1_valid || !axis_x.tpdo2_valid || !axis_z.tpdo2_valid ||
        (uint32_t)(now_ms-axis_x.tpdo1_last_seen_ms)>cycle.period_ms ||
        (uint32_t)(now_ms-axis_z.tpdo1_last_seen_ms)>cycle.period_ms ||
        (uint32_t)(now_ms-axis_x.tpdo2_last_seen_ms)>cycle.period_ms ||
        (uint32_t)(now_ms-axis_z.tpdo2_last_seen_ms)>cycle.period_ms) return;
    /* Diagnostic capture only: both position and status frames must be
     * observed in the completed cycle's conservative timestamp window. */
    if (!CANopen_SYNC_FeedbackIsCurrent(&cycle, axis_x.tpdo1_rx_dwt, now, clocks_per_ms) ||
        !CANopen_SYNC_FeedbackIsCurrent(&cycle, axis_z.tpdo1_rx_dwt, now, clocks_per_ms) ||
        !CANopen_SYNC_FeedbackIsCurrent(&cycle, axis_x.tpdo2_rx_dwt, now, clocks_per_ms) ||
        !CANopen_SYNC_FeedbackIsCurrent(&cycle, axis_z.tpdo2_rx_dwt, now, clocks_per_ms)) return;
    timing_log_entry_t entry = {0};
    entry.cycle = cycle.cycle;
    entry.sync_request_dwt = cycle.scheduled_dwt;
    entry.sync_tx_complete_dwt = cycle.completed_dwt;
    entry.x1_tpdo2_rx_dwt = axis_x.tpdo2_rx_dwt;
    entry.x2_tpdo2_rx_dwt = axis_z.tpdo2_rx_dwt;
    entry.x1_position = axis_x.actual_position;
    entry.x2_position = axis_z.actual_position;
    /* Do not record a snapshot if the scheduler crossed a cycle boundary. */
    canopen_sync_cycle_t confirm = {0};
    if (!CANopen_SYNC_GetCompletedCycle(&confirm) || confirm.cycle != cycle.cycle ||
        confirm.scheduled_dwt != cycle.scheduled_dwt) return;
    if (TimingLog_Record(&entry)) last_logged_cycle = cycle.cycle;
}
bool Motion_IsSystemArmed(void)
{
    /* During the combined CSP startup, prevent additional authorization
     * after cancellation or expiry. This is a cooperative software guard,
     * not a guarantee of physical stopping within the budget. */
    return motion_armed && (!csp_starting || (!csp_cancel_requested &&
        (CANopen_SYNC_IsEnabled() ||
         (uint32_t)(HAL_GetTick()-csp_start_tick)<CSP_STARTUP_REVIEW_BUDGET_MS)));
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
/* A reference command is an operator assertion of physically checked clearance,
 * not homing. Never infer clearance from encoder data. */
static uint32_t boot_count[2];
static uint32_t boot_epoch;
static pdo_mode_t verified_pdo_mode=PDO_MODE_UNKNOWN;
static void Console_SetVerifiedPdoMode(pdo_mode_t mode)
{
    verified_pdo_mode=mode;
    axis_x.csp_pdo_verified=axis_z.csp_pdo_verified=(mode==PDO_MODE_CSP);
}
static uint32_t Console_SessionEpoch(void) { return boot_epoch; }
static const char *Console_PdoModeName(void)
{
    return verified_pdo_mode==PDO_MODE_PP ? "PP" : verified_pdo_mode==PDO_MODE_CSP ? "CSP" : "UNKNOWN";
}
static void Console_Print(const char *msg)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)strlen(msg), 100U);
}
static bool Console_HbFresh(const axis_t *a)
{
    return a->heartbeat_last_seen_ms != 0U &&
        (uint32_t)(HAL_GetTick()-a->heartbeat_last_seen_ms) <= CONSOLE_HEARTBEAT_TIMEOUT_MS;
}
static bool Console_ReadDrive(axis_t *a, int32_t *position, int32_t *velocity)
{
    uint16_t sw=0U; uint8_t mode=0U; uint32_t sub=0U, pos=0U, vel=0U;
    uint32_t epoch=boot_epoch;
    if (CANopen_ReadStatusword(a->node_id,&sw,CONSOLE_DRIVE_READ_TIMEOUT_MS)!=HAL_OK ||
        CANopen_ReadU8(a->node_id,0x6061U,0U,&mode,CONSOLE_DRIVE_READ_TIMEOUT_MS)!=HAL_OK ||
        CANopen_ReadU32(a->node_id,0x3202U,0U,&sub,CONSOLE_DRIVE_READ_TIMEOUT_MS)!=HAL_OK ||
        CANopen_ReadU32(a->node_id,0x6064U,0U,&pos,CONSOLE_DRIVE_READ_TIMEOUT_MS)!=HAL_OK ||
        CANopen_ReadU32(a->node_id,0x606CU,0U,&vel,CONSOLE_DRIVE_READ_TIMEOUT_MS)!=HAL_OK) return false;
    CAN_Driver_ServiceRx();
    if (epoch!=boot_epoch) return false;
    a->statusword=sw; a->cia402_state=CIA402_DecodeState(sw);
    a->current_mode=(int8_t)mode; a->drive_submode_0x3202=sub;
    a->actual_position=(int32_t)pos; *position=(int32_t)pos; *velocity=(int32_t)vel;
    return true;
}
static bool Console_PowerOff(const axis_t *a)
{
    return (a->statusword & 0x0010U)==0U &&
        (a->cia402_state==CIA402_STATE_SWITCH_ON_DISABLED ||
         a->cia402_state==CIA402_STATE_READY_TO_SWITCH_ON);
}
static axis_t *Console_Axis(const char *name)
{
    if (strcmp(name,"x")==0) return &axis_x;
    if (strcmp(name,"z")==0) return &axis_z;
    return NULL;
}
static void Console_Reference(axis_t *a, long minus, long plus)
{
    int32_t p1=0,p2=0,v=0; char msg[180]; uint32_t epoch=boot_epoch;
    if (a==NULL || motion_armed || minus<=0 || plus<=0 || minus>INT32_MAX || plus>INT32_MAX ||
        Motion_GetAuthState(a)!=MOTION_AUTH_DISABLED || !Console_HbFresh(a) ||
        a->nmt_state!=0x05U) goto refused;
    a->bench_window_valid=false; a->bench_reference_validated=false; a->prepared=false;
    if (!Console_ReadDrive(a,&p1,&v) || !Console_PowerOff(a) || v < -1 || v > 1) goto refused;
    HAL_Delay(50U); CAN_Driver_ServiceRx();
    if (!Console_ReadDrive(a,&p2,&v) || !Console_PowerOff(a) || v < -1 || v > 1 ||
        (int64_t)p2-p1 < -1 || (int64_t)p2-p1 > 1 || epoch!=boot_epoch ||
        !Console_HbFresh(a) || a->nmt_state!=0x05U) goto refused;
    int64_t lo=(int64_t)p2-minus, hi=(int64_t)p2+plus;
    if (lo<INT32_MIN || hi>INT32_MAX) goto refused;
    a->bench_min=(int32_t)lo; a->bench_max=(int32_t)hi;
    a->bench_window_valid=true; a->bench_reference_validated=true;
    snprintf(msg,sizeof(msg),"REF | node=%u actual=%ld window=[%ld,%ld] drift=%ld validated=1 MANUAL_CLEARANCE_ONLY\r\n",
        a->node_id,(long)p2,(long)lo,(long)hi,(long)((int64_t)p2-p1)); Console_Print(msg); return;
refused:
    Console_Print("ERR REF | requires disarmed, operational, stationary, power off, checked clearance and valid offsets\r\n");
}
static void Console_Status(void)
{
    axis_t *axes[]={&axis_x,&axis_z}; char msg[256];
    const canopen_sync_state_t *sync=CANopen_SYNC_GetState();
    snprintf(msg,sizeof(msg),"STATUS | build=%s armed=%u rx_drop=%lu SYNC=%s period=%lu cycles=%lu completed=%lu log_count=%lu tx_fault=%u pending=%u PDO=%s CSP=%s\r\n",
        FIRMWARE_BUILD_NAME,(unsigned)motion_armed,(unsigned long)CAN_Driver_GetRxDroppedCount(),
        CANopen_SYNC_IsEnabled()?"ON":"OFF",(unsigned long)sync->period_ms,(unsigned long)sync->cycle_count,
        (unsigned long)sync->completed_cycle_count,(unsigned long)TimingLog_GetCount(),
        (unsigned)CANopen_SYNC_HasTxFault(),(unsigned)sync->tx_pending,Console_PdoModeName(),CSP_PRODUCTION_ENABLE?"BENCH_ENABLED":"BLOCKED"); Console_Print(msg);
    if (CANopen_SYNC_IsEnabled() || sync->tx_pending) {
        /* Cached synchronous feedback only; avoid a long SDO dump. */
        uint32_t clocks=SystemCoreClock/1000U, now=DWT->CYCCNT;
        for (unsigned i=0;i<2;i++) {
            axis_t *a=axes[i];
            unsigned long age1=(a->tpdo1_rx_dwt && clocks)?(unsigned long)((uint32_t)(now-a->tpdo1_rx_dwt)/clocks):UINT32_MAX;
            unsigned long age2=(a->tpdo2_rx_dwt && clocks)?(unsigned long)((uint32_t)(now-a->tpdo2_rx_dwt)/clocks):UINT32_MAX;
            snprintf(msg,sizeof(msg),"SYNC AXIS %c | nmt=%02X sw=%04X mode=%d actual=%ld hb=%u tpdo1_age_ms=%lu tpdo2_age_ms=%lu CACHED\r\n",
                i?'Z':'X',a->nmt_state,a->statusword,a->current_mode,(long)a->actual_position,
                (unsigned)Console_HbFresh(a),age1,age2); Console_Print(msg);
        }
        return;
    }
    for (unsigned i=0;i<2;i++) {
        axis_t *a=axes[i]; int32_t p=0,v=0; uint32_t t=0,tv=0,lo=0,hi=0;
        bool ok=Console_ReadDrive(a,&p,&v) &&
            CANopen_ReadU32(a->node_id,0x607AU,0U,&t,200U)==HAL_OK &&
            CANopen_ReadU32(a->node_id,0x60FFU,0U,&tv,200U)==HAL_OK &&
            CANopen_ReadU32(a->node_id,0x607DU,1U,&lo,200U)==HAL_OK &&
            CANopen_ReadU32(a->node_id,0x607DU,2U,&hi,200U)==HAL_OK;
        snprintf(msg,sizeof(msg),"AXIS %c | reads=%u hb=%u boot=%lu nmt=%02X sw=%04X mode=%d auth=%d ref=%u window=[%ld,%ld] actual=%ld vel=%ld target=%ld target_vel=%ld limits=[%ld,%ld]\r\n",
          i?'Z':'X',(unsigned)ok,(unsigned)Console_HbFresh(a),(unsigned long)boot_count[i],a->nmt_state,a->statusword,a->current_mode,(int)Motion_GetAuthState(a),
          (unsigned)a->bench_window_valid,(long)a->bench_min,(long)a->bench_max,(long)p,(long)v,(long)(int32_t)t,(long)(int32_t)tv,(long)(int32_t)lo,(long)(int32_t)hi); Console_Print(msg);
    }
}
/* Shutdown can remove holding torque. Z must be physically supported and
 * assessed by the supervising operator before a disable request. */
static bool Console_Disable(axis_t *a)
{
    int32_t p=0,v=0; uint32_t epoch=boot_epoch;
    a->safety_gate_ok=false;
    if (!Console_ReadDrive(a,&p,&v) || v < -1 || v > 1 || epoch!=boot_epoch) goto failed;
    if (!Console_PowerOff(a)) {
        if (a->nmt_state!=0x05U || a->current_mode==0 || v < -1 || v > 1 ||
            epoch!=boot_epoch || CANopen_SendRPDO1(a->rpdo1_cob_id,0x0006U,a->current_mode,a->drive_submode_0x3202)!=HAL_OK) goto failed;
        uint32_t start=HAL_GetTick(); bool confirmed=false;
        do { confirmed=Console_ReadDrive(a,&p,&v) && Console_PowerOff(a) && v>=-1 && v<=1 && epoch==boot_epoch;
             if (confirmed) break;
             HAL_Delay(10U); CAN_Driver_ServiceRx();
        } while ((uint32_t)(HAL_GetTick()-start)<1000U);
        if (!confirmed) goto failed;
    }
    Motion_AuthDisable(a); a->bench_window_valid=false; a->bench_reference_validated=false;
    return true;
failed:
    Motion_AuthFault(a); a->bench_window_valid=false; a->bench_reference_validated=false; return false;
}
static void Console_InvalidatePdoState(void)
{
    Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
    motion_armed=false;
    axis_x.bench_window_valid=axis_z.bench_window_valid=false;
    axis_x.bench_reference_validated=axis_z.bench_reference_validated=false;
    axis_x.prepared=axis_z.prepared=false;
    axis_x.config_write_active=axis_z.config_write_active=false;
}
static void Console_PdoDiagnostic(const char *action, bool ok, const pdo_mode_diag_t *d)
{
    char msg[220];
    snprintf(msg,sizeof(msg),"%s | result=%u PDO=%s stage=%u node=%u index=0x%04X sub=%u expected=0x%08lX observed=0x%08lX may_have_changed=%u\r\n",
        action,ok?0U:1U,Console_PdoModeName(),d->stage,d->node,d->index,d->subindex,
        (unsigned long)d->expected,(unsigned long)d->observed,(unsigned)d->may_have_changed); Console_Print(msg);
}
static void Console_PdoMode(pdo_mode_t requested)
{
    pdo_mode_diag_t d={0};
    if (motion_armed || CANopen_SYNC_IsEnabled() || CANopen_SYNC_GetState()->tx_pending) {
        Console_Print("ERR PDO MODE | requires disarmed, SYNC off and idle, both axes power off\r\n"); return;
    }
    Console_InvalidatePdoState();
    bool ok=PdoMode_Configure(&axis_x,&axis_z,requested,Console_SessionEpoch,&d);
    if (ok) Console_SetVerifiedPdoMode(requested);
    if (!ok && d.may_have_changed) { Motion_AuthFault(&axis_x); Motion_AuthFault(&axis_z); }
    Console_PdoDiagnostic("PDO MODE",ok,&d);
    if (!ok && d.may_have_changed) Console_Print("ERR PDO PARTIAL | inspect both drives; no automatic rollback; references invalid\r\n");
}
static bool Console_SyncBothOff(void)
{
    int32_t p=0,v=0; uint32_t epoch=boot_epoch;
    axis_t *axes[2]={&axis_x,&axis_z};
    if (motion_armed) return false;
    for (unsigned i=0;i<2;i++) {
        axis_t *a=axes[i];
        if (Motion_GetAuthState(a)!=MOTION_AUTH_DISABLED || !Console_HbFresh(a) ||
            !Console_ReadDrive(a,&p,&v) || !Console_PowerOff(a) || v < -1 || v > 1 ||
            !Console_HbFresh(a) || epoch!=boot_epoch) return false;
    }
    return true;
}
/* CSP production preflight is separate from the periodic transport: SDO
 * reads are forbidden once the target-gated scheduler has started. */
static bool Console_CspSession(void *context)
{
    const uint32_t *epoch=context;
    return *epoch==boot_epoch && Motion_IsSystemArmed() && verified_pdo_mode==PDO_MODE_CSP;
}
static bool Console_CspCancelled(void *context)
{
    (void)context; return csp_cancel_requested;
}
static bool Console_CspReadDrive(void *context, axis_t *axis, int32_t *position, int32_t *velocity)
{
    const uint32_t *epoch=context;
    return *epoch==boot_epoch && Console_ReadDrive(axis,position,velocity) && *epoch==boot_epoch;
}
/* Post-run session check deliberately does not require arming: motion is
 * already inhibited. Observation cannot authorize or resend a shutdown. */
static bool Console_CspStopSession(void *context)
{
    return *(const uint32_t *)context==boot_epoch && !motion_armed &&
        !CANopen_SYNC_IsEnabled() && !CANopen_SYNC_GetState()->tx_pending &&
        !CANopen_SYNC_GetState()->pending_target;
}
static bool Console_CspStopRead(void *context, axis_t *a, int32_t *p, int32_t *v)
{
    return Console_CspStopSession(context) && Console_HbFresh(a) &&
        Console_ReadDrive(a,p,v) && Console_HbFresh(a) && Console_CspStopSession(context);
}
static void Console_CspStopPause(void *context)
{
    (void)context; HAL_Delay(10U); CAN_Driver_ServiceRx();
}
static void Console_CspRun(uint8_t mask, const int32_t delta[2])
{
    if (!CSP_PRODUCTION_ENABLE) {
        Console_Print("ERR CSP | production commands blocked in review build\r\n"); return;
    }
    if (CANopen_SYNC_IsEnabled() || CANopen_SYNC_GetState()->tx_pending ||
        CANopen_SYNC_GetState()->pending_target || TimingLog_IsRunning()) {
        Console_Print("ERR CSP START | existing transport/log active; no enable attempted; inspect status\r\n");
        return;
    }
    csp_cancel_requested=false;
    csp_start_tick=HAL_GetTick();
    csp_starting=true;
    csp_active_mask=mask;
    uint32_t epoch=boot_epoch;
    const csp_production_hooks_t hooks={.context=&epoch,.session_ok=Console_CspSession,
        .cancelled=Console_CspCancelled,.heartbeat_timeout_ms=CONSOLE_HEARTBEAT_TIMEOUT_MS,
        .clocks_per_ms=SystemCoreClock/1000U,.read_drive=Console_CspReadDrive};
    csp_production_report_t r=CspProduction_PrepareAndRun(mask,delta,&hooks);
    csp_starting=false;
    csp_active_mask=0U;
    motion_armed=false;
    /* Motion_AuthDisable explicitly retains MOTION_AUTH_FAULT. */
    Motion_AuthDisable(&axis_x); Motion_AuthDisable(&axis_z);
    /* Both requests have been attempted before any blocking readback. A
     * successful enqueue does not prove a stop. Never retry automatically.
     * Observe BOTH axes; a pre-existing, unowned powered axis is a refusal,
     * not authorization to remove its holding torque automatically. */
    csp_stop_observation_t stop=CspProduction_ObserveStop(&epoch,
        Console_CspStopSession,Console_CspStopRead,Console_CspStopPause);
    uint8_t observed=stop.observed_mask;
    if (!(observed&1U)) Motion_AuthFault(&axis_x);
    if (!(observed&2U)) Motion_AuthFault(&axis_z);
    const bool success=r.run.reason==CSP_CHECK_OK && r.clean_finished &&
        r.shutdown_enqueued_mask==mask && observed==3U;
    if (!success) Console_InvalidatePdoState();
    char msg[360];
    snprintf(msg,sizeof(msg),"CSP RUN | result=%u reason=%u attempted=%lu accepted=%lu clean=%u max_ex=%lu max_ez=%lu max_diff=%lu x=%ld z=%ld final_mask=%u initial_off=%u enable_attempt=%u stop_attempt=%u stop_enqueue=%u off_observed=%u POWER_OFF_NOT_SAFETY_RATED\r\n",
        success?0U:1U,(unsigned)r.run.reason,(unsigned long)r.run.attempted_cycles,(unsigned long)r.run.accepted_cycles,
        (unsigned)r.clean_finished,(unsigned long)r.run.max_follow_error[0],
        (unsigned long)r.run.max_follow_error[1],(unsigned long)r.run.max_axis_error_difference,
        (long)r.run.final_position[0],(long)r.run.final_position[1],(unsigned)r.run.final_valid_mask,
        (unsigned)r.initial_off_mask,(unsigned)r.enable_attempted_mask,
        (unsigned)r.shutdown_attempted_mask,(unsigned)r.shutdown_enqueued_mask,(unsigned)observed);
    Console_Print(msg);
    snprintf(msg,sizeof(msg),"CSP STOP OBS | elapsed_ms=%lu reads=%u off=%u x_attempts=%lu z_attempts=%lu x_sw=%04X z_sw=%04X x_vel=%ld z_vel=%ld LAST_READ_ONLY\r\n",
        (unsigned long)stop.elapsed_ms,(unsigned)stop.read_mask,(unsigned)observed,
        (unsigned long)stop.attempts[0],(unsigned long)stop.attempts[1],
        (unsigned)stop.statusword[0],(unsigned)stop.statusword[1],
        (long)stop.velocity[0],(long)stop.velocity[1]); Console_Print(msg);
    if (observed!=3U || (r.shutdown_attempted_mask & ~r.shutdown_enqueued_mask)!=0U)
        Console_Print("ERR CSP STOP NOT VERIFIED | use supervised recovery; do not rearm\r\n");
    if (!r.started) Console_Print("ERR CSP START REFUSED | no cyclic targets sent; inspect stop and enable masks\r\n");
}

void Console_HandleCommand(const char *cmd)
{
    char axis_name[8], action[12], extra;
    long minus=0,plus=0;
    CAN_Driver_ServiceRx();
    if (strcmp(cmd,"status")==0) { Console_Status(); return; }
    if (strcmp(cmd,"log start")==0) {
        if (!CANopen_SYNC_IsEnabled() || CANopen_SYNC_HasTxFault() || motion_armed ||
            !Console_PowerOff(&axis_x) || !Console_PowerOff(&axis_z) || TimingLog_IsRunning()) {
            Console_Print("ERR LOG START | requires idle-drive SYNC diagnostic active, capture stopped\r\n"); return;
        }
        TimingLog_Start(); last_logged_cycle=0U;
        Console_Print("LOG START | diagnostic capture, old records cleared\r\n"); return;
    }
    if (strcmp(cmd,"log stop")==0) {
        TimingLog_Stop(); Console_Print("LOG STOP | capture stopped\r\n"); return;
    }
    if (strcmp(cmd,"sync off")==0) {
        TimingLog_Stop();
        CANopen_SYNC_Stop(); /* Desk scheduler cannot coexist with enabled motion. */
        uint32_t start=HAL_GetTick();
        while (CANopen_SYNC_GetState()->tx_pending && (uint32_t)(HAL_GetTick()-start)<50U) {
            CAN_Driver_ServiceRx(); HAL_Delay(1U);
        }
        Console_Print(CANopen_SYNC_GetState()->tx_pending?"ERR SYNC OFF | pending frame unresolved\r\n":"SYNC OFF | result=0 pending=0\r\n"); return;
    }
    if (strcmp(cmd,"sync reset")==0) {
        bool ok=!CANopen_SYNC_IsEnabled() && !CANopen_SYNC_GetState()->tx_pending &&
            Console_SyncBothOff() && CANopen_SYNC_ResetFault()==HAL_OK;
        Console_Print(ok?"SYNC RESET | result=0\r\n":"ERR SYNC RESET | stop, verify both drives disabled and resolve CAN fault first\r\n"); return;
    }
    if (strncmp(cmd,"sync on",7U)==0) {
        if (strcmp(cmd,"sync on 10")!=0 || motion_armed || CANopen_SYNC_IsEnabled() ||
            CANopen_SYNC_GetState()->tx_pending || CANopen_SYNC_HasTxFault() || verified_pdo_mode!=PDO_MODE_CSP) {
            Console_Print("ERR SYNC ON | 10 ms only; requires verified CSP PDO mode, disarmed, no SYNC fault\r\n"); return;
        }
        pdo_mode_diag_t d={0};
        if (!PdoMode_Verify(&axis_x,&axis_z,PDO_MODE_CSP,Console_SessionEpoch,&d)) {
            Console_InvalidatePdoState(); Console_PdoDiagnostic("SYNC VERIFY",false,&d); return;
        }
        axis_x.tpdo1_valid=axis_x.tpdo2_valid=false;
        axis_z.tpdo1_valid=axis_z.tpdo2_valid=false;
        bool ok=CANopen_SYNC_Start(10U)==HAL_OK;
        Console_Print(ok?"SYNC ON | result=0 period=10 DISABLED-DRIVE DIAGNOSTIC ONLY\r\n":"ERR SYNC ON | controller not idle or faulted\r\n"); return;
    }
    /* The desk-only SYNC checkpoint cannot enable or move any drive.
     * Retain status, stop/fault inspection and diagnostic access only. */
    if (CANopen_SYNC_IsEnabled() || CANopen_SYNC_GetState()->tx_pending) {
        if (strcmp(cmd,"tx diag")!=0 && strncmp(cmd,"csp inspect",11U)!=0 &&
            strcmp(cmd,"halt x")!=0 && strcmp(cmd,"halt z")!=0) {
            Console_Print("ERR COMMAND | SYNC diagnostic active; stop SYNC before configuration or motion\r\n"); return;
        }
    }
    if (strcmp(cmd,"pdo mode pp")==0 || strcmp(cmd,"pdo mode csp")==0) {
        Console_PdoMode(strcmp(cmd,"pdo mode csp")==0?PDO_MODE_CSP:PDO_MODE_PP); return;
    }
    if (sscanf(cmd,"ref %7s %ld %ld %c",axis_name,&minus,&plus,&extra)==3) {
        Console_Reference(Console_Axis(axis_name),minus,plus); return;
    }
    if (sscanf(cmd,"nmt %11s %7s %c",action,axis_name,&extra)==2) {
        bool pre=strcmp(action,"preop")==0;
        if (!pre && strcmp(action,"start")!=0) { Console_Print("ERR NMT action\r\n"); return; }
        axis_t *one=Console_Axis(axis_name); bool all=strcmp(axis_name,"all")==0;
        if ((!one && !all) || motion_armed) { Console_Print("ERR NMT | disarm first; x/z/all only\r\n"); return; }
        Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
        axis_t *axes[]={&axis_x,&axis_z};
        for (unsigned i=0;i<2;i++) if (all || axes[i]==one) {
            axis_t *a=axes[i]; int32_t p=0,v=0; char msg[100];
            bool ok=(!pre || (Console_ReadDrive(a,&p,&v) && Console_PowerOff(a))) &&
                CANopen_NMT_Send(a->node_id,pre?CANOPEN_NMT_PRE_OPERATIONAL:CANOPEN_NMT_START)==HAL_OK;
            if (ok) { uint32_t start=HAL_GetTick();
                do { CAN_Driver_ServiceRx(); if (a->nmt_state==(pre?0x7FU:0x05U) && Console_HbFresh(a)) break; HAL_Delay(1U); }
                while ((uint32_t)(HAL_GetTick()-start)<CONSOLE_NMT_WAIT_MS);
                ok=a->nmt_state==(pre?0x7FU:0x05U) && Console_HbFresh(a); }
            snprintf(msg,sizeof(msg),"NMT | node=%u result=%u state=0x%02X\r\n",a->node_id,ok?0U:1U,a->nmt_state); Console_Print(msg);
        } return;
    }
    if (strcmp(cmd,"arm")==0) {
        bool x=axis_x.bench_window_valid && axis_x.bench_reference_validated && axis_x.nmt_state==0x05U && Console_HbFresh(&axis_x) && Motion_GetAuthState(&axis_x)!=MOTION_AUTH_FAULT;
        bool z=axis_z.bench_window_valid && axis_z.bench_reference_validated && axis_z.nmt_state==0x05U && Console_HbFresh(&axis_z) && Motion_GetAuthState(&axis_z)!=MOTION_AUTH_FAULT;
        if (!x && !z) { Console_Print("ERR ARM | no valid operational reference\r\n"); return; }
        motion_armed=true; Console_Print("ARM | armed=1 NO_AUTOMATIC_MOTION\r\n"); return;
    }
    if (sscanf(cmd,"enable %7s %11s %c",axis_name,action,&extra)==2) {
        axis_t *a=Console_Axis(axis_name); int32_t p=0,v=0; char msg[128];
        motion_result_t result=MOTION_RESULT_COMM_ERROR;
        if (a && strcmp(action,"pp")==0 && motion_armed && Console_HbFresh(a) && Console_ReadDrive(a,&p,&v)) {
            uint8_t t1=0,t2=0;
            if (CANopen_ReadU8(a->node_id,0x1400U,2U,&t1,200U)==HAL_OK &&
                CANopen_ReadU8(a->node_id,0x1401U,2U,&t2,200U)==HAL_OK && t1==255U && t2==255U)
                result=Motion_EnableAxis(a,1,a->drive_submode_0x3202,1000U);
            else Console_Print("ERR ENABLE | PP requires asynchronous RPDO1/RPDO2 type 255\r\n");
        }
        else if (a && strcmp(action,"csp")==0) {
            /* No standalone powered CSP state between UART commands. */
            Console_Print("ERR ENABLE CSP | standalone enable refused; combined command owns startup\r\n");
        }
        snprintf(msg,sizeof(msg),"ENABLE | axis=%s result=%d mode=%d prepared=%u sw=0x%04X\r\n",axis_name,(int)result,a?a->current_mode:0,a?(unsigned)a->prepared:0U,a?a->statusword:0U); Console_Print(msg); return;
    }
    if (strcmp(cmd,"disarm")==0) {
        motion_armed=false; Motion_AuthDisable(&axis_x); Motion_AuthDisable(&axis_z);
        Console_Print("DISARM | software authorization revoked; holding torque not changed\r\n"); return;
    }
    if (sscanf(cmd,"disable %7s %c",axis_name,&extra)==1) {
        bool all=strcmp(axis_name,"all")==0;
        axis_t *a=all?NULL:Console_Axis(axis_name);
        if (!all && !a) { Console_Print("ERR DISABLE axis\r\n"); return; }
        /* Disable one axis without silently dropping the other axis' torque. */
        if (all) motion_armed=false;
        axis_t *axes[]={&axis_x,&axis_z};
        for (unsigned i=0;i<2;i++) if (all || a==axes[i]) {
            bool ok=Console_Disable(axes[i]); char msg[100];
            snprintf(msg,sizeof(msg),"DISABLE | axis=%c result=%u armed=%u POWER_OFF_NOT_SAFETY_RATED\r\n",i?'Z':'X',ok?0U:1U,(unsigned)motion_armed); Console_Print(msg);
        } return;
    }
    if (sscanf(cmd,"clear %7s %c",axis_name,&extra)==1) {
        axis_t *a=Console_Axis(axis_name); char msg[100];
        motion_result_t r=a?Motion_ClearFault(a):MOTION_RESULT_COMM_ERROR;
        snprintf(msg,sizeof(msg),"CLEAR | axis=%s result=%d\r\n",axis_name,(int)r); Console_Print(msg); return;
    }
    if (!strncmp(cmd,"csp ",4U) && strncmp(cmd,"csp inspect",11U)!=0) {
        uint8_t mask=0; int32_t delta[2]={0};
        if (CspProduction_Parse(cmd,&mask,delta)) Console_CspRun(mask,delta);
        else Console_Print("ERR CSP | expected csp x|z|xz signed deltas within lab cap\r\n");
        return;
    }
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
            uint32_t supported = 0U, following_window = 0U, sync_us = 0U;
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
            const bool ok_sync = CANopen_ReadU32(axis->node_id, 0x1006U, 0U, &sync_us, 500U) == HAL_OK;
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
            const bool period_match = ok_units && ok_index &&
                                     period_units == CSP_CYCLE_PERIOD_MS && exponent == -3;
            char message[448];
            int length = snprintf(message, sizeof(message),
                "CSP INSPECT | axis=%s node=%u modes_ok=%u supported=0x%08lX "
                "csp_bit7=%u period_ok=%u period_units=%u period_exp=%d "
                "expected_ms=%u period_match=%u sync_ok=%u sync_us=%lu follow_ok=%u follow_window=%lu "
                "mode_ok=%u mode=%d sw_ok=%u sw=0x%04X "
                "pos_ok=%u actual=%ld target_ok=%u stored=%ld "
                "nmt=0x%02X NO_WRITE NO_ENABLE NO_MOTION\r\n",
                label, (unsigned)axis->node_id,
                (unsigned)ok_modes, (unsigned long)supported,
                (unsigned)csp_supported, (unsigned)(ok_units && ok_index),
                (unsigned)period_units, (int)exponent,
                (unsigned)CSP_CYCLE_PERIOD_MS, (unsigned)period_match,
                (unsigned)ok_sync,(unsigned long)sync_us, (unsigned)ok_follow, (unsigned long)following_window,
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
    /* Read the actual RPDO and TPDO maps rather than trusting default layouts. */
    if (strcmp(cmd, "pdo map x") == 0 || strcmp(cmd, "pdo map z") == 0)
    {
        const uint8_t node = (cmd[8] == 'x') ? APP_X_NODE_ID : APP_Z_NODE_ID;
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
	            "state=%lu policy_ok=%lu hal=%lu count=%lu\r\n",
	            (unsigned long)diag.timestamp,
	            (unsigned long)diag.cob_id,
	            (unsigned long)diag.dlc,
	            (unsigned long)diag.free_mb,
	            (unsigned long)diag.herr,
	            (unsigned long)diag.can_state,
	            (unsigned long)diag.policy_ok,
	            (unsigned long)diag.hal_status,
                (unsigned long)diag.failure_count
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

        /* Stop requests do not require arming. Motion_HaltAxis checks feedback. */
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
        {
            motion_x_stop_report_t stop = axis==&axis_x?Motion_GetLastXStopReport():Motion_GetLastZStopReport();
            char detail[180];
            int n = snprintf(detail, sizeof(detail),
                "%c STOP RESULT | halt=%u quick_stop=%u quick_tx=%u "
                "verified=%u feedback=%u NO_ESTOP_CLAIM\r\n",
                axis==&axis_x?'X':'Z', (unsigned)stop.halt_attempted,
                (unsigned)stop.quick_stop_attempted,
                (unsigned)stop.quick_stop_tx_ok,
                (unsigned)stop.stop_verified,
                (unsigned)stop.feedback_ok);
            HAL_UART_Transmit(&huart3, (uint8_t *)detail,
                              (uint16_t)n, HAL_MAX_DELAY);
        }
        return;
    }
    if (strncmp(cmd, "halttest ", 9) == 0)
    {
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
        return;
    }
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
                (long)(int32_t)max_raw, (unsigned)Motion_IsPermitted(a));
            if (n > 0) HAL_UART_Transmit(&huart3, (uint8_t *)msg,
                (uint16_t)((n < (int)sizeof(msg)) ? n : (int)sizeof(msg)-1),
                HAL_MAX_DELAY);
        }
        motion_xz_report_t r;
        motion_result_t outcome = Motion_ProfilePositionXZ((int32_t)dx, (int32_t)dz,
            MOTION_LAB_MAX_VELOCITY, PP_MOVE_TIMEOUT_FLOOR_MS, &r);
        char result_msg[280];
        int n = snprintf(result_msg, sizeof(result_msg),
            "XZ EXPERIMENT | result=%d stage=%u HAL=%d X=%ld/%ld Z=%ld/%ld "
            "samples=%u,%u halt_req=%u,%u stop_verified=%u,%u STOP_NOT_SAFETY_RATED\r\n",
            (int)outcome, (unsigned)r.stage, (int)r.hal_status,
            (long)r.x_position, (long)r.x_target,
            (long)r.z_position, (long)r.z_target,
            (unsigned)r.x_samples_ok, (unsigned)r.z_samples_ok,
            (unsigned)r.x_halt_requested, (unsigned)r.z_halt_requested,
            (unsigned)r.x_stop_observed, (unsigned)r.z_stop_observed);
        if (n > 0) HAL_UART_Transmit(&huart3, (uint8_t *)result_msg,
            (uint16_t)((n < (int)sizeof(result_msg)) ? n : (int)sizeof(result_msg)-1), HAL_MAX_DELAY);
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
            !axis->bench_reference_validated)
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
        uint32_t move_start_ms = HAL_GetTick();
        /* Timeout from distance (same formula as move xz): |d|/v + 2 s, floor 5 s. */
        uint32_t move_abs = (uint32_t)(parsed_delta < 0L ? -parsed_delta : parsed_delta);
        uint32_t move_timeout_ms = (move_abs * 1000U + MOTION_LAB_MAX_VELOCITY - 1U) /
                                   MOTION_LAB_MAX_VELOCITY + PP_MOVE_TIMEOUT_MARGIN_MS;
        if (move_timeout_ms < PP_MOVE_TIMEOUT_FLOOR_MS) move_timeout_ms = PP_MOVE_TIMEOUT_FLOOR_MS;
        result = Motion_ProfilePosition(axis, target_position,
                                        MOTION_LAB_MAX_VELOCITY, move_timeout_ms);
        axis->safety_gate_ok = false;
        if (result != MOTION_RESULT_OK)
            Motion_AuthFault(axis);
        motion_profile_diagnostic_t diag = Motion_GetLastProfileDiagnostic();
        int len = snprintf(msg, sizeof(msg),
            "MOVE X/Z | node=%u start=%ld delta=%ld target=%ld vel=%u result=%d stage=%u hal=%d err=%ld actual_vel=%ld samples=%u duration_ms=%lu\r\n",
            (unsigned int)axis->node_id, (long)current_position,
            parsed_delta, (long)target_position,
            (unsigned int)MOTION_LAB_MAX_VELOCITY, (int)result,
            (unsigned int)diag.stage, (int)diag.hal_status,
            (long)diag.position_error, (long)diag.velocity,
            (unsigned int)diag.samples_ok, (unsigned long)(HAL_GetTick()-move_start_ms));
        HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, HAL_MAX_DELAY);
        return;
    }
    if (strcmp(cmd, "log dump") == 0) { TimingLog_DumpUART(); return; }
    if (strcmp(cmd, "log clear") == 0) { TimingLog_Clear(); last_logged_cycle = 0U; return; }
    const char *msg = "ERR UNKNOWN COMMAND\r\n";
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, strlen(msg), 100U);
}
void Console_Process(void)
{
    if (!console_command_ready)
    {
        return;
    }

    if (console_overflow) Console_Print("ERR COMMAND TOO LONG\r\n");
    else Console_HandleCommand(console_buffer);
    console_overflow=false;
    console_index = 0U;
    console_command_ready = false;

}
/* Shared thread-context drain. The SDO response ring remains separate. */
void CAN_Driver_ServiceRx(void)
{
    can_driver_rx_frame_t f; unsigned budget=CAN_DRIVER_RX_RING_SIZE;
    CANopen_SYNC_CheckTimeout();
    static uint32_t last_drops;
    static bool sync_fault_reported;
    uint32_t drops=CAN_Driver_GetRxDroppedCount();
    if (drops!=last_drops) {
        last_drops=drops; motion_armed=false; ++boot_epoch;
        CANopen_SYNC_Stop(); Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
        axis_x.bench_window_valid=false; axis_z.bench_window_valid=false;
        axis_x.bench_reference_validated=false; axis_z.bench_reference_validated=false;
        Motion_AuthFault(&axis_x); Motion_AuthFault(&axis_z);
        if (!csp_active_mask) Console_Print("ERR RX DROP | DISARMED REFS INVALID; STOP NOT VERIFIED\r\n");
    }
    while (budget-- && CAN_Driver_PopRxTimestamped(&f)) {
        if (f.header.IDE==CAN_ID_STD && f.header.RTR==CAN_RTR_DATA && f.header.DLC==1U &&
            (f.header.StdId==APP_HEARTBEAT_COB_ID(APP_X_NODE_ID) || f.header.StdId==APP_HEARTBEAT_COB_ID(APP_Z_NODE_ID))) {
            unsigned i=f.header.StdId==APP_HEARTBEAT_COB_ID(APP_X_NODE_ID)?0U:1U; axis_t *a=i?&axis_z:&axis_x;
            a->heartbeat_last_seen_ms=f.rx_tick_ms; a->nmt_state=f.data[0];
            if (f.data[0]!=0x05U) Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
            if (f.data[0]==0U) {
                ++boot_count[i]; ++boot_epoch; motion_armed=false;
                CANopen_SYNC_Stop(); Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
                a->homed=false; a->bench_reference_validated=false; a->bench_window_valid=false;
                a->current_mode=0; a->statusword=0; a->cia402_state=CIA402_STATE_UNKNOWN;
                a->latest_tpdo_ms=0; a->tpdo1_last_seen_ms=0; a->tpdo2_last_seen_ms=0;
                a->tpdo1_rx_dwt=0; a->tpdo2_rx_dwt=0; a->tpdo1_valid=a->tpdo2_valid=false;
                Motion_AuthDisable(&axis_x); Motion_AuthDisable(&axis_z);
                if (!csp_active_mask) Console_Print(i?"BOOT-UP Z | DISARMED REF_INVALID\r\n":"BOOT-UP X | DISARMED REF_INVALID\r\n");
            }
        }
        CANopen_UpdateAxisFromTPDO1(&axis_x,&f.header,f.data,f.dwt_timestamp,f.rx_tick_ms);
        CANopen_UpdateAxisFromTPDO1(&axis_z,&f.header,f.data,f.dwt_timestamp,f.rx_tick_ms);
        CANopen_UpdateAxisFromTPDO2(&axis_x,&f.header,f.data,f.dwt_timestamp,f.rx_tick_ms);
        CANopen_UpdateAxisFromTPDO2(&axis_z,&f.header,f.data,f.dwt_timestamp,f.rx_tick_ms);
    }
    if (CANopen_SYNC_IsEnabled() && (!Console_HbFresh(&axis_x) || !Console_HbFresh(&axis_z) ||
        axis_x.nmt_state!=0x05U || axis_z.nmt_state!=0x05U ||
        (csp_active_mask ? !CspProduction_Healthy(csp_active_mask,CONSOLE_HEARTBEAT_TIMEOUT_MS,true) :
          (!Console_PowerOff(&axis_x) || !Console_PowerOff(&axis_z) || motion_armed)))) {
        CANopen_SYNC_Stop(); Console_InvalidatePdoState();
        Motion_AuthFault(&axis_x); Motion_AuthFault(&axis_z);
        if (!csp_active_mask) Console_Print("ERR SYNC DIAGNOSTIC | state changed; scheduler stopped; STOP NOT VERIFIED\r\n");
    }
    if (CANopen_SYNC_HasTxFault() && !sync_fault_reported) {
        sync_fault_reported=true; Console_InvalidatePdoState();
        if (!csp_active_mask) Console_Print("ERR SYNC FAULT | disarmed; inspect CAN and pending mailbox\r\n");
    } else if (!CANopen_SYNC_HasTxFault()) sync_fault_reported=false;
    if (verified_pdo_mode==PDO_MODE_CSP &&
        (!Console_HbFresh(&axis_x) || !Console_HbFresh(&axis_z)))
        Console_SetVerifiedPdoMode(PDO_MODE_UNKNOWN);
    if (motion_armed) {
        axis_t *axes[]={&axis_x,&axis_z};
        for (unsigned i=0;i<2;i++) {
            axis_t *a=axes[i];
            if (a->bench_window_valid && (!Console_HbFresh(a) || a->nmt_state!=0x05U ||
                a->cia402_state==CIA402_STATE_FAULT || a->cia402_state==CIA402_STATE_FAULT_REACTION_ACTIVE)) {
                motion_armed=false; ++boot_epoch;
                a->bench_window_valid=false; a->bench_reference_validated=false;
                Motion_AuthFault(a); Motion_AuthDisable(axes[1U-i]);
                if (!csp_active_mask) Console_Print("ERR LINK/DRIVE | DISARMED; STOP NOT VERIFIED\r\n");
                break;
            }
        }
    }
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
        "cycle,sync_req,sync_tx,x1_rx,x2_rx,x1_pos,x2_pos,flags,target_valid_mask,x_target,z_target\r\n",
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
            "%lu,%lu,%lu,%lu,%lu,%ld,%ld,%u,%u,%ld,%ld\r\n",
            (unsigned long)entry->cycle,
            (unsigned long)entry->sync_request_dwt,
            (unsigned long)entry->sync_tx_complete_dwt,
            (unsigned long)entry->x1_tpdo2_rx_dwt,
            (unsigned long)entry->x2_tpdo2_rx_dwt,
            (long)entry->x1_position,
            (long)entry->x2_position,
            (unsigned)entry->flags,
            (unsigned)entry->target_valid_mask,
            (long)entry->x_target,
            (long)entry->z_target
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

  Console_Print("BUILD | " FIRMWARE_BUILD_NAME " | PP + DISABLED-DRIVE SYNC DIAGNOSTIC | DISARMED | SYNC OFF\r\n");
  Console_Print(CSP_PRODUCTION_ENABLE?"CSP BENCH COMMANDS ENABLED\r\n":"CSP BLOCKED | production review build\r\n");
  Console_Print("SUPERVISED BENCH ONLY | verify physical clearance; support Z before disable\r\n");
  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
      CAN_Driver_ServiceRx();
      Console_Process();
      CAN_Driver_ServiceRx();
      if (!CANopen_SYNC_IsEnabled()) TimingLog_Stop();
      else TimingLog_TryRecordCurrentCycle();
  /* USER CODE BEGIN 3 */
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

        /* A CRLF terminator is one input event, not a cancellation. */
        if (c=='\n' && console_skip_lf) console_skip_lf=false;
        else if (csp_active_mask) { console_skip_lf=false; csp_cancel_requested=true; }
        else if ((c == '\r') || (c == '\n'))
        {
            console_skip_lf=(c=='\r');
            if ((console_index > 0U || console_overflow) &&
                (!console_command_ready))
            {
                console_buffer[console_index] = '\0';
                console_command_ready = true;
            }
        }
        else if (!console_command_ready && !console_overflow)
        {
            console_skip_lf=false;
            if (console_index <
                (sizeof(console_buffer) - 1U))
            {
                console_buffer[console_index++] = c;
            }
            else
            {
                console_overflow = true;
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
