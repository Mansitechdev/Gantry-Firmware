#ifndef STM32F7XX_HAL_H
#define STM32F7XX_HAL_H

#include <stdint.h>

typedef enum {
    HAL_OK = 0,
    HAL_ERROR = 1,
    HAL_BUSY = 2,
    HAL_TIMEOUT = 3
} HAL_StatusTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
    uint32_t TransmitGlobalTime;
} CAN_TxHeaderTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
} CAN_RxHeaderTypeDef;

typedef struct {
    uint32_t Mode;
} CAN_InitTypeDef;

typedef struct {
    CAN_InitTypeDef Init;
    void *Instance;
    uint32_t State;
    uint32_t ErrorCode;
} CAN_HandleTypeDef;

typedef struct {
    uint32_t FilterActivation;
    uint32_t FilterBank;
    uint32_t FilterFIFOAssignment;
    uint32_t FilterIdHigh;
    uint32_t FilterIdLow;
    uint32_t FilterMaskIdHigh;
    uint32_t FilterMaskIdLow;
    uint32_t FilterMode;
    uint32_t FilterScale;
} CAN_FilterTypeDef;

#define CAN_ID_STD 0U
#define CAN_RTR_DATA 0U
#define CAN_MODE_LOOPBACK 1U
#define CAN_RX_FIFO0 0U
#define CAN_FILTER_ENABLE 1U
#define CAN_FILTER_FIFO0 0U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_32BIT 1U

#define CAN_IT_RX_FIFO0_MSG_PENDING (1U << 0)
#define CAN_IT_TX_MAILBOX_EMPTY     (1U << 1)
#define CAN_IT_ERROR                (1U << 2)
#define CAN_IT_BUSOFF               (1U << 3)
#define CAN_IT_ERROR_PASSIVE        (1U << 4)
#define CAN_IT_ERROR_WARNING        (1U << 5)
#define CAN_IT_LAST_ERROR_CODE      (1U << 6)

#define CAN1 ((void *)0x1)
#define DISABLE 0U
#define CAN_FLAG_RQCP0 1U
#define CAN_FLAG_RQCP1 2U
#define CAN_FLAG_RQCP2 4U
extern uint32_t test_completion_flags;
#define __HAL_CAN_GET_FLAG(h, f) ((void)(h), (test_completion_flags & (f)))
#define CAN_TX_MAILBOX0 1U
#define CAN_TX_MAILBOX1 2U
#define CAN_TX_MAILBOX2 4U
#define HAL_CAN_STATE_LISTENING 2U
#define HAL_CAN_ERROR_BOF 0x00000004U
#define HAL_CAN_ERROR_TX_ALST0 0x00000800U
#define HAL_CAN_ERROR_TX_TERR0 0x00001000U
#define HAL_CAN_ERROR_TX_ALST1 0x00002000U
#define HAL_CAN_ERROR_TX_TERR1 0x00004000U
#define HAL_CAN_ERROR_TX_ALST2 0x00008000U
#define HAL_CAN_ERROR_TX_TERR2 0x00010000U
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *, uint32_t);

typedef struct {
    uint32_t CYCCNT;
} DWT_Type;

extern DWT_Type mock_dwt;
#define DWT (&mock_dwt)

HAL_StatusTypeDef HAL_CAN_ConfigFilter(
    CAN_HandleTypeDef *, CAN_FilterTypeDef *);

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *);

HAL_StatusTypeDef HAL_CAN_ActivateNotification(
    CAN_HandleTypeDef *, uint32_t);

HAL_StatusTypeDef HAL_CAN_GetRxMessage(
    CAN_HandleTypeDef *, uint32_t,
    CAN_RxHeaderTypeDef *, uint8_t *);

HAL_StatusTypeDef HAL_CAN_AddTxMessage(
    CAN_HandleTypeDef *, CAN_TxHeaderTypeDef *,
    uint8_t *, uint32_t *);

uint32_t HAL_GetTick(void);
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *);
uint32_t __get_IPSR(void);
uint32_t __get_BASEPRI(void);
void HAL_Delay(uint32_t);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t);

#endif
