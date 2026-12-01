#include "stm32f7xx_hal.h"

DWT_Type mock_dwt = {0};

HAL_StatusTypeDef HAL_CAN_ConfigFilter(
    CAN_HandleTypeDef *h, CAN_FilterTypeDef *f)
{
    (void)h;
    (void)f;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h)
{
    (void)h;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ActivateNotification(
    CAN_HandleTypeDef *h, uint32_t flags)
{
    (void)h;
    (void)flags;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(
    CAN_HandleTypeDef *h, uint32_t fifo,
    CAN_RxHeaderTypeDef *header, uint8_t *data)
{
    (void)h;
    (void)fifo;
    (void)header;
    (void)data;
    return HAL_ERROR;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(
    CAN_HandleTypeDef *h, CAN_TxHeaderTypeDef *header,
    uint8_t *data, uint32_t *mailbox)
{
    (void)h;
    (void)header;
    (void)data;
    (void)mailbox;
    return HAL_OK;
}

uint32_t __get_PRIMASK(void)
{
    return 0U;
}

void __disable_irq(void)
{
}

void __set_PRIMASK(uint32_t value)
{
    (void)value;
}
