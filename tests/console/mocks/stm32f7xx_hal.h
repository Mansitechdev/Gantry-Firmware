#ifndef TEST_CONSOLE_HAL_H
#define TEST_CONSOLE_HAL_H
#include <stdint.h>
typedef struct { void *Instance; } UART_HandleTypeDef;
typedef enum { HAL_OK = 0, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
#define USART3 ((void *)0x40004800UL)
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
#endif
