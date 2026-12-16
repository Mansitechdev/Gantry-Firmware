#ifndef CONSOLE_H
#define CONSOLE_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f7xx_hal.h"

/* Start the existing one-byte interrupt receive after UART initialization. */
void Console_Init(void);
/* ISR forwarding: preserve CRLF handling and latch cancellation when CSP is active. */
void Console_OnRxComplete(UART_HandleTypeDef *huart, uint8_t csp_active_mask);
/* Main-loop command dispatch; never call from an ISR. */
void Console_Process(void);
void Console_Print(const char *msg);
bool Console_CancelRequested(void);
void Console_ClearCancel(void);

/* Application command handler (implemented in main.c until command extraction). */
void Console_HandleCommand(const char *cmd);

#endif
