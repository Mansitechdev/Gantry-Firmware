/* console.h — Interrupt RX buffering, bounded main-loop echo, CR/LF handling and CSP cancellation latch. Depends on UART HAL and application dispatcher. */
#ifndef CONSOLE_H
#define CONSOLE_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f7xx_hal.h"

/* Start the existing one-byte interrupt receive after UART initialization. */
/* Start bytewise UART receive interrupt after peripheral initialization; no arguments or return. */
void Console_Init(void);
/* ISR forwarding: preserve CRLF handling and latch cancellation when CSP is active. */
/* Accept UART handle and current CSP axis mask in ISR; buffer input or latch cancel. No echo transmission in ISR. */
void Console_OnRxComplete(UART_HandleTypeDef *huart, uint8_t csp_active_mask);
/* Main-loop command dispatch; never call from an ISR. */
/* Flush bounded echo and dispatch a ready command in main-loop context; no inputs or return. */
void Console_Process(void);
/* Print NUL-terminated message with existing HAL UART timeout; main-thread context, no delivery result. */
void Console_Print(const char *msg);
/* Return current UART cancellation latch without clearing it. */
bool Console_CancelRequested(void);
/* Clear cancellation latch at existing CSP lifecycle boundary; no inputs/result. */
void Console_ClearCancel(void);

/* Application command dispatcher. */
#include "console_commands.h"

#endif
