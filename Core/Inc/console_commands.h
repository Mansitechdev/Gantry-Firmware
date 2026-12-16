#ifndef CONSOLE_COMMANDS_H
#define CONSOLE_COMMANDS_H

#include <stdint.h>
#include "console_errors.h"

/* Existing command dispatcher, called in main-loop context. */
void Console_HandleCommand(const char *cmd);
/* Read-only ISR access to the active CSP mask; no UART or CAN operations. */
uint8_t Console_ActiveCspMask(void);
/* Existing diagnostic and legacy failure hooks. */
void TimingLog_TryRecordCurrentCycle(void);
console_error_t TimingLog_DumpUART(void);
void Stage2b_HandleFailure(void);

#endif
