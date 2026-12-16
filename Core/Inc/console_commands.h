/* console_commands.h — Command handlers, arming/session epoch, boot counters and verified PDO selection; main-loop RX supervision and diagnostic dispatch. Depends on console, motion, PDO and CSP modules. */
#ifndef CONSOLE_COMMANDS_H
#define CONSOLE_COMMANDS_H

#include <stdint.h>
#include "console_errors.h"

/* Existing command dispatcher, called in main-loop context. */
/* Dispatch NUL-terminated command under existing gates and print one terminal reply; main-thread only. */
void Console_HandleCommand(const char *cmd);
/* Read-only ISR access to the active CSP mask; no UART or CAN operations. */
/* Return active CSP axis mask (zero means inactive); read-only ISR access. */
uint8_t Console_ActiveCspMask(void);
/* Existing diagnostic and legacy failure hooks. */
/* Attempt diagnostic capture of coherent completed SYNC plus current TPDOs; main-thread only. */
void TimingLog_TryRecordCurrentCycle(void);
/* Print stopped capture CSV and return console result; no output during active capture. */
console_error_t TimingLog_DumpUART(void);
/* Legacy sync-group fault hook; revoke authorization and stop scheduler/capture on aborted state; no result. */
void Stage2b_HandleFailure(void);

#endif
