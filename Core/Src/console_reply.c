/* console_reply.c — Terminal UART reply formatting. Depends on console transport and console_errors; does not determine motion success. */
/* UART terminal reply formatting. No motion, CAN, or authorization ownership. */
#include "console_reply.h"
#include "console.h"
#include <stdio.h>

void Console_Reply(const char *key, console_error_t result)
{
    const char *description;
    char line[128];
    switch (result) {
    case CONSOLE_OK:
        snprintf(line, sizeof(line), "OK %s\r\n", key);
        Console_Print(line);
        return;
    case CONSOLE_ERR_UNKNOWN: description="unknown command"; break;
    case CONSOLE_ERR_SYNTAX: description="invalid arguments"; break;
    case CONSOLE_ERR_SYNC_ACTIVE: description="SYNC gate refused"; break;
    case CONSOLE_ERR_GUARD: description="prerequisite or validation failed"; break;
    case CONSOLE_ERR_COMM: description="communication error"; break;
    case CONSOLE_ERR_TIMEOUT: description="timeout"; break;
    case CONSOLE_ERR_DRIVE_FAULT: description="drive fault"; break;
    case CONSOLE_ERR_CONFIG: description="configuration failed"; break;
    case CONSOLE_ERR_CSP: description="CSP run failed"; break;
    case CONSOLE_ERR_STOP: description="stop not verified"; break;
    case CONSOLE_ERR_READ: description="diagnostic data incomplete"; break;
    case CONSOLE_ERR_BUSY: description="transport or capture busy"; break;
    case CONSOLE_ERR_TOO_LONG: description="command too long"; break;
    case CONSOLE_ERR_DISABLED: description="blocked by build policy"; break;
    case CONSOLE_ERR_CANCELLED: description="CSP cancelled"; break;
    case CONSOLE_ERR_CSP_START: description="CSP startup refused"; break;
    default: result=CONSOLE_ERR_INTERNAL; description="internal result error"; break;
    }
    snprintf(line, sizeof(line), "ERR %s %u %s\r\n", key, (unsigned)result, description);
    Console_Print(line);
}
