#ifndef CONSOLE_REPLY_H
#define CONSOLE_REPLY_H
#include "console_errors.h"

/* Emit one terminal reply, in main-loop context, using an internal command key.
 * OK denotes handler success, not safety certification or UART delivery proof. */
void Console_Reply(const char *key, console_error_t result);
#endif
