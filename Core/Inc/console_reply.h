/* console_reply.h — Terminal UART reply formatting. Depends on console transport and console_errors; does not determine motion success. */
#ifndef CONSOLE_REPLY_H
#define CONSOLE_REPLY_H
#include "console_errors.h"

/* Emit one terminal reply, in main-loop context, using an internal command key.
 * OK denotes handler success, not safety certification or UART delivery proof. */
/* Format one terminal OK/ERR line for internal key/result in main thread; no UART delivery confirmation. */
void Console_Reply(const char *key, console_error_t result);
#endif
