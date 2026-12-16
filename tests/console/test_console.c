#include "console.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart3 = { USART3 };
static uint8_t *rx;
static unsigned receives, commands, passes;
static char last[64], output[128];

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *buf, uint16_t n)
{
    assert(h == &huart3 && n == 1);
    rx = buf;
    ++receives;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, uint8_t *buf,
                                    uint16_t n, uint32_t timeout)
{
    assert(h == &huart3 && n < sizeof(output) && timeout == 100U);
    memcpy(output, buf, n);
    output[n] = '\0';
    return HAL_OK;
}

void Console_HandleCommand(const char *cmd)
{
    assert(strlen(cmd) < sizeof(last));
    strcpy(last, cmd);
    ++commands;
}

static void feed(const char *s, uint8_t mask)
{
    while (*s) {
        unsigned before = receives;
        *rx = (uint8_t)*s++;
        Console_OnRxComplete(&huart3, mask);
        assert(receives == before + 1);
    }
}

static void pass(const char *name, bool condition)
{
    assert(condition);
    ++passes;
    printf("PASS: %s\n", name);
}

int main(void)
{
    Console_Init();
    pass("One-byte receive initialized", receives == 1 && rx != NULL);

    UART_HandleTypeDef other = { NULL };
    Console_OnRxComplete(&other, 0);
    pass("Other UART ignored", receives == 1);

    feed("\r\n\n", 0);
    Console_Process();
    pass("Empty lines ignored", commands == 0);

    feed("status\r\n", 0);
    Console_Process();
    Console_Process();
    pass("CRLF dispatches once", commands == 1 && strcmp(last, "status") == 0);

    feed("log dump\n", 0);
    Console_Process();
    pass("LF dispatches command", commands == 2 && strcmp(last, "log dump") == 0);

    feed("first\rsecond\r\n", 0);
    Console_Process();
    pass("Pending command buffer not overwritten", commands == 3 && strcmp(last, "first") == 0);

    char full[65];
    memset(full, 'a', 63);
    full[63] = '\n'; full[64] = '\0';
    feed(full, 0);
    Console_Process();
    pass("63-byte command accepted", commands == 4 && strlen(last) == 63);

    feed(full, 0); /* another complete line, consume before overflow test */
    Console_Process();
    memset(full, 'b', 64); full[64] = '\0';
    feed(full, 0);
    feed("\n", 0);
    Console_Process();
    pass("64-byte command rejected", commands == 5 && strcmp(output, "ERR COMMAND TOO LONG\r\n") == 0);

    feed("csp x 30\r", 0);
    Console_ClearCancel();
    feed("\n", 1);
    pass("Trailing CRLF does not cancel CSP", !Console_CancelRequested());
    feed("!", 1);
    pass("Unexpected byte cancels CSP", Console_CancelRequested());
    Console_Process();
    pass("Cancellation preserves command buffer", commands == 6 && strcmp(last, "csp x 30") == 0);
    Console_ClearCancel();
    pass("Cancellation can be explicitly cleared", !Console_CancelRequested());
    feed("\n", 3);
    pass("New Enter cancels coordinated CSP", Console_CancelRequested());
    Console_ClearCancel();
    feed("status\n", 0);
    Console_Process();
    pass("Reception resumes after cancel", commands == 7 && strcmp(last, "status") == 0);

    printf("UART console Results: %u passed, 0 failed\n", passes);
    return 0;
}
