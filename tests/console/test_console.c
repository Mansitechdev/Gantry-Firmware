#include "console_reply.h"
#include "console.h"
#include "app_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart3 = { USART3 };
static uint8_t *rx;
static unsigned receives, commands, passes;
static char last[64], output[128], transcript[4096];
static size_t transcript_used;
static unsigned tx_calls;
static bool echo_timeout;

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
    assert(h == &huart3 && n < sizeof(output));
    assert(timeout == 100U ||
           (timeout == CONSOLE_ECHO_TIMEOUT_MS && n <= CONSOLE_ECHO_BATCH_SIZE));
    ++tx_calls;
    if (echo_timeout && timeout == CONSOLE_ECHO_TIMEOUT_MS) return HAL_TIMEOUT;
    memcpy(output, buf, n);
    output[n] = '\0';
    assert(transcript_used + n < sizeof(transcript));
    memcpy(transcript + transcript_used, buf, n);
    transcript_used += n;
    transcript[transcript_used] = '\0';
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
        unsigned before = receives, tx_before = tx_calls;
        *rx = (uint8_t)*s++;
        Console_OnRxComplete(&huart3, mask);
        assert(receives == before + 1);
        assert(tx_calls == tx_before); /* No TX from the RX interrupt. */
    }
}

static void drain(void)
{
    /* A full echo queue is bounded; main-loop calls service it in batches. */
    for (unsigned i = 0; i <= CONSOLE_ECHO_RING_SIZE / CONSOLE_ECHO_BATCH_SIZE; ++i)
        Console_Process();
}

static void reset_transcript(void)
{
    transcript_used = 0U;
    transcript[0] = '\0';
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
    drain();
    pass("Empty lines ignored", commands == 0);

    feed("status\r\n", 0);
    drain();
    drain();
    pass("CRLF dispatches once", commands == 1 && strcmp(last, "status") == 0);

    feed("log dump\n", 0);
    drain();
    pass("LF dispatches command", commands == 2 && strcmp(last, "log dump") == 0);

    feed("first\rsecond\r\n", 0);
    drain();
    pass("Pending command buffer not overwritten", commands == 3 && strcmp(last, "first") == 0);

    char full[65];
    memset(full, 'a', 63);
    full[63] = '\n'; full[64] = '\0';
    feed(full, 0);
    drain();
    pass("63-byte command accepted", commands == 4 && strlen(last) == 63);

    feed(full, 0); /* another complete line, consume before overflow test */
    drain();
    memset(full, 'b', 64); full[64] = '\0';
    feed(full, 0);
    feed("\n", 0);
    drain();
    pass("64-byte command rejected", commands == 5 && strcmp(output, "ERR command 13 command too long\r\n") == 0);

    feed("csp x 30\r", 0);
    Console_ClearCancel();
    feed("\n", 1);
    pass("Trailing CRLF does not cancel CSP", !Console_CancelRequested());
    feed("!", 1);
    pass("Unexpected byte cancels CSP", Console_CancelRequested());
    drain();
    pass("Cancellation preserves command buffer", commands == 6 && strcmp(last, "csp x 30") == 0);
    Console_ClearCancel();
    pass("Cancellation can be explicitly cleared", !Console_CancelRequested());
    feed("\n", 3);
    pass("New Enter cancels coordinated CSP", Console_CancelRequested());
    Console_ClearCancel();
    feed("status\n", 0);
    drain();
    pass("Reception resumes after cancel", commands == 7 && strcmp(last, "status") == 0);

    reset_transcript();
    unsigned previous_commands = commands;
    feed("st", 0);
    pass("RX interrupt never transmits echo", transcript_used == 0);
    Console_Process();
    pass("Partial input echoed before Enter", strcmp(transcript, "st") == 0 &&
         commands == previous_commands);
    feed("atus\r\n", 0);
    drain();
    pass("Typed command and single CRLF echoed", strcmp(transcript, "status\r\n") == 0 &&
         commands == previous_commands + 1);

    reset_transcript();
    feed("\r\n", 0);
    drain();
    pass("Empty CRLF echoes exactly one newline", strcmp(transcript, "\r\n") == 0);
    reset_transcript();
    feed("\n", 0);
    drain();
    pass("LF normalized to one CRLF", strcmp(transcript, "\r\n") == 0);

    reset_transcript();
    feed("status\r", 0);
    drain();
    pass("Command echo drained before dispatch", strcmp(transcript, "status\r\n") == 0 &&
         strcmp(last, "status") == 0);
    reset_transcript();
    Console_ClearCancel();
    feed("\n", 1);
    pass("Delayed LF neither cancels nor echoes", !Console_CancelRequested());
    feed("x", 1);
    drain();
    pass("CSP cancellation byte never echoed", Console_CancelRequested() && transcript_used == 0);
    Console_ClearCancel();
    feed("\r", 3);
    drain();
    pass("CSP cancellation Enter never echoed", Console_CancelRequested() && transcript_used == 0);
    Console_ClearCancel();

    reset_transcript();
    previous_commands = commands;
    feed("abcdefghijklmnop\r", 0);
    Console_Process();
    pass("Echo writes bounded to one batch per pass",
         transcript_used == CONSOLE_ECHO_BATCH_SIZE && commands == previous_commands);
    drain();
    pass("Pasted line echoed in order and dispatched once",
         strcmp(transcript, "abcdefghijklmnop\r\n") == 0 &&
         commands == previous_commands + 1);

    reset_transcript();
    for (unsigned i = 0; i < CONSOLE_ECHO_RING_SIZE; ++i) feed("\n", 0);
    previous_commands = commands;
    feed("status\n", 0);
    drain();
    pass("Echo queue overflow does not lose accepted command",
         commands == previous_commands + 1 && strcmp(last, "status") == 0);
    reset_transcript();
    feed("status\n", 0);
    drain();
    pass("Echo recovers after queue overflow", strcmp(transcript, "status\r\n") == 0);

    reset_transcript();
    echo_timeout = true;
    previous_commands = commands;
    feed("status\n", 0);
    drain();
    echo_timeout = false;
    pass("Echo timeout cannot block accepted command", commands == previous_commands + 1 &&
         strcmp(last, "status") == 0 && transcript_used == 0);

    /* Actual production reply formatter, not a simulated formatter. */
    reset_transcript();
    Console_Reply("status", CONSOLE_OK);
    pass("One terminal success line", strcmp(transcript,"OK status\r\n")==0);
    reset_transcript();
    Console_Reply("csp", CONSOLE_ERR_STOP);
    pass("One terminal stop error", strcmp(transcript,"ERR csp 10 stop not verified\r\n")==0);
    reset_transcript();
    Console_Reply("command", CONSOLE_ERR_UNKNOWN);
    pass("Unknown command terminal error", strcmp(transcript,"ERR command 1 unknown command\r\n")==0);
    reset_transcript();
    Console_Reply("command", CONSOLE_ERR_SYNC_ACTIVE);
    pass("SYNC gate terminal error", strcmp(transcript,"ERR command 3 SYNC gate refused\r\n")==0);
    reset_transcript();
    Console_Reply("move_xz", CONSOLE_ERR_COMM);
    pass("Motion communication terminal error", strcmp(transcript,"ERR move_xz 5 communication error\r\n")==0);
    reset_transcript();
    Console_Reply("log_dump", CONSOLE_ERR_READ);
    pass("Incomplete diagnostic terminal error", strcmp(transcript,"ERR log_dump 11 diagnostic data incomplete\r\n")==0);
    reset_transcript();
    Console_Reply("csp", CONSOLE_ERR_CANCELLED);
    pass("Cancellation terminal error", strcmp(transcript,"ERR csp 16 CSP cancelled\r\n")==0);
    reset_transcript();
    Console_Reply("csp", CONSOLE_ERR_CSP_START);
    pass("Startup terminal error", strcmp(transcript,"ERR csp 17 CSP startup refused\r\n")==0);
    reset_transcript();
    Console_Reply("command", (console_error_t)99);
    pass("Invalid result fails closed", strcmp(transcript,"ERR command 15 internal result error\r\n")==0);

    printf("UART console Results: %u passed, 0 failed\n", passes);
    return 0;
}
