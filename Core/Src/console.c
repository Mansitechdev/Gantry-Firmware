/* console.c — Interrupt RX buffering, bounded main-loop echo, CR/LF handling and CSP cancellation latch. Depends on UART HAL and application dispatcher. */
/* UART console transport and command buffering; application handlers remain separate. */
#include "console.h"
#include "console_reply.h"
#include "app_config.h"
#include <string.h>

extern UART_HandleTypeDef huart3;

static uint8_t console_rx_char;
static char console_buffer[64];
static volatile uint32_t console_index = 0U;
static volatile bool console_command_ready = false;
static volatile bool console_overflow = false;
static volatile bool console_skip_lf;
static volatile bool csp_cancel_requested;

/* Single producer (UART RX ISR), single consumer (main loop).
 * Echo is best-effort and must never affect parsing or cancellation. */
static volatile uint8_t echo_ring[CONSOLE_ECHO_RING_SIZE];
static volatile uint32_t echo_head, echo_tail;

static void Console_QueueEcho(char c)
{
    uint32_t head = echo_head;
    uint32_t next = (head + 1U) % CONSOLE_ECHO_RING_SIZE;
    if (next == echo_tail) return; /* Echo only: discard on overflow. */
    echo_ring[head] = (uint8_t)c;
    echo_head = next;
}

static void Console_QueueNewline(void)
{
    uint32_t head = echo_head;
    uint32_t next = (head + 1U) % CONSOLE_ECHO_RING_SIZE;
    uint32_t end = (next + 1U) % CONSOLE_ECHO_RING_SIZE;
    uint32_t tail = echo_tail;
    if (next == tail || end == tail) return; /* Never enqueue half a CRLF. */
    echo_ring[head] = '\r';
    echo_ring[next] = '\n';
    echo_head = end;
}

/* Called only by Console_Process, never from an interrupt or CSP loop.
 * Reserve nothing in the UART after returning; a failed echo write is
 * discarded rather than retried or allowed to block a command indefinitely. */
static void Console_FlushEcho(void)
{
    uint8_t bytes[CONSOLE_ECHO_BATCH_SIZE];
    uint16_t count = 0U;
    uint32_t tail = echo_tail;
    uint32_t head = echo_head;
    while (tail != head && count < sizeof(bytes)) {
        bytes[count++] = echo_ring[tail];
        tail = (tail + 1U) % CONSOLE_ECHO_RING_SIZE;
    }
    echo_tail = tail;
    if (count != 0U)
        (void)HAL_UART_Transmit(&huart3, bytes, count, CONSOLE_ECHO_TIMEOUT_MS);
}


void Console_Init(void)
{
    HAL_UART_Receive_IT(&huart3, &console_rx_char, 1U);
}

bool Console_CancelRequested(void)
{
    return csp_cancel_requested;
}

void Console_ClearCancel(void)
{
    csp_cancel_requested = false;
}

void Console_Print(const char *msg)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)strlen(msg), 100U);
}

void Console_Process(void)
{
    Console_FlushEcho();
    if (!console_command_ready || echo_tail != echo_head)
    {
        return; /* Let the main loop service CAN between short echo writes. */
    }

    if (console_overflow) {
        Console_Print("DETAIL ERR COMMAND TOO LONG\r\n");
        Console_Reply("command",CONSOLE_ERR_TOO_LONG);
    }
    else Console_HandleCommand(console_buffer);
    console_overflow=false;
    console_index = 0U;
    console_command_ready = false;

}

void Console_OnRxComplete(UART_HandleTypeDef *huart, uint8_t csp_active_mask)
{
    if (huart->Instance == USART3)
    {
        char c = (char)console_rx_char;

        /* A CRLF terminator is one input event, not a cancellation. */
        if (c=='\n' && console_skip_lf) console_skip_lf=false;
        else if (csp_active_mask) { console_skip_lf=false; csp_cancel_requested=true; }
        else if ((c == '\r') || (c == '\n'))
        {
            console_skip_lf=(c=='\r');
            if (!console_command_ready) Console_QueueNewline();
            if ((console_index > 0U || console_overflow) &&
                (!console_command_ready))
            {
                console_buffer[console_index] = '\0';
                console_command_ready = true;
            }
        }
        else if (!console_command_ready && !console_overflow)
        {
            console_skip_lf=false;
            if (console_index <
                (sizeof(console_buffer) - 1U))
            {
                console_buffer[console_index++] = c;
                Console_QueueEcho(c);
            }
            else
            {
                console_overflow = true;
            }
        }

        HAL_UART_Receive_IT(
            &huart3,
            &console_rx_char,
            1U
        );
    }
}
