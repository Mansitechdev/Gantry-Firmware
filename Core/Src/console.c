/* UART console transport and command buffering; application handlers remain separate. */
#include "console.h"
#include <string.h>

extern UART_HandleTypeDef huart3;

static uint8_t console_rx_char;
static char console_buffer[64];
static volatile uint32_t console_index = 0U;
static volatile bool console_command_ready = false;
static volatile bool console_overflow = false;
static volatile bool console_skip_lf;
static volatile bool csp_cancel_requested;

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
    if (!console_command_ready)
    {
        return;
    }

    if (console_overflow) Console_Print("ERR COMMAND TOO LONG\r\n");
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
