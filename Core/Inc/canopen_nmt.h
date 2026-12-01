#ifndef CANOPEN_NMT_H
#define CANOPEN_NMT_H

#include "main.h"
#include <stdint.h>

typedef enum
{
    CANOPEN_NMT_START               = 0x01U,
    CANOPEN_NMT_STOP                = 0x02U,
    CANOPEN_NMT_PRE_OPERATIONAL     = 0x80U,
    CANOPEN_NMT_RESET_NODE          = 0x81U,
    CANOPEN_NMT_RESET_COMMUNICATION = 0x82U

} canopen_nmt_command_t;
typedef enum
{
    CANOPEN_NMT_STATE_BOOTUP          = 0x00U,
    CANOPEN_NMT_STATE_STOPPED         = 0x04U,
    CANOPEN_NMT_STATE_OPERATIONAL     = 0x05U,
    CANOPEN_NMT_STATE_PRE_OPERATIONAL = 0x7FU

} canopen_nmt_state_t;

HAL_StatusTypeDef CANopen_NMT_Send(
    uint8_t node_id,
    canopen_nmt_command_t command);

#endif
