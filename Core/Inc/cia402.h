/* cia402.h — CiA402 statusword decoding and controlword selection helpers. Pure value conversion; no CAN or drive state ownership. */
#ifndef CIA402_H
#define CIA402_H

#include <stdint.h>

typedef enum
{
    CIA402_STATE_NOT_READY_TO_SWITCH_ON = 0x0000,
    CIA402_STATE_SWITCH_ON_DISABLED     = 0x0040,
    CIA402_STATE_READY_TO_SWITCH_ON     = 0x0021,
    CIA402_STATE_SWITCHED_ON            = 0x0023,
    CIA402_STATE_OPERATION_ENABLED      = 0x0027,
    CIA402_STATE_QUICK_STOP_ACTIVE      = 0x0007,
    CIA402_STATE_FAULT_REACTION_ACTIVE  = 0x000F,
    CIA402_STATE_FAULT                  = 0x0008,
    CIA402_STATE_UNKNOWN                = 0xFFFF
} cia402_state_t;

#define CIA402_CONTROLWORD_SHUTDOWN         0x0006
#define CIA402_CONTROLWORD_SWITCH_ON        0x0007
#define CIA402_CONTROLWORD_ENABLE_OPERATION 0x000F

#define CIA402_CONTROLWORD_NEW_SETPOINT     0x001F
#define CIA402_CONTROLWORD_HALT             0x010F

/* Decode relevant statusword bits to CiA402 state enum; pure function. */
cia402_state_t CIA402_DecodeState(uint16_t statusword);
/* Convert decoded CiA 402 state to a diagnostic string; no drive access. */
const char *CIA402_StateToString(cia402_state_t state);
/* Return controlword appropriate to supplied state, or zero for unsupported state; sends nothing. */
uint16_t CIA402_GetEnableControlword(cia402_state_t state);
#endif
