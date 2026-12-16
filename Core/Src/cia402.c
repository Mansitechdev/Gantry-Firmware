/* cia402.c — CiA402 statusword decoding and controlword selection helpers. Pure value conversion; no CAN or drive state ownership. */
#include "cia402.h"

cia402_state_t CIA402_DecodeState(uint16_t statusword)
{
    uint16_t masked = statusword & 0x006F;

    switch (masked)
    {
        case 0x0000:
            return CIA402_STATE_NOT_READY_TO_SWITCH_ON;

        case 0x0040:
            return CIA402_STATE_SWITCH_ON_DISABLED;

        case 0x0021:
            return CIA402_STATE_READY_TO_SWITCH_ON;

        case 0x0023:
            return CIA402_STATE_SWITCHED_ON;

        case 0x0027:
            return CIA402_STATE_OPERATION_ENABLED;

        case 0x0007:
            return CIA402_STATE_QUICK_STOP_ACTIVE;

        case 0x000F:
            return CIA402_STATE_FAULT_REACTION_ACTIVE;

        case 0x0008:
            return CIA402_STATE_FAULT;

        default:
            return CIA402_STATE_UNKNOWN;
    }
}


const char *CIA402_StateToString(cia402_state_t state)
{
    switch (state)
    {
        case CIA402_STATE_NOT_READY_TO_SWITCH_ON:
            return "NOT READY TO SWITCH ON";

        case CIA402_STATE_SWITCH_ON_DISABLED:
            return "SWITCH ON DISABLED";

        case CIA402_STATE_READY_TO_SWITCH_ON:
            return "READY TO SWITCH ON";

        case CIA402_STATE_SWITCHED_ON:
            return "SWITCHED ON";

        case CIA402_STATE_OPERATION_ENABLED:
            return "OPERATION ENABLED";

        case CIA402_STATE_QUICK_STOP_ACTIVE:
            return "QUICK STOP ACTIVE";

        case CIA402_STATE_FAULT_REACTION_ACTIVE:
            return "FAULT REACTION ACTIVE";

        case CIA402_STATE_FAULT:
            return "FAULT";

        default:
            return "UNKNOWN";
    }
}
    uint16_t CIA402_GetEnableControlword(cia402_state_t state)
    {
        switch (state)
        {
            case CIA402_STATE_SWITCH_ON_DISABLED:
                return CIA402_CONTROLWORD_SHUTDOWN;

            case CIA402_STATE_READY_TO_SWITCH_ON:
                return CIA402_CONTROLWORD_SWITCH_ON;

            case CIA402_STATE_SWITCHED_ON:
                return CIA402_CONTROLWORD_ENABLE_OPERATION;

            case CIA402_STATE_OPERATION_ENABLED:
                return CIA402_CONTROLWORD_ENABLE_OPERATION;

            default:
                return 0x0000;
        }
}
