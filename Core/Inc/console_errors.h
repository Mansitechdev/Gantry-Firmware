/* console_errors.h — Stable UART terminal reply result codes. Separate from motion results and CSP reason/detail codes. */
#ifndef CONSOLE_ERRORS_H
#define CONSOLE_ERRORS_H

/* Stable UART reply codes; independent of CSP reason and PP stage values. */
typedef enum {
    CONSOLE_OK = 0,               /* Handler completed successfully. */
    CONSOLE_ERR_UNKNOWN = 1,      /* No matching command. */
    CONSOLE_ERR_SYNTAX = 2,       /* Invalid arguments. */
    CONSOLE_ERR_SYNC_ACTIVE = 3,  /* Existing diagnostic SYNC gate refused command. */
    CONSOLE_ERR_GUARD = 4,        /* Existing prerequisite/validation failed. */
    CONSOLE_ERR_COMM = 5,         /* Operation returned communication error. */
    CONSOLE_ERR_TIMEOUT = 6,      /* Operation timed out. */
    CONSOLE_ERR_DRIVE_FAULT = 7,  /* Motion routine reported drive fault. */
    CONSOLE_ERR_CONFIG = 8,       /* Configuration or verification failed. */
    CONSOLE_ERR_CSP = 9,          /* CSP run failed; see reason and masks. */
    CONSOLE_ERR_STOP = 10,        /* Requested shutdown/stop not verified. */
    CONSOLE_ERR_READ = 11,        /* Requested diagnostic data incomplete. */
    CONSOLE_ERR_BUSY = 12,        /* Existing capture/transport busy. */
    CONSOLE_ERR_TOO_LONG = 13,    /* UART command buffer overflow. */
    CONSOLE_ERR_DISABLED = 14,    /* Command blocked by build policy. */
    CONSOLE_ERR_INTERNAL = 15,    /* Unrecognized internal result. */
    CONSOLE_ERR_CANCELLED = 16,   /* CSP reported input cancellation. */
    CONSOLE_ERR_CSP_START = 17    /* CSP startup refused. */
} console_error_t;
#endif
