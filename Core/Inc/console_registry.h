/* console_registry.h — Single registry of command predicates, handler pointers, stable response keys and help text. Owns matching order, not authorization or motion. */
#ifndef CONSOLE_REGISTRY_H
#define CONSOLE_REGISTRY_H

/* Internal command registry. Matching retains the original parser predicates,
 * including its exact/prefix/sscanf distinctions and order. The early entries
 * precede the existing active-SYNC command gate. */
#include "console_errors.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    char axis_name[8], action[12], extra;
    long minus, plus;
} console_command_args_t;

typedef struct {
    const char *name;
    const char *key;
    bool before_sync_gate;
    bool (*matches)(const char *, console_command_args_t *);
    console_error_t (*handler)(const char *, const console_command_args_t *);
    const char *help;
} console_command_entry_t;

#define CONSOLE_COMMAND_LIST(X) \
    X(Status, "status", "status", true, (strcmp(cmd,"status")==0), "Read system and axis status.") \
    X(LogStart, "log start", "log_start", true, (strcmp(cmd,"log start")==0), "Start disabled-drive diagnostic capture; SYNC must already be active.") \
    X(LogStop, "log stop", "log_stop", true, (strcmp(cmd,"log stop")==0), "Stop diagnostic capture.") \
    X(SyncOff, "sync off", "sync_off", true, (strcmp(cmd,"sync off")==0), "Stop diagnostic SYNC and capture.") \
    X(SyncReset, "sync reset", "sync_reset", true, (strcmp(cmd,"sync reset")==0), "Request transport-fault reset; existing guards apply.") \
    X(SyncOn, "sync on 10", "sync_on", true, (strncmp(cmd,"sync on",7U)==0), "Start 10 ms disabled-drive SYNC diagnostic only.") \
    X(PdoMode, "pdo mode pp|csp", "pdo_mode", false, (strcmp(cmd,"pdo mode pp")==0 || strcmp(cmd,"pdo mode csp")==0), "Select and verify PDO configuration while disarmed.") \
    X(Reference, "ref x|z <minus> <plus>", "ref", false, (sscanf(cmd,"ref %7s %ld %ld %c",args->axis_name,&args->minus,&args->plus,&args->extra)==3), "Validate manual clearance window; not homing.") \
    X(Nmt, "nmt start|preop x|z|all", "nmt", false, (sscanf(cmd,"nmt %11s %7s %c",args->action,args->axis_name,&args->extra)==2), "Request NMT state; existing guards apply.") \
    X(Arm, "arm", "arm", false, (strcmp(cmd,"arm")==0), "Request software motion authorization; no automatic motion.") \
    X(Enable, "enable x|z pp", "enable", false, (sscanf(cmd,"enable %7s %11s %c",args->axis_name,args->action,&args->extra)==2), "Prepare/enable PP; standalone CSP enable remains refused.") \
    X(Disarm, "disarm", "disarm", false, (strcmp(cmd,"disarm")==0), "Revoke software authorization; holding torque unchanged.") \
    X(Disable, "disable x|z|all", "disable", false, (sscanf(cmd,"disable %7s %c",args->axis_name,&args->extra)==1), "Request drive disable; approved Z load support required.") \
    X(Clear, "clear x|z", "clear", false, (sscanf(cmd,"clear %7s %c",args->axis_name,&args->extra)==1), "Request fault clear.") \
    X(Csp, "csp x|z <delta>; csp xz <dx> <dz>", "csp", false, (!strncmp(cmd,"csp ",4U) && strncmp(cmd,"csp inspect",11U)!=0), "Run bounded CSP trajectory using existing preflight.") \
    X(CspInspect, "csp inspect [x|z]", "csp_inspect", false, (strcmp(cmd, "csp inspect") == 0 || strcmp(cmd, "csp inspect x") == 0 || strcmp(cmd, "csp inspect z") == 0), "Read CSP capability and timing configuration.") \
    X(PdoMap, "pdo map x|z", "pdo_map", false, (strcmp(cmd, "pdo map x") == 0 || strcmp(cmd, "pdo map z") == 0), "Read PDO maps and transmission types.") \
    X(TxDiag, "tx diag", "tx_diag", false, (strcmp(cmd, "tx diag") == 0), "Read last CAN transmit diagnostic.") \
    X(ScalingX, "scaling x", "scaling_x", false, (strcmp(cmd, "scaling x") == 0), "Read X scaling and torque objects.") \
    X(ScalingZ, "scaling z", "scaling_z", false, (strcmp(cmd, "scaling z") == 0), "Read Z scaling and torque objects.") \
    X(XStopFeedback, "x stop feedback", "x_stop_feedback", false, (strcmp(cmd, "x stop feedback") == 0), "Read X stop feedback; not safety-rated.") \
    X(Halt, "halt x|z", "halt", false, (strcmp(cmd, "halt x") == 0 || strcmp(cmd, "halt z") == 0), "Request existing guarded halt; not an E-stop.") \
    X(HaltTest, "halttest x <delta> <20..500ms>", "halttest", false, (strncmp(cmd, "halttest ", 9) == 0), "Existing supervised X halt experiment.") \
    X(MoveXZ, "move xz <dx> <dz>", "move_xz", false, (strncmp(cmd, "move xz ", 8) == 0), "Bounded coordinated PP move; existing guards apply.") \
    X(MoveAxis, "move x|z <delta>", "move_axis", false, ((strncmp(cmd, "move x ", 7) == 0) || (strncmp(cmd, "move z ", 7) == 0)), "Bounded independent PP move; existing guards apply.") \
    X(LogDump, "log dump", "log_dump", false, (strcmp(cmd, "log dump") == 0), "Print retained timing records when capture stopped.") \
    X(LogClear, "log clear", "log_clear", false, (strcmp(cmd, "log clear") == 0), "Clear timing records.") \
    X(Help, "help", "help", false, (strcmp(cmd,"help")==0), "List the command syntax and purpose.")

#define DECLARE_HANDLER(id, name, key, early, predicate, help) \
    static console_error_t Handle##id(const char *, const console_command_args_t *);
CONSOLE_COMMAND_LIST(DECLARE_HANDLER)
#undef DECLARE_HANDLER

#define DEFINE_MATCH(id, name, key, early, predicate, help) \
    static bool Match##id(const char *cmd, console_command_args_t *args) \
    { (void)args; return predicate; }
CONSOLE_COMMAND_LIST(DEFINE_MATCH)
#undef DEFINE_MATCH

#define TABLE_ROW(id, name, key, early, predicate, help) \
    { name, key, early, Match##id, Handle##id, help },
static const console_command_entry_t console_command_table[] = {
    CONSOLE_COMMAND_LIST(TABLE_ROW)
};
#undef TABLE_ROW

#define CONSOLE_COMMAND_COUNT (sizeof(console_command_table) / sizeof(console_command_table[0]))

/* Find first matching row in requested gate partition; populate caller-owned args or return NULL. */
static inline const console_command_entry_t *ConsoleRegistry_Find(
    const char *cmd, bool before_gate, console_command_args_t *args)
{
    for (size_t i = 0; i < CONSOLE_COMMAND_COUNT; ++i) {
        const console_command_entry_t *entry = &console_command_table[i];
        if (entry->before_sync_gate == before_gate && entry->matches(cmd, args))
            return entry;
    }
    return NULL;
}

/* Test raw input against the existing active-SYNC exception whitelist; true if allowed through this gate. */
static inline bool ConsoleRegistry_AllowedDuringSync(const char *cmd)
{
    return strcmp(cmd,"tx diag")==0 || strncmp(cmd,"csp inspect",11U)==0 ||
           strcmp(cmd,"halt x")==0 || strcmp(cmd,"halt z")==0;
}

#endif
