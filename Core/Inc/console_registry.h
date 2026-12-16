#ifndef CONSOLE_REGISTRY_H
#define CONSOLE_REGISTRY_H

/* Internal command registry. Matching retains the original parser predicates,
 * including its exact/prefix/sscanf distinctions and order. The early entries
 * precede the existing active-SYNC command gate. */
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
    bool before_sync_gate;
    bool (*matches)(const char *, console_command_args_t *);
    void (*handler)(const char *, const console_command_args_t *);
    const char *help;
} console_command_entry_t;

#define CONSOLE_COMMAND_LIST(X) \
    X(Status, "status", true, (strcmp(cmd,"status")==0), "Read system and axis status.") \
    X(LogStart, "log start", true, (strcmp(cmd,"log start")==0), "Start disabled-drive diagnostic capture; SYNC must already be active.") \
    X(LogStop, "log stop", true, (strcmp(cmd,"log stop")==0), "Stop diagnostic capture.") \
    X(SyncOff, "sync off", true, (strcmp(cmd,"sync off")==0), "Stop diagnostic SYNC and capture.") \
    X(SyncReset, "sync reset", true, (strcmp(cmd,"sync reset")==0), "Request transport-fault reset; existing guards apply.") \
    X(SyncOn, "sync on 10", true, (strncmp(cmd,"sync on",7U)==0), "Start 10 ms disabled-drive SYNC diagnostic only.") \
    X(PdoMode, "pdo mode pp|csp", false, (strcmp(cmd,"pdo mode pp")==0 || strcmp(cmd,"pdo mode csp")==0), "Select and verify PDO configuration while disarmed.") \
    X(Reference, "ref x|z <minus> <plus>", false, (sscanf(cmd,"ref %7s %ld %ld %c",args->axis_name,&args->minus,&args->plus,&args->extra)==3), "Validate manual clearance window; not homing.") \
    X(Nmt, "nmt start|preop x|z|all", false, (sscanf(cmd,"nmt %11s %7s %c",args->action,args->axis_name,&args->extra)==2), "Request NMT state; existing guards apply.") \
    X(Arm, "arm", false, (strcmp(cmd,"arm")==0), "Request software motion authorization; no automatic motion.") \
    X(Enable, "enable x|z pp", false, (sscanf(cmd,"enable %7s %11s %c",args->axis_name,args->action,&args->extra)==2), "Prepare/enable PP; standalone CSP enable remains refused.") \
    X(Disarm, "disarm", false, (strcmp(cmd,"disarm")==0), "Revoke software authorization; holding torque unchanged.") \
    X(Disable, "disable x|z|all", false, (sscanf(cmd,"disable %7s %c",args->axis_name,&args->extra)==1), "Request drive disable; approved Z load support required.") \
    X(Clear, "clear x|z", false, (sscanf(cmd,"clear %7s %c",args->axis_name,&args->extra)==1), "Request fault clear.") \
    X(Csp, "csp x|z <delta>; csp xz <dx> <dz>", false, (!strncmp(cmd,"csp ",4U) && strncmp(cmd,"csp inspect",11U)!=0), "Run bounded CSP trajectory using existing preflight.") \
    X(CspInspect, "csp inspect [x|z]", false, (strcmp(cmd, "csp inspect") == 0 || strcmp(cmd, "csp inspect x") == 0 || strcmp(cmd, "csp inspect z") == 0), "Read CSP capability and timing configuration.") \
    X(PdoMap, "pdo map x|z", false, (strcmp(cmd, "pdo map x") == 0 || strcmp(cmd, "pdo map z") == 0), "Read PDO maps and transmission types.") \
    X(TxDiag, "tx diag", false, (strcmp(cmd, "tx diag") == 0), "Read last CAN transmit diagnostic.") \
    X(ScalingX, "scaling x", false, (strcmp(cmd, "scaling x") == 0), "Read X scaling and torque objects.") \
    X(ScalingZ, "scaling z", false, (strcmp(cmd, "scaling z") == 0), "Read Z scaling and torque objects.") \
    X(XStopFeedback, "x stop feedback", false, (strcmp(cmd, "x stop feedback") == 0), "Read X stop feedback; not safety-rated.") \
    X(Halt, "halt x|z", false, (strcmp(cmd, "halt x") == 0 || strcmp(cmd, "halt z") == 0), "Request existing guarded halt; not an E-stop.") \
    X(HaltTest, "halttest x <delta> <20..500ms>", false, (strncmp(cmd, "halttest ", 9) == 0), "Existing supervised X halt experiment.") \
    X(MoveXZ, "move xz <dx> <dz>", false, (strncmp(cmd, "move xz ", 8) == 0), "Bounded coordinated PP move; existing guards apply.") \
    X(MoveAxis, "move x|z <delta>", false, ((strncmp(cmd, "move x ", 7) == 0) || (strncmp(cmd, "move z ", 7) == 0)), "Bounded independent PP move; existing guards apply.") \
    X(LogDump, "log dump", false, (strcmp(cmd, "log dump") == 0), "Print retained timing records when capture stopped.") \
    X(LogClear, "log clear", false, (strcmp(cmd, "log clear") == 0), "Clear timing records.") \
    X(Help, "help", false, (strcmp(cmd,"help")==0), "List the command syntax and purpose.")

#define DECLARE_HANDLER(id, name, early, predicate, help) \
    static void Handle##id(const char *, const console_command_args_t *);
CONSOLE_COMMAND_LIST(DECLARE_HANDLER)
#undef DECLARE_HANDLER

#define DEFINE_MATCH(id, name, early, predicate, help) \
    static bool Match##id(const char *cmd, console_command_args_t *args) \
    { (void)args; return predicate; }
CONSOLE_COMMAND_LIST(DEFINE_MATCH)
#undef DEFINE_MATCH

#define TABLE_ROW(id, name, early, predicate, help) \
    { name, early, Match##id, Handle##id, help },
static const console_command_entry_t console_command_table[] = {
    CONSOLE_COMMAND_LIST(TABLE_ROW)
};
#undef TABLE_ROW

#define CONSOLE_COMMAND_COUNT (sizeof(console_command_table) / sizeof(console_command_table[0]))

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

/* Same raw-input whitelist as the original active-SYNC gate. */
static inline bool ConsoleRegistry_AllowedDuringSync(const char *cmd)
{
    return strcmp(cmd,"tx diag")==0 || strncmp(cmd,"csp inspect",11U)==0 ||
           strcmp(cmd,"halt x")==0 || strcmp(cmd,"halt z")==0;
}

#endif
