#include "console_registry.h"
#include <assert.h>

typedef enum {
    ID_Unknown, ID_Blocked,
#define TEST_ID(id, name, key, early, predicate, help) ID_##id,
    CONSOLE_COMMAND_LIST(TEST_ID)
#undef TEST_ID
} test_id_t;
static test_id_t called;
static unsigned passes;
#define TEST_HANDLER(id, name, key, early, predicate, help) \
    static console_error_t Handle##id(const char *cmd, const console_command_args_t *args) \
    { (void)cmd; (void)args; called = ID_##id; return CONSOLE_OK; }
CONSOLE_COMMAND_LIST(TEST_HANDLER)
#undef TEST_HANDLER

static console_command_args_t dispatch(const char *cmd, bool sync)
{
    console_command_args_t args = {0};
    called = ID_Unknown;
    const console_command_entry_t *entry = ConsoleRegistry_Find(cmd, true, &args);
    if (!entry) {
        if (sync && !ConsoleRegistry_AllowedDuringSync(cmd)) {
            called = ID_Blocked;
            return args;
        }
        entry = ConsoleRegistry_Find(cmd, false, &args);
    }
    if (entry) entry->handler(cmd, &args);
    return args;
}

static void expect(const char *cmd, bool sync, test_id_t id)
{
    dispatch(cmd, sync);
    if (called != id) {
        fprintf(stderr, "FAIL: '%s' sync=%d: got %d expected %d\n",
            cmd, sync, called, id);
        assert(called == id);
    }
    ++passes;
}

int main(void)
{
    /* Every registry handler plus existing command variations. */
    const struct { const char *cmd; test_id_t id; } cases[] = {
        {"status", ID_Status}, {"log start", ID_LogStart}, {"log stop", ID_LogStop},
        {"sync off", ID_SyncOff}, {"sync reset", ID_SyncReset},
        {"sync on 10", ID_SyncOn}, {"sync on 5", ID_SyncOn},
        {"pdo mode pp", ID_PdoMode}, {"pdo mode csp", ID_PdoMode},
        {"ref x 200 200", ID_Reference}, {"ref z 100 100", ID_Reference},
        {"nmt start all", ID_Nmt}, {"nmt preop z", ID_Nmt},
        {"arm", ID_Arm}, {"enable x pp", ID_Enable}, {"enable z csp", ID_Enable},
        {"disarm", ID_Disarm}, {"disable all", ID_Disable}, {"clear x", ID_Clear},
        {"csp x 100", ID_Csp}, {"csp z -50", ID_Csp}, {"csp xz 100 -50", ID_Csp},
        {"csp inspect", ID_CspInspect}, {"csp inspect x", ID_CspInspect},
        {"csp inspect z", ID_CspInspect}, {"pdo map x", ID_PdoMap},
        {"pdo map z", ID_PdoMap}, {"tx diag", ID_TxDiag},
        {"scaling x", ID_ScalingX}, {"scaling z", ID_ScalingZ},
        {"x stop feedback", ID_XStopFeedback}, {"halt x", ID_Halt}, {"halt z", ID_Halt},
        {"halttest x 10 100", ID_HaltTest}, {"move xz 30 -15", ID_MoveXZ},
        {"move x 30", ID_MoveAxis}, {"move z -15", ID_MoveAxis},
        {"log dump", ID_LogDump}, {"log clear", ID_LogClear}, {"help", ID_Help},
        /* Matching is not approval; malformed prefix inputs remain routed
         * to the same existing rejection paths. */
        {"sync on", ID_SyncOn}, {"csp nonsense", ID_Csp},
        {"move x ", ID_MoveAxis}, {"move xz nonsense", ID_MoveXZ},
        {"halttest garbage", ID_HaltTest}, {"refx 200 200", ID_Reference},
        {"ref x 1", ID_Unknown}, {"ref x 1 2 extra", ID_Unknown},
        {"enable x pp extra", ID_Unknown}, {"disable x extra", ID_Unknown},
        {"clear x extra", ID_Unknown}, {"nmt start all extra", ID_Unknown},
        {"csp inspectjunk", ID_Unknown}, {"status ", ID_Unknown},
        {"move y 10", ID_Unknown}, {"HELP", ID_Unknown}, {"", ID_Unknown}
    };
    for (size_t i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i)
        expect(cases[i].cmd, false, cases[i].id);

    /* Preserve the original early dispatch and raw-input SYNC gate. */
    expect("status", true, ID_Status);
    expect("log start", true, ID_LogStart);
    expect("log stop", true, ID_LogStop);
    expect("sync off", true, ID_SyncOff);
    expect("sync reset", true, ID_SyncReset);
    expect("sync on 10", true, ID_SyncOn);
    expect("tx diag", true, ID_TxDiag);
    expect("csp inspect", true, ID_CspInspect);
    expect("csp inspect x", true, ID_CspInspect);
    expect("csp inspectjunk", true, ID_Unknown);
    expect("halt x", true, ID_Halt);
    expect("halt z", true, ID_Halt);
    const char *blocked[] = {"arm","disarm","enable x pp","disable all","clear x",
        "pdo mode csp","ref x 200 200","nmt start all","move x 30","move xz 30 -15",
        "csp x 30","csp xz 30 -15","halttest x 10 100","log dump","log clear",
        "scaling x","pdo map x","x stop feedback","help","unknown"};
    for (size_t i = 0; i < sizeof(blocked)/sizeof(blocked[0]); ++i)
        expect(blocked[i], true, ID_Blocked);

    console_command_args_t a = dispatch("ref z 10 20", false);
    assert(called == ID_Reference && strcmp(a.axis_name,"z")==0 && a.minus==10 && a.plus==20);
    ++passes;
    a = dispatch("nmt preop all", false);
    assert(called == ID_Nmt && strcmp(a.axis_name,"all")==0 && strcmp(a.action,"preop")==0);
    ++passes;
    a = dispatch("enable x pp", false);
    assert(called == ID_Enable && strcmp(a.axis_name,"x")==0 && strcmp(a.action,"pp")==0);
    ++passes;
    assert(CONSOLE_COMMAND_COUNT == 28U);
    for (size_t i = 0; i < CONSOLE_COMMAND_COUNT; ++i) {
        assert(console_command_table[i].name[0] && console_command_table[i].help[0]);
        assert(console_command_table[i].key[0] && !strchr(console_command_table[i].key, ' '));
        for (size_t j = i+1; j < CONSOLE_COMMAND_COUNT; ++j) {
            assert(strcmp(console_command_table[i].name,console_command_table[j].name)!=0);
            assert(strcmp(console_command_table[i].key,console_command_table[j].key)!=0);
        }
    }
    ++passes;
    printf("Command registry Results: %u passed, 0 failed\n", passes);
    return 0;
}
