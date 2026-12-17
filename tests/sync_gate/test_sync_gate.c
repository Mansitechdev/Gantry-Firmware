#include "csp_config.h"
#include "canopen_sync.h"
#include "can_driver.h"
#include <stdio.h>
#include <stdbool.h>
extern CAN_HandleTypeDef hcan1;
extern uint32_t test_free_mailboxes, test_completion_flags, test_abort_count;
static unsigned passed, failed, sync_sent, target_sent;
static bool fail_enqueue;
static uint32_t chosen_mailbox;
static void verdict(const char *name, bool ok) {
    printf("%s: %s\n",ok?"PASS":"FAIL",name); if(ok) ++passed; else ++failed;
}
/* Isolated bus stub: success represents enqueue only; callbacks are injected
 * explicitly below. This is not the production R5 authorization policy. */
HAL_StatusTypeDef CAN_Driver_Transmit(CAN_HandleTypeDef *h, CAN_TxHeaderTypeDef *hdr,
                                       uint8_t *d, uint32_t *mb) {
    (void)h;
    if (!CANopen_SYNC_GateAllowsTx(hdr,d) || fail_enqueue) return HAL_ERROR;
    *mb=chosen_mailbox;
    if (hdr->StdId==0x80U) ++sync_sent;
    if (hdr->StdId==0x301U || hdr->StdId==0x303U) ++target_sent;
    return HAL_OK;
}
static void init(void) {
    CANopen_SYNC_Init(); hcan1.State=HAL_CAN_STATE_LISTENING; hcan1.ErrorCode=0;
    test_free_mailboxes=3U; test_completion_flags=0; test_abort_count=0;
    chosen_mailbox=CAN_TX_MAILBOX0; sync_sent=target_sent=0; fail_enqueue=false;
    DWT->CYCCNT=0;
}
/* A gated start ignores the first, partial TIM6 tick. */
#define FIRST_DEADLINE (CSP_CYCLE_PERIOD_MS + 1U)
static void tick(unsigned n) { while(n--) { DWT->CYCCNT+=1000U; CANopen_SYNC_TimerTick(); } }
int main(void) {
    const canopen_sync_state_t *s=CANopen_SYNC_GetState(); canopen_sync_cycle_t cycle={0};
    init(); verdict("invalid target masks refused",CANopen_SYNC_StartTargetGated(0)==HAL_ERROR && CANopen_SYNC_StartTargetGated(4)==HAL_ERROR);
    test_completion_flags=CAN_FLAG_RQCP0;
    verdict("idle mailbox with unresolved IRQ cannot start",CANopen_SYNC_StartTargetGated(3)==HAL_BUSY);
    test_completion_flags=0;
    verdict("paired gated start",CANopen_SYNC_StartTargetGated(3)==HAL_OK);
    verdict("queue X does not confirm X",CANopen_SYNC_QueueTarget(1,10,30)==HAL_OK && s->pending_target==1 && s->confirmed_targets==0);
    verdict("second target cannot reuse pending mailbox",CANopen_SYNC_QueueTarget(2,20,30)==HAL_BUSY);
    CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX1);
    verdict("unrelated callback cannot confirm target",s->pending_target==1 && s->confirmed_targets==0);
    CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0);
    verdict("matching callback confirms X",s->pending_target==0 && s->confirmed_targets==1);
    verdict("duplicate X refused",CANopen_SYNC_QueueTarget(1,11,30)==HAL_BUSY);
    test_completion_flags=CAN_FLAG_RQCP0;
    verdict("unprocessed completion prevents reuse",CANopen_SYNC_QueueTarget(2,20,30)==HAL_BUSY);
    test_completion_flags=0; chosen_mailbox=CAN_TX_MAILBOX1;
    verdict("queue Z is not completion",CANopen_SYNC_QueueTarget(2,20,30)==HAL_OK && s->confirmed_targets==1);
    CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX1);
    verdict("both targets confirmed",s->confirmed_targets==3 && target_sent==2);
    tick(FIRST_DEADLINE - 1U); verdict("no SYNC before timer deadline",sync_sent==0);
    chosen_mailbox=CAN_TX_MAILBOX2; tick(1);
    verdict("both confirmations permit exactly one SYNC",sync_sent==1 && s->tx_pending && s->cycle_count==1 && s->completed_cycle_count==0 && s->confirmed_targets==0);
    verdict("queued SYNC is not completed-cycle evidence",!CANopen_SYNC_GetCompletedCycle(&cycle));
    verdict("next target blocked until SYNC TXOK",CANopen_SYNC_QueueTarget(1,10,30)==HAL_BUSY);
    CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX2);
    verdict("completed cycle snapshot",CANopen_SYNC_GetCompletedCycle(&cycle) && cycle.cycle==1 && cycle.completed_dwt==DWT->CYCCNT);
    tick(CSP_CYCLE_PERIOD_MS); verdict("old confirmations cannot authorize next SYNC",sync_sent==1 && CANopen_SYNC_HasTxFault() && !s->enabled);
    init(); CANopen_SYNC_StartTargetGated(3); CANopen_SYNC_QueueTarget(1,0,30); CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0); tick(FIRST_DEADLINE);
    verdict("partial confirmation suppresses SYNC",sync_sent==0 && CANopen_SYNC_HasTxFault());
    init(); CANopen_SYNC_StartTargetGated(1); CANopen_SYNC_QueueTarget(1,0,30); tick(FIRST_DEADLINE);
    verdict("late target aborts once and suppresses SYNC",sync_sent==0 && test_abort_count==1 && s->pending_target==1 && CANopen_SYNC_HasTxFault());
    verdict("reset refuses pending target",CANopen_SYNC_ResetFault()==HAL_BUSY);
    CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0);
    verdict("late completion cannot clear fault or confirm",s->confirmed_targets==0 && CANopen_SYNC_HasTxFault() && !s->pending_target);
    verdict("Fault detail survives late target completion and stop",s->fault_detail==SYNC_DIAG_DEADLINE_TARGET_PENDING);
    CANopen_SYNC_Stop();
    verdict("Stop cannot overwrite first scheduler fault",s->fault_detail==SYNC_DIAG_DEADLINE_TARGET_PENDING);
    verdict("explicit reset only after ownership released",CANopen_SYNC_ResetFault()==HAL_OK);
    verdict("Explicit verified reset clears diagnostic latch",s->fault_detail==SYNC_DIAG_NONE);
    init(); CANopen_SYNC_StartTargetGated(1); CANopen_SYNC_QueueTarget(1,0,30); CANopen_SYNC_OnTxAbort(CAN_TX_MAILBOX0); tick(FIRST_DEADLINE);
    verdict("target abort suppresses SYNC",sync_sent==0 && CANopen_SYNC_HasTxFault() && !s->pending_target);
    init(); CANopen_SYNC_StartTargetGated(1); CANopen_SYNC_QueueTarget(1,0,30); CANopen_SYNC_OnCanError(HAL_CAN_ERROR_TX_TERR0); tick(FIRST_DEADLINE);
    verdict("target terminal error suppresses SYNC",sync_sent==0 && CANopen_SYNC_HasTxFault() && !s->pending_target);
    init(); CANopen_SYNC_StartTargetGated(1); CANopen_SYNC_QueueTarget(1,0,30); CANopen_SYNC_OnCanError(HAL_CAN_ERROR_BOF); tick(FIRST_DEADLINE);
    verdict("bus-off aborts pending target",sync_sent==0 && CANopen_SYNC_HasTxFault() && test_abort_count==1);
    init(); CANopen_SYNC_StartTargetGated(1); fail_enqueue=true;
    verdict("enqueue failure latches fault",CANopen_SYNC_QueueTarget(1,0,30)==HAL_ERROR && CANopen_SYNC_HasTxFault());
    init(); CANopen_SYNC_StartTargetGated(2); CANopen_SYNC_QueueTarget(2,0,30); CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0); tick(FIRST_DEADLINE);
    verdict("single-axis gate works",sync_sent==1 && s->tx_pending);
    init(); CANopen_SYNC_StartTargetGated(1); CAN_TxHeaderTypeDef h={.StdId=0x80,.DLC=0}; uint8_t data[8]={0};
    verdict("raw SYNC cannot bypass target gate",!CANopen_SYNC_GateAllowsTx(&h,data));
    h.StdId=0x301; h.DLC=8; verdict("raw target cannot bypass scope",!CANopen_SYNC_GateAllowsTx(&h,data));
    h.StdId=0x601; verdict("unrelated traffic blocked during gate",!CANopen_SYNC_GateAllowsTx(&h,data));
    CANopen_SYNC_QueueTarget(1,0,30); h.StdId=0x201; h.DLC=7; data[0]=2;
    verdict("approved stop cancels gate before enqueue",CANopen_SYNC_GateAllowsTx(&h,data) && !s->enabled && CANopen_SYNC_HasTxFault() && test_abort_count==1);
    tick(CSP_CYCLE_PERIOD_MS); verdict("no SYNC after stop",sync_sent==0);
    cycle=(canopen_sync_cycle_t){.cycle=1,.period_ms=10,.scheduled_dwt=100,.completed_dwt=120};
    verdict("current feedback time accepted",CANopen_SYNC_FeedbackIsCurrent(&cycle,130,140,1000));
    verdict("pre-completion, future, stale feedback rejected",!CANopen_SYNC_FeedbackIsCurrent(&cycle,119,140,1000)&&!CANopen_SYNC_FeedbackIsCurrent(&cycle,150,140,1000)&&!CANopen_SYNC_FeedbackIsCurrent(&cycle,130,10100,1000));
    cycle.scheduled_dwt=UINT32_MAX-10U; cycle.completed_dwt=UINT32_MAX-2U;
    verdict("DWT wrap accepted for current cycle",CANopen_SYNC_FeedbackIsCurrent(&cycle,2,5,1000));
    init(); CANopen_SYNC_StartTargetGated(1);
    verdict("C12 clean finish refuses zero completed cycles",CANopen_SYNC_FinishTargetGated()==HAL_BUSY && s->enabled);
    CANopen_SYNC_QueueTarget(1,0,30);
    verdict("C12 clean finish refuses pending target",CANopen_SYNC_FinishTargetGated()==HAL_BUSY);
    CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0);
    verdict("C12 clean finish refuses unapplied target",CANopen_SYNC_FinishTargetGated()==HAL_BUSY);
    tick(FIRST_DEADLINE);
    verdict("C12 clean finish refuses pending SYNC",CANopen_SYNC_FinishTargetGated()==HAL_BUSY);
    CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0);
    test_completion_flags=CAN_FLAG_RQCP0;
    verdict("C12 clean finish refuses unresolved IRQ",CANopen_SYNC_FinishTargetGated()==HAL_BUSY);
    test_completion_flags=0;
    verdict("C12 clean finish after completed cycle",CANopen_SYNC_FinishTargetGated()==HAL_OK && !s->enabled && !CANopen_SYNC_HasTxFault());
    tick(2U * CSP_CYCLE_PERIOD_MS); verdict("C12 no further SYNC after clean finish",sync_sent==1);
    init(); CANopen_SYNC_StartTargetGated(1); CANopen_SYNC_Stop();
    verdict("C12 abort remains latched and cannot clean finish",CANopen_SYNC_HasTxFault() && CANopen_SYNC_FinishTargetGated()==HAL_BUSY);
    init(); CANopen_SYNC_StartTargetGated(3); tick(FIRST_DEADLINE);
    verdict("Diagnostic missing confirmations",s->fault_detail==SYNC_DIAG_DEADLINE_TARGET_MISSING);
    init(); CANopen_SYNC_StartTargetGated(1); CANopen_SYNC_QueueTarget(1,0,30);
    CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0); test_completion_flags=CAN_FLAG_RQCP0; tick(FIRST_DEADLINE);
    verdict("Diagnostic controller busy despite confirmations",s->fault_detail==SYNC_DIAG_DEADLINE_CONTROLLER_BUSY);
    init(); CANopen_SYNC_StartTargetGated(1); CANopen_SYNC_QueueTarget(1,0,30);
    CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0); tick(FIRST_DEADLINE); tick(CSP_CYCLE_PERIOD_MS);
    verdict("Diagnostic outstanding SYNC",s->fault_detail==SYNC_DIAG_DEADLINE_SYNC_PENDING);
    init(); CANopen_SYNC_StartTargetGated(1); CANopen_SYNC_QueueTarget(1,0,30);
    CANopen_SYNC_OnCanError(HAL_CAN_ERROR_BOF);
    verdict("Diagnostic bus off",s->fault_detail==SYNC_DIAG_BUS_OFF);
    init(); CANopen_SYNC_StartTargetGated(1); fail_enqueue=true;
    (void)CANopen_SYNC_QueueTarget(1,0,30);
    verdict("Diagnostic target enqueue failure",s->fault_detail==SYNC_DIAG_TARGET_SUBMIT);
    init(); CANopen_SYNC_StartTargetGated(1); tick(1);
    verdict("W16 first partial tick after gated start is never a deadline",!CANopen_SYNC_HasTxFault() && s->enabled && sync_sent==0);
    tick(CSP_CYCLE_PERIOD_MS - 1U);
    verdict("W16 no deadline before one full period after the partial tick",!CANopen_SYNC_HasTxFault() && sync_sent==0);
    tick(1); verdict("W16 first deadline still enforced after one full period",CANopen_SYNC_HasTxFault() && s->fault_detail==SYNC_DIAG_DEADLINE_TARGET_MISSING);
    init(); CANopen_SYNC_StartTargetGated(1); tick(1); CANopen_SYNC_QueueTarget(1,0,30); CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0);
    tick(CSP_CYCLE_PERIOD_MS); verdict("W16 target confirmed after the partial tick gets its SYNC",sync_sent==1 && !CANopen_SYNC_HasTxFault());
    CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0); CANopen_SYNC_QueueTarget(1,1,30); CANopen_SYNC_OnTxComplete(CAN_TX_MAILBOX0);
    tick(CSP_CYCLE_PERIOD_MS); verdict("W16 later cycles keep the exact period",sync_sent==2 && !CANopen_SYNC_HasTxFault());
    init(); CANopen_SYNC_Start(CSP_CYCLE_PERIOD_MS); tick(CSP_CYCLE_PERIOD_MS);
    verdict("W16 ungated SYNC timing unchanged",sync_sent==1);
    printf("\nSYNC gate Results: %u passed, %u failed\n",passed,failed); return failed?1:0;
}
