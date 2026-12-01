#include "can_driver.h"
#include "axis.h"
#include "motion_control.h"
#include "lab_motion_limits.h"
#include <string.h>
/*
 * Temporary isolated bxCAN loopback test.
 * Must remain 0 for normal Diagnostic/Motion firmware.
 */
#define CAN_LOOPBACK_TEST 0U
extern axis_t axis_x;
extern axis_t axis_z;
extern CAN_HandleTypeDef hcan1;
static can_driver_tx_diag_t tx_last_failure = {0};
static bool tx_failure_valid = false;

bool CAN_Driver_GetLastTxFailure(
    can_driver_tx_diag_t *diag)
{
    if (diag == NULL)
        return false;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    bool valid = tx_failure_valid;

    if (valid)
        *diag = tx_last_failure;

    __set_PRIMASK(primask);

    return valid;
}
static void CAN_Driver_RecordTxFailure(
    CAN_HandleTypeDef *hcan,
    const CAN_TxHeaderTypeDef *header,
    uint32_t free_mb,
    bool policy_ok,
    HAL_StatusTypeDef status)
{
	if (tx_failure_valid)
	{
	    return;
	}
	tx_last_failure.timestamp = HAL_GetTick();
    tx_last_failure.cob_id = header->StdId;
    tx_last_failure.dlc = header->DLC;
    tx_last_failure.free_mb = free_mb;
    tx_last_failure.herr = HAL_CAN_GetError(hcan);
    tx_last_failure.can_state = (uint32_t)hcan->State;
    tx_last_failure.policy_ok = policy_ok ? 1U : 0U;
    tx_last_failure.hal_status = (uint32_t)status;
    tx_failure_valid = true;
}
static bool x_target_write_armed = false;
#if defined(LAB_X_TARGET_RECONCILE_ENABLE) && \
    (LAB_X_TARGET_RECONCILE_ENABLE != 0U)
static uint32_t x_target_write_expected = 0U;
#endif
bool CAN_Driver_ArmXTargetWrite(uint32_t expected_raw)
{
#if (LAB_X_TARGET_RECONCILE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U)
    if (Motion_GetAuthState(&axis_x) != MOTION_AUTH_DISABLED ||
        axis_x.safety_gate_ok || axis_x.nmt_state != 0x05U)
        return false;
    x_target_write_expected = expected_raw;
    x_target_write_armed = true;
    return true;
#else
    (void)expected_raw;
    return false;
#endif
}
void CAN_Driver_CancelXTargetWrite(void)
{
    x_target_write_armed = false;
}
/* Z-only, one-shot SDO permit. No enabling controlword is authorized. */
static bool z_prep_write_armed = false;
#if (LAB_Z_PREP_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U) && \
    (LAB_Z_WINDOW_CONFIRMED == 1U)
static uint16_t z_prep_write_index;
static uint8_t z_prep_write_sub;
static uint32_t z_prep_write_value;
static bool ZPrepPolicyIdle(void)
{
    return axis_z.nmt_state == 0x7FU &&
        Motion_GetAuthState(&axis_z) == MOTION_AUTH_DISABLED &&
        Motion_GetAuthState(&axis_x) == MOTION_AUTH_DISABLED &&
        !axis_z.safety_gate_ok && !axis_x.safety_gate_ok;
}
#endif
bool CAN_Driver_ArmZPrepWrite(uint16_t index, uint8_t sub, uint32_t value)
{
    z_prep_write_armed = false;
#if (LAB_Z_PREP_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U) && \
    (LAB_Z_WINDOW_CONFIRMED == 1U) && (CAN_TX_LEVEL == CAN_TX_LEVEL_MOTION)
    const bool allowed =
        (index == 0x6040U && sub == 0U && value == 0U) ||
        (index == 0x60FFU && sub == 0U && value == 0U) ||
        (index == 0x607AU && sub == 0U && Motion_ZBenchWindowContains((int32_t)value)) ||
        (index == 0x607DU && sub == 1U && value == (uint32_t)(int32_t)LAB_Z_BENCH_MIN) ||
        (index == 0x607DU && sub == 2U && value == (uint32_t)(int32_t)LAB_Z_BENCH_MAX);
    if (!allowed || !ZPrepPolicyIdle()) return false;
    z_prep_write_index = index;
    z_prep_write_sub = sub;
    z_prep_write_value = value;
    z_prep_write_armed = true;
    return true;
#else
    (void)index; (void)sub; (void)value;
    return false;
#endif
}
void CAN_Driver_CancelZPrepWrite(void)
{
    z_prep_write_armed = false;
}
/* One-shot authorization for exact CSP 20 ms SDOs, nodes X/Z only. */
static bool csp_period_write_armed = false;
#if (LAB_CSP_PERIOD_WRITE_ENABLE == 1U) && (CAN_TX_LEVEL == CAN_TX_LEVEL_CONFIG)
static uint8_t csp_period_write_node = 0U;
static uint8_t csp_period_write_sub = 0U;
static uint8_t csp_period_write_value = 0U;
#endif
bool CAN_Driver_ArmCSPPeriodWrite(uint8_t node_id, uint8_t subindex, uint8_t value)
{
#if (LAB_CSP_PERIOD_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U) && \
    (CAN_TX_LEVEL == CAN_TX_LEVEL_CONFIG)
    axis_t *a = node_id == 1U ? &axis_x : (node_id == 3U ? &axis_z : NULL);
    if (a == NULL || a->nmt_state != 0x7FU || a->safety_gate_ok ||
        Motion_GetAuthState(a) != MOTION_AUTH_DISABLED ||
        !((subindex == 1U && value == 20U) ||
          (subindex == 2U && value == 0xFDU))) return false;
    csp_period_write_node = node_id;
    csp_period_write_sub = subindex;
    csp_period_write_value = value;
    csp_period_write_armed = true;
    return true;
#else
    (void)node_id; (void)subindex; (void)value;
    return false;
#endif
}
void CAN_Driver_CancelCSPPeriodWrite(void)
{
    csp_period_write_armed = false;
}
static volatile uint32_t rx_head = 0U;
static volatile uint32_t rx_tail = 0U;
static volatile uint32_t rx_dropped_count = 0U;

static can_driver_rx_frame_t rx_ring[CAN_DRIVER_RX_RING_SIZE];

#define CAN_DRIVER_SDO_RING_SIZE 16U

static can_driver_rx_frame_t sdo_ring[CAN_DRIVER_SDO_RING_SIZE];
static volatile uint32_t sdo_head = 0U;
static volatile uint32_t sdo_tail = 0U;

bool CAN_Driver_PopRxTimestamped(can_driver_rx_frame_t *frame)
{
    if (frame == NULL)
    {
        return false;
    }

    if (rx_tail == rx_head)
    {
        return false;
    }

    *frame = rx_ring[rx_tail];

    rx_tail = (rx_tail + 1U) % CAN_DRIVER_RX_RING_SIZE;

    return true;
}
bool CAN_Driver_PopSDOResponse(can_driver_rx_frame_t *frame)
{
    if (frame == NULL)
    {
        return false;
    }

    if (sdo_tail == sdo_head)
    {
        return false;
    }

    *frame = sdo_ring[sdo_tail];

    sdo_tail =
        (sdo_tail + 1U) %
        CAN_DRIVER_SDO_RING_SIZE;

    return true;
}
uint32_t CAN_Driver_RxPending(
    CAN_HandleTypeDef *hcan)
{
    (void)hcan;

    uint32_t head = rx_head;
    uint32_t tail = rx_tail;

    if (head >= tail)
    {
        return head - tail;
    }

    return CAN_DRIVER_RX_RING_SIZE - tail + head;
}
uint32_t CAN_Driver_GetRxDroppedCount(void)
{
    return rx_dropped_count;
}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance != CAN1)
    {
        return;
    }

    uint32_t timestamp = DWT->CYCCNT;

    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    if (HAL_CAN_GetRxMessage(
            hcan,
            CAN_RX_FIFO0,
            &header,
            data) != HAL_OK)
    {
        return;
    }
    /* Route SDO responses to the dedicated SDO queue */
    if ((header.IDE == CAN_ID_STD) &&
        (header.StdId >= 0x580U) &&
        (header.StdId <= 0x5FFU))
    {
        uint32_t next_sdo_head =
            (sdo_head + 1U) % CAN_DRIVER_SDO_RING_SIZE;

        if (next_sdo_head == sdo_tail)
        {
            rx_dropped_count++;
            return;
        }

        sdo_ring[sdo_head].header = header;

        for (uint32_t i = 0U; i < 8U; i++)
        {
            sdo_ring[sdo_head].data[i] = data[i];
        }

        sdo_ring[sdo_head].dwt_timestamp = timestamp;

        sdo_head = next_sdo_head;

        return;
    }
    uint32_t next_head =
        (rx_head + 1U) % CAN_DRIVER_RX_RING_SIZE;
    if (next_head == rx_tail)
    {
        rx_dropped_count++;
        return;
    }
    rx_ring[rx_head].header = header;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        rx_ring[rx_head].data[i] = data[i];
    }
    rx_ring[rx_head].dwt_timestamp = timestamp;
    rx_head = next_head;
}
HAL_StatusTypeDef CAN_Driver_Start(CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef filter = {0};
    rx_head = 0U;
    rx_tail = 0U;
    rx_dropped_count = 0U;
    sdo_head = 0U;
    sdo_tail = 0U;
    /*
     * Preserve the exact filter behavior previously used in main.c:
     * accept all standard CAN frames into FIFO0.
     */
    filter.FilterActivation = CAN_FILTER_ENABLE;
    filter.FilterBank = 0;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterIdHigh = 0x0000;
    filter.FilterIdLow = 0x0000;
    filter.FilterMaskIdHigh = 0x0000;
    filter.FilterMaskIdLow = 0x0000;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    if (HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (HAL_CAN_Start(hcan) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (HAL_CAN_ActivateNotification(
            hcan,
            CAN_IT_RX_FIFO0_MSG_PENDING |
            CAN_IT_TX_MAILBOX_EMPTY |
            CAN_IT_ERROR |
            CAN_IT_BUSOFF |
            CAN_IT_ERROR_PASSIVE |
            CAN_IT_ERROR_WARNING |
            CAN_IT_LAST_ERROR_CODE) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return HAL_OK;
}
/* All CAN writes from the application must pass this single policy boundary.
 * WARNING: calls directly to HAL_CAN_AddTxMessage bypass this policy. */
static bool CAN_Driver_IsAllowed(const CAN_TxHeaderTypeDef *h, const uint8_t *d)
{
	if (h->IDE != CAN_ID_STD || h->RTR != CAN_RTR_DATA || h->DLC > 8U)
        return false;
#if CAN_LOOPBACK_TEST == 1U

    /*
     * TEMPORARY: X RPDO1 internal-loopback test.
     *
     * Exact frame:
     * CAN ID: 0x201
     * DLC:    7
     * Data:   00 00 01 09 00 00 00
     *
     * Controlword = 0x0000
     * Mode        = 1
     * Submode     = 9
     *
     * No motor movement is requested.
     */

    if (h->StdId == 0x201U &&
        h->DLC == 7U &&
        d[0] == 0x00U &&
        d[1] == 0x00U &&
        d[2] == 0x01U &&
        d[3] == 0x09U &&
        d[4] == 0x00U &&
        d[5] == 0x00U &&
        d[6] == 0x00U)
    {
        return true;
    }
    /* TEMPORARY: Z RPDO2 internal loopback only. */
    if (h->StdId == 0x303U &&
        h->DLC == 8U &&
        d[0] == 0x00U &&
        d[1] == 0x00U &&
        d[2] == 0x00U &&
        d[3] == 0x00U &&
        d[4] == 0x00U &&
        d[5] == 0x00U &&
        d[6] == 0x00U &&
        d[7] == 0x00U)
    {
        return true;
    }
    /* TEMPORARY: Z RPDO1, isolated internal loopback only. */
    if (h->StdId == 0x203U &&
        h->DLC == 7U &&
        d[0] == 0x00U &&
        d[1] == 0x00U &&
        d[2] == 0x01U &&
        d[3] == 0x09U &&
        d[4] == 0x00U &&
        d[5] == 0x00U &&
        d[6] == 0x00U)
    {
        return true;
    }
    /*
     * TEMPORARY: X RPDO2 internal-loopback test.
     * CAN ID 0x301, DLC 8.
     * Synthetic target position = 0.
     * Synthetic profile velocity = 0.
     * Only permitted in the isolated loopback test.
     */
    if (h->StdId == 0x301U &&
        h->DLC == 8U &&
        d[0] == 0x00U &&
        d[1] == 0x00U &&
        d[2] == 0x00U &&
        d[3] == 0x00U &&
        d[4] == 0x00U &&
        d[5] == 0x00U &&
        d[6] == 0x00U &&
        d[7] == 0x00U)
    {
        return true;
    }
#endif
    /* Read-only expedited SDO upload, only Nodes 1 and 3. */
    if (h->DLC == 8U && (h->StdId == 0x601U || h->StdId == 0x603U) &&
        d[0] == 0x40U && d[4] == 0U && d[5] == 0U &&
        d[6] == 0U && d[7] == 0U)
        return true;
#if (CAN_TX_LEVEL == CAN_TX_LEVEL_CONFIG)
#if (LAB_CSP_PERIOD_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U)
    if (csp_period_write_armed && h->DLC == 8U &&
        h->StdId == (uint32_t)(0x600U + csp_period_write_node) &&
        (csp_period_write_node == 1U || csp_period_write_node == 3U) &&
        d[0] == 0x2FU && d[1] == 0xC2U && d[2] == 0x60U &&
        d[3] == csp_period_write_sub && d[4] == csp_period_write_value &&
        d[5] == 0U && d[6] == 0U && d[7] == 0U)
    {
        axis_t *a = csp_period_write_node == 1U ? &axis_x : &axis_z;
        if (a->nmt_state == 0x7FU && !a->safety_gate_ok &&
            Motion_GetAuthState(a) == MOTION_AUTH_DISABLED)
        {
            csp_period_write_armed = false;
            return true;
        }
    }
#endif
#if (LAB_PDO_TYPE_WRITE_ENABLE == 1U)
    /* Restrict downloads to PDO transmission-type objects, subindex 2.
     * These write operations require a separately selected CONFIG build. */
    if (h->DLC == 8U && (h->StdId == 0x601U || h->StdId == 0x603U) &&
        (d[0] == 0x2FU) && d[2] == 0x14U &&
        (d[1] == 0x00U || d[1] == 0x01U) && d[3] == 0x02U &&
        (d[4] == 1U || d[4] == 255U) &&
        d[5] == 0U && d[6] == 0U && d[7] == 0U)
        return true;
    if (h->DLC == 8U && (h->StdId == 0x601U || h->StdId == 0x603U) &&
        (d[0] == 0x2FU) && d[2] == 0x18U &&
        (d[1] == 0x00U || d[1] == 0x01U) && d[3] == 0x02U &&
        (d[4] == 1U || d[4] == 255U) &&
        d[5] == 0U && d[6] == 0U && d[7] == 0U)
        return true;
#endif /* LAB_PDO_TYPE_WRITE_ENABLE */
#if (LAB_PDO_TYPE_WRITE_ENABLE == 1U)
    /* Only individually addressed NMT Start, Stop and Pre-operational. */
    if (h->StdId == 0x000U && h->DLC == 2U &&
        (d[1] == 1U || d[1] == 3U) &&
        (d[0] == 0x01U || d[0] == 0x02U || d[0] == 0x80U))
        return true;
#endif /* LAB_PDO_TYPE_WRITE_ENABLE */
#elif CAN_TX_LEVEL == CAN_TX_LEVEL_MOTION
#if (LAB_Z_PREP_WRITE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U) && \
    (LAB_Z_WINDOW_CONFIRMED == 1U)
    if (z_prep_write_armed && h->StdId == 0x603U && h->DLC == 8U &&
        d[0] == (z_prep_write_index == 0x6040U ? 0x2BU : 0x23U) &&
        d[3] == z_prep_write_sub &&
        d[1] == (uint8_t)(z_prep_write_index & 0xFFU) &&
        d[2] == (uint8_t)(z_prep_write_index >> 8))
    {
        uint32_t v = (uint32_t)d[4] | ((uint32_t)d[5] << 8) |
            ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
        if (v == z_prep_write_value && ZPrepPolicyIdle())
        {
            z_prep_write_armed = false;
            return true;
        }
    }
#endif
#if (LAB_X_TARGET_RECONCILE_ENABLE == 1U) && (LAB_ACTUATION_APPROVED == 0U)
    /* Consume exactly one expedited 32-bit SDO download to X:0x607A:00.
     * Does not authorize controlword writes, Z writes, or general SDOs.
     * The caller must independently verify disabled state and target bounds. */
    if (x_target_write_armed && h->StdId == 0x601U && h->DLC == 8U &&
        d[0] == 0x23U && d[1] == 0x7AU && d[2] == 0x60U && d[3] == 0x00U)
    {
        uint32_t value = (uint32_t)d[4] | ((uint32_t)d[5] << 8) |
                         ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
        if (value == x_target_write_expected &&
            Motion_GetAuthState(&axis_x) == MOTION_AUTH_DISABLED &&
            !axis_x.safety_gate_ok && axis_x.nmt_state == 0x05U)
        {
            x_target_write_armed = false;
            return true;
        }
    }
#endif

    /* Individual NMT Start: X, and Z only when compiled in.
     * No broadcast commands are permitted. */
    if (h->StdId == 0x000U &&
        h->DLC == 2U &&
        d[0] == 0x01U &&
        (d[1] == 1U
#if defined(ENABLE_Z_MOTION) && ENABLE_Z_MOTION
         || d[1] == 3U
#endif
        ))
    {
        return true;
    }

    const axis_t *a = NULL;
    bool is_rpdo1 = false;
    if (h->StdId == axis_x.rpdo1_cob_id || h->StdId == axis_x.rpdo2_cob_id)
        a = &axis_x;
    else if (h->StdId == axis_z.rpdo1_cob_id || h->StdId == axis_z.rpdo2_cob_id)
        a = &axis_z;
    if (a != NULL) {
    	/*
    	     * Restricted Quick Stop request.
    	     * Controlword 0x0002 requests a CiA 402 Quick Stop.
    	     *
    	     * This permission is independent of the movement safety gate.
    	     * It does not authorize movement.
    	     */
    	    if (h->StdId == a->rpdo1_cob_id &&
    	        h->DLC == 7U)
    	    {
    	        uint16_t controlword =
    	            (uint16_t)d[0] |
    	            ((uint16_t)d[1] << 8);
    	        uint32_t submode =
    	            (uint32_t)d[3] |
    	            ((uint32_t)d[4] << 8) |
    	            ((uint32_t)d[5] << 16) |
    	            ((uint32_t)d[6] << 24);
    	        if (controlword == 0x0002U &&
    	            d[2] == 1U &&
    	            submode == a->drive_submode_0x3202)
    	        {
    	            return true;
    	        }
    	    }
        /* Controlled stop/shutdown requests remain available even if disarmed
         * or fault-latched. These are NOT safety-rated emergency stops. */
        if (h->StdId == a->rpdo1_cob_id && h->DLC == 7U &&
            d[2] == 1U)
        {
            uint16_t cw = (uint16_t)d[0] | ((uint16_t)d[1] << 8);
            uint32_t submode = (uint32_t)d[3] |
                ((uint32_t)d[4] << 8) | ((uint32_t)d[5] << 16) |
                ((uint32_t)d[6] << 24);
            if ((cw == 0x0006U || cw == 0x010FU) &&
                submode == a->drive_submode_0x3202)
                return true;
        }
        if (!Motion_IsPermitted(a))
            return false;
        is_rpdo1 = (h->StdId == a->rpdo1_cob_id);
        /*
         * Restricted CiA 402 initialization.
         * No position or velocity targets are permitted here.
         */
        if (Motion_GetAuthState(a) == MOTION_AUTH_INITIALIZING)
        {
            if (!is_rpdo1 || h->DLC != 7U)
                return false;

            /* Profile Position mode only. */
            if (d[2] != 1U)
                return false;

            /* Require the drive-specific submode to match. */
            uint32_t submode =
                (uint32_t)d[3] |
                ((uint32_t)d[4] << 8) |
                ((uint32_t)d[5] << 16) |
                ((uint32_t)d[6] << 24);

            if (submode != a->drive_submode_0x3202)
                return false;

            uint16_t cw =
                (uint16_t)d[0] |
                ((uint16_t)d[1] << 8);

            /* Initial CiA 402 transitions. */
            if (cw == 0x0006U || cw == 0x0007U)
                return true;

            /*
             * Enable Operation is allowed only after
             * Motion_EnableAxis has verified SWITCHED ON.
             */
            if (cw == 0x000FU)
            {
                return Motion_IsEnableSequenceActive(a) &&
                       a->cia402_state == CIA402_STATE_SWITCHED_ON;
            }

            return false;
        }
        /*
         * Normal RPDO commands require completed
         * initialization and an open safety gate.
         */
        if (!a->safety_gate_ok)
            return false;
        if (Motion_GetAuthState(a) != MOTION_AUTH_READY &&
            Motion_GetAuthState(a) != MOTION_AUTH_MOVING)
            return false;
        if (is_rpdo1)
        {
            if (h->DLC != 7U)
                return false;
            /* RPDO1 must request Profile Position mode. */
            if (d[2] != 1U)
                return false;
            uint16_t controlword =
                (uint16_t)d[0] |
                ((uint16_t)d[1] << 8);
            /* Permit only the expected CiA 402 controlwords. */
            if (controlword != 0x0006U &&  /* Shutdown */
                controlword != 0x0007U &&  /* Switch on */
                controlword != 0x000FU &&  /* Enable operation */
                controlword != 0x001FU &&  /* New setpoint */
                controlword != 0x010FU)    /* Halt */
            {
                return false;
            }
            return true;
        }
        /* RPDO2 contains target position and profile velocity. */
        /* Never accept position targets during initialization or fault. */
        motion_auth_state_t auth_state = Motion_GetAuthState(a);
        if (auth_state != MOTION_AUTH_READY &&
            auth_state != MOTION_AUTH_MOVING)
        {
            return false;
        }
        return (h->DLC == 8U);
    }
    /* No SYNC unless both axes are independently authorized. */
    if (h->StdId == 0x080U && h->DLC == 0U &&
        Motion_IsPermitted(&axis_x) && axis_x.safety_gate_ok &&
        Motion_IsPermitted(&axis_z) && axis_z.safety_gate_ok)
        return true;
#endif
    return false;
}
HAL_StatusTypeDef CAN_Driver_WaitTxFree(
    uint32_t timeout_ms
)
{
    if (__get_IPSR() != 0U ||
        __get_PRIMASK() != 0U)
    {
        return HAL_ERROR;
    }

    uint32_t start = HAL_GetTick();

    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
    {
        if ((uint32_t)(HAL_GetTick() - start) >= timeout_ms)
        {
            return HAL_TIMEOUT;
        }
    }

    return HAL_OK;
}
HAL_StatusTypeDef CAN_Driver_Transmit(
    CAN_HandleTypeDef *hcan,
    CAN_TxHeaderTypeDef *tx_header,
    uint8_t *data,
    uint32_t *mailbox)
{
    HAL_StatusTypeDef status;
    uint32_t primask;
    /* Validate all pointers before accessing them. */
    if ((hcan == NULL) ||
        (tx_header == NULL) ||
        (data == NULL) ||
        (mailbox == NULL))
    {
        return HAL_ERROR;
    }
#if CAN_LOOPBACK_TEST == 1U
    /*
     * Experimental transmissions are permitted only
     * in internal loopback mode.
     *
     * Fail closed if the CAN controller is in normal mode.
     */
    if (hcan->Init.Mode != CAN_MODE_LOOPBACK)
    {
        return HAL_ERROR;
    }
#endif
    /*
     * Serialize CAN TX access between the main loop
     * and interrupt context.
     *
     * Save the previous interrupt state so that this
     * function also works when called from an ISR.
     */
    primask = __get_PRIMASK();
    __disable_irq();
    /*
     * Keep authorization and mailbox submission
     * inside the same critical section.
     */
    if (!CAN_Driver_IsAllowed(tx_header, data))
    {
        CAN_Driver_RecordTxFailure(
            hcan,
            tx_header,
            HAL_CAN_GetTxMailboxesFreeLevel(hcan),
            false,
            HAL_ERROR
        );

        __set_PRIMASK(primask);
        return HAL_ERROR;
    }
    /*
     * HAL_CAN_AddTxMessage is non-blocking.
     * It requests transmission through an available
     * CAN TX mailbox.
     */
    uint32_t free_mb =
        HAL_CAN_GetTxMailboxesFreeLevel(hcan);

    status = HAL_CAN_AddTxMessage(
        hcan,
        tx_header,
        data,
        mailbox
    );

    if (status != HAL_OK)
    {
        CAN_Driver_RecordTxFailure(
            hcan,
            tx_header,
            free_mb,
            true,
            status
        );
    }
    /* Restore the previous interrupt state. */
    __set_PRIMASK(primask);
    return status;
}
HAL_StatusTypeDef CAN_Driver_Receive(
    CAN_HandleTypeDef *hcan,
    CAN_RxHeaderTypeDef *rx_header,
    uint8_t *data)
{
    (void)hcan;

    if ((rx_header == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }
    can_driver_rx_frame_t frame;
    if (!CAN_Driver_PopRxTimestamped(&frame))
    {
        return HAL_ERROR;
    }
    *rx_header = frame.header;
    for (uint32_t i = 0U; i < 8U; i++)
    {
        data[i] = frame.data[i];
    }
    return HAL_OK;
}
