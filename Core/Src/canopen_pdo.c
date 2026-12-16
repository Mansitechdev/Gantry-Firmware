/* canopen_pdo.c — PDO encoding/decoding and legacy TPDO configuration helpers. Depends on CAN transport, SDO and NMT; current paired PDO transaction is owned by pdo_mode. */
#include "canopen_pdo.h"
#include "app_config.h"
#include "can_driver.h"
#include "canopen_sdo.h"
#include "canopen_nmt.h"
extern CAN_HandleTypeDef hcan1;
HAL_StatusTypeDef CANopen_TPDOSyncConfig_RequestRestore(
    canopen_tpdo_sync_config_t *config,
    uint32_t now_ms)
{
    if (config == NULL)
    {
        return HAL_ERROR;
    }

    if (config->node_id == 0U)
    {
        return HAL_ERROR;
    }

    if (!config->synchronous_configured)
    {
        return HAL_ERROR;
    }
    if (config->state != CANOPEN_TPDO_SYNC_STATE_READY)
    {
        return HAL_BUSY;
    }

    config->error = false;

    config->state =
        CANOPEN_TPDO_SYNC_STATE_RESTORE_REQUEST_PREOP;

    config->state_entered_ms = now_ms;

    return HAL_OK;
}
HAL_StatusTypeDef CANopen_TPDOSyncConfig_Request(
    canopen_tpdo_sync_config_t *config,
    uint32_t now_ms)
{
    if (config == NULL)
    {
        return HAL_ERROR;
    }

    if (config->node_id == 0U)
    {
        return HAL_ERROR;
    }

    if (config->state != CANOPEN_TPDO_SYNC_STATE_IDLE)
    {
        return HAL_BUSY;
    }

    config->requested = true;
    config->error = false;

    config->state =
        CANOPEN_TPDO_SYNC_STATE_REQUEST_PREOP;

    config->state_entered_ms = now_ms;

    return HAL_OK;
}
HAL_StatusTypeDef CANopen_SendRPDO1(
    uint16_t cob_id,
    uint16_t controlword,
    int8_t mode,
    uint32_t drive_submode)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0};
    uint32_t mailbox;

    header.StdId = cob_id;
    header.ExtId = 0;
    header.RTR = CAN_RTR_DATA;
    header.IDE = CAN_ID_STD;
    header.DLC = 7;
    header.TransmitGlobalTime = DISABLE;

    /* 0x6040:00 Controlword */
    data[0] = controlword & 0xFF;
    data[1] = (controlword >> 8) & 0xFF;

    /* 0x6060:00 Modes of Operation */
    data[2] = (uint8_t)mode;

    /* 0x3202:00 - keep unchanged for now */
    data[3] = drive_submode & 0xFF;
    data[4] = (drive_submode >> 8) & 0xFF;
    data[5] = (drive_submode >> 16) & 0xFF;
    data[6] = (drive_submode >> 24) & 0xFF;

    return CAN_Driver_Transmit(
        &hcan1,
        &header,
        data,
        &mailbox
    );
}
/*
 * Request CiA402 Quick Stop for a verified Profile Position axis.
 *
 * This function does not change the drive's operating mode.
 * It fails closed if the drive configuration cannot be verified.
 *
 * This is a controlled-stop request, not a safety-rated E-stop.
 */
HAL_StatusTypeDef CANopen_RequestQuickStopChecked(
    const axis_t *axis)
{
    uint8_t actual_mode = 0U;
    uint32_t actual_submode = 0U;

    if (axis == NULL)
        return HAL_ERROR;

    if (axis->node_id != APP_X_NODE_ID && axis->node_id != APP_Z_NODE_ID)
        return HAL_ERROR;

    /* Read the actual operating mode from the drive. */
    if (CANopen_ReadU8(
            axis->node_id,
            0x6061U,
            0x00U,
            &actual_mode,
            500U) != HAL_OK)
    {
        return HAL_ERROR;
    }
    /* Only support Profile Position mode for this implementation. */
    if (actual_mode != 1U)
        return HAL_ERROR;
    /* Read the actual Nanotec submode. */
    if (CANopen_ReadU32(
            axis->node_id,
            0x3202U,
            0x00U,
            &actual_submode,
            500U) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (actual_submode != axis->drive_submode_0x3202)
        return HAL_ERROR;
    /* Quick Stop controlword = 0x0002. */
    return CANopen_SendRPDO1(
        axis->rpdo1_cob_id,
        0x0002U,
        1,
        actual_submode
    );
}
HAL_StatusTypeDef CANopen_TPDOSyncConfig_Process(
    canopen_tpdo_sync_config_t *config,
    axis_t *axis,
    uint32_t now_ms,
    uint32_t timeout_ms)
{
    if ((config == NULL) || (axis == NULL))
    {
        return HAL_ERROR;
    }
    /*
         * Idle configuration does nothing.
         * This also allows the current X1 placeholder
         * with node_id = 0 to remain harmless.
         */
        if (config->state == CANOPEN_TPDO_SYNC_STATE_IDLE)
        {
            return HAL_OK;
        }

        if ((config->node_id == 0U) ||
            (axis->node_id != config->node_id))
        {
            return HAL_ERROR;
        }

        switch (config->state)
        {
        case CANOPEN_TPDO_SYNC_STATE_REQUEST_PREOP:
        {
            if (CANopen_NMT_Send(
                    config->node_id,
                    CANOPEN_NMT_PRE_OPERATIONAL) != HAL_OK)
            {
                config->error = true;
                config->state = CANOPEN_TPDO_SYNC_STATE_ERROR;
                return HAL_ERROR;
            }

            config->state =
                CANOPEN_TPDO_SYNC_STATE_WAIT_PREOP;

            config->state_entered_ms = now_ms;

            return HAL_OK;
        }

        case CANOPEN_TPDO_SYNC_STATE_WAIT_PREOP:
        {
            if (axis->nmt_state ==
                CANOPEN_NMT_STATE_PRE_OPERATIONAL)
            {
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_READ_ORIGINAL;

                config->state_entered_ms = now_ms;

                return HAL_OK;
            }

            if ((uint32_t)(now_ms -
                    config->state_entered_ms) > timeout_ms)
            {
                config->error = true;
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_ERROR;

                return HAL_TIMEOUT;
            }

            return HAL_BUSY;
        }

        case CANOPEN_TPDO_SYNC_STATE_READ_ORIGINAL:
        {
            if (CANopen_TPDOSyncConfig_ReadOriginal(
                    config,
                    timeout_ms) != HAL_OK)
            {
                config->error = true;
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_ERROR;

                return HAL_ERROR;
            }

            config->state =
                CANOPEN_TPDO_SYNC_STATE_APPLY;

            config->state_entered_ms = now_ms;

            return HAL_OK;
        }

        case CANOPEN_TPDO_SYNC_STATE_APPLY:
        {
            if (CANopen_TPDOSyncConfig_Apply(
                    config,
                    timeout_ms) != HAL_OK)
            {
                config->error = true;
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_ERROR;

                return HAL_ERROR;
            }

            config->state =
                CANOPEN_TPDO_SYNC_STATE_REQUEST_OPERATIONAL;

            config->state_entered_ms = now_ms;

            return HAL_OK;
        }

        case CANOPEN_TPDO_SYNC_STATE_REQUEST_OPERATIONAL:
        {
            if (CANopen_NMT_Send(
                    config->node_id,
                    CANOPEN_NMT_START) != HAL_OK)
            {
                config->error = true;
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_ERROR;

                return HAL_ERROR;
            }

            config->state =
                CANOPEN_TPDO_SYNC_STATE_WAIT_OPERATIONAL;

            config->state_entered_ms = now_ms;

            return HAL_OK;
        }

        case CANOPEN_TPDO_SYNC_STATE_WAIT_OPERATIONAL:
        {
            if (axis->nmt_state ==
                CANOPEN_NMT_STATE_OPERATIONAL)
            {
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_READY;

                config->state_entered_ms = now_ms;

                return HAL_OK;
            }

            if ((uint32_t)(now_ms -
                    config->state_entered_ms) > timeout_ms)
            {
                config->error = true;
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_ERROR;

                return HAL_TIMEOUT;
            }

            return HAL_BUSY;
        }

        case CANOPEN_TPDO_SYNC_STATE_READY:
        {
            return HAL_OK;
        }

        case CANOPEN_TPDO_SYNC_STATE_RESTORE_REQUEST_PREOP:
        {
            if (CANopen_NMT_Send(
                    config->node_id,
                    CANOPEN_NMT_PRE_OPERATIONAL) != HAL_OK)
            {
                config->error = true;
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_ERROR;

                return HAL_ERROR;
            }

            config->state =
                CANOPEN_TPDO_SYNC_STATE_RESTORE_WAIT_PREOP;

            config->state_entered_ms = now_ms;

            return HAL_OK;
        }

        case CANOPEN_TPDO_SYNC_STATE_RESTORE_WAIT_PREOP:
        {
            if (axis->nmt_state ==
                CANOPEN_NMT_STATE_PRE_OPERATIONAL)
            {
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_RESTORE;

                config->state_entered_ms = now_ms;

                return HAL_OK;
            }

            if ((uint32_t)(now_ms -
                    config->state_entered_ms) > timeout_ms)
            {
                config->error = true;
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_ERROR;

                return HAL_TIMEOUT;
            }

            return HAL_BUSY;
        }

        case CANOPEN_TPDO_SYNC_STATE_RESTORE:
        {
            if (CANopen_TPDOSyncConfig_Restore(
                    config,
                    timeout_ms) != HAL_OK)
            {
                config->error = true;
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_ERROR;

                return HAL_ERROR;
            }

            config->state =
                CANOPEN_TPDO_SYNC_STATE_RESTORE_REQUEST_OPERATIONAL;

            config->state_entered_ms = now_ms;

            return HAL_OK;
        }

        case CANOPEN_TPDO_SYNC_STATE_RESTORE_REQUEST_OPERATIONAL:
        {
            if (CANopen_NMT_Send(
                    config->node_id,
                    CANOPEN_NMT_START) != HAL_OK)
            {
                config->error = true;
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_ERROR;

                return HAL_ERROR;
            }

            config->state =
                CANOPEN_TPDO_SYNC_STATE_RESTORE_WAIT_OPERATIONAL;

            config->state_entered_ms = now_ms;

            return HAL_OK;
        }

        case CANOPEN_TPDO_SYNC_STATE_RESTORE_WAIT_OPERATIONAL:
        {
            if (axis->nmt_state ==
                CANOPEN_NMT_STATE_OPERATIONAL)
            {
                config->requested = false;
                config->error = false;

                config->state =
                    CANOPEN_TPDO_SYNC_STATE_IDLE;

                config->state_entered_ms = now_ms;

                return HAL_OK;
            }

            if ((uint32_t)(now_ms -
                    config->state_entered_ms) > timeout_ms)
            {
                config->error = true;
                config->state =
                    CANOPEN_TPDO_SYNC_STATE_ERROR;

                return HAL_TIMEOUT;
            }

            return HAL_BUSY;
        }

        case CANOPEN_TPDO_SYNC_STATE_ERROR:
        default:
        {
            return HAL_ERROR;
        }
    }
}
HAL_StatusTypeDef CANopen_SendRPDO2(
    uint16_t cob_id,
    int32_t target_position,
    uint32_t profile_velocity)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[8];
    uint32_t mailbox;

    header.StdId = cob_id;
    header.ExtId = 0;
    header.RTR = CAN_RTR_DATA;
    header.IDE = CAN_ID_STD;
    header.DLC = 8;
    header.TransmitGlobalTime = DISABLE;

    /* 0x607A:00 Target Position */
    data[0] = ((uint32_t)target_position) & 0xFF;
    data[1] = (((uint32_t)target_position) >> 8) & 0xFF;
    data[2] = (((uint32_t)target_position) >> 16) & 0xFF;
    data[3] = (((uint32_t)target_position) >> 24) & 0xFF;

    /* 0x6081:00 Profile Velocity */
    data[4] = profile_velocity & 0xFF;
    data[5] = (profile_velocity >> 8) & 0xFF;
    data[6] = (profile_velocity >> 16) & 0xFF;
    data[7] = (profile_velocity >> 24) & 0xFF;

    return CAN_Driver_Transmit(
        &hcan1,
        &header,
        data,
        &mailbox
    );
}


uint8_t CANopen_DecodeTPDO1(
    uint16_t expected_cob_id,
    const CAN_RxHeaderTypeDef *rx_header,
    const uint8_t *rx_data,
    uint16_t *statusword,
    int8_t *mode)
{

	if ((rx_header == NULL) ||
	    (rx_data == NULL) ||
	    (statusword == NULL) ||
	    (mode == NULL))
	{
	    return 0U;
	}

	if ((rx_header->IDE != CAN_ID_STD) ||
	    (rx_header->RTR != CAN_RTR_DATA) ||
	    (rx_header->StdId != expected_cob_id) ||
	    (rx_header->DLC != 3U))
	{
	    return 0U;
	}


    *statusword =
        ((uint16_t)rx_data[1] << 8) |
        rx_data[0];

    *mode = (int8_t)rx_data[2];

    return 1;
}


uint8_t CANopen_DecodeTPDO2(
    uint16_t expected_cob_id,
    const CAN_RxHeaderTypeDef *rx_header,
    const uint8_t *rx_data,
    int32_t *actual_position)
{

	if ((rx_header == NULL) ||
	    (rx_data == NULL) ||
	    (actual_position == NULL))
	{
	    return 0U;
	}

	if ((rx_header->IDE != CAN_ID_STD) ||
	    (rx_header->RTR != CAN_RTR_DATA) ||
	    (rx_header->StdId != expected_cob_id) ||
	    (rx_header->DLC != 4U))
	{
	    return 0U;
	}


    *actual_position =
        (int32_t)(
            ((uint32_t)rx_data[0])       |
            ((uint32_t)rx_data[1] << 8)  |
            ((uint32_t)rx_data[2] << 16) |
            ((uint32_t)rx_data[3] << 24)
        );

    return 1;
}
HAL_StatusTypeDef CANopen_SetTPDOTransmissionType(
    uint8_t node_id,
    uint8_t tpdo_number,
    uint8_t transmission_type,
    uint8_t *readback_type,
    uint32_t timeout_ms)
{
    if (readback_type == NULL)
    {
        return HAL_ERROR;
    }

    if ((tpdo_number < 1U) ||
        (tpdo_number > 8U))
    {
        return HAL_ERROR;
    }

    uint16_t index =
        (uint16_t)(0x1800U + (tpdo_number - 1U));

    /*
     * Write TPDO transmission type.
     * Subindex 0x02 = transmission type.
     */
    if (CANopen_SDO_Write8(
            node_id,
            index,
            0x02U,
            transmission_type) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /*
     * Read it back so we never assume the drive
     * accepted the requested configuration.
     */
    if (CANopen_ReadU8(
            node_id,
            index,
            0x02U,
            readback_type,
            timeout_ms) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (*readback_type != transmission_type)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}
void CANopen_TPDOSyncConfig_Init(
    canopen_tpdo_sync_config_t *config,
    uint8_t node_id)
{
    if (config == NULL)
    {
        return;
    }

    config->node_id = node_id;

    config->original_tpdo1_type = 0U;
    config->original_tpdo2_type = 0U;

    config->tpdo1_original_valid = false;
    config->tpdo2_original_valid = false;

    config->synchronous_configured = false;

    config->state =
        CANOPEN_TPDO_SYNC_STATE_IDLE;

    config->state_entered_ms = 0U;

    config->requested = false;

    config->error = false;
}
HAL_StatusTypeDef CANopen_TPDOSyncConfig_ReadOriginal(
    canopen_tpdo_sync_config_t *config,
    uint32_t timeout_ms)
{
    if (config == NULL)
    {
        return HAL_ERROR;
    }

    if (config->node_id == 0U)
    {
        return HAL_ERROR;
    }

    uint8_t tpdo1_type = 0U;
    uint8_t tpdo2_type = 0U;

    if (CANopen_ReadTPDOTransmissionType(
            config->node_id,
            1U,
            &tpdo1_type,
            timeout_ms) != HAL_OK)
    {
        return HAL_ERROR;
    }

    config->original_tpdo1_type =
        tpdo1_type;

    config->tpdo1_original_valid =
        true;


    if (CANopen_ReadTPDOTransmissionType(
            config->node_id,
            2U,
            &tpdo2_type,
            timeout_ms) != HAL_OK)
    {
        return HAL_ERROR;
    }

    config->original_tpdo2_type =
        tpdo2_type;

    config->tpdo2_original_valid =
        true;

    return HAL_OK;
}
HAL_StatusTypeDef CANopen_TPDOSyncConfig_Apply(
    canopen_tpdo_sync_config_t *config,
    uint32_t timeout_ms)
{
    if (config == NULL)
    {
        return HAL_ERROR;
    }

    if ((!config->tpdo1_original_valid) ||
        (!config->tpdo2_original_valid))
    {
        return HAL_ERROR;
    }

    uint8_t readback_type = 0U;

    /*
     * TPDO1 -> synchronous cyclic, every SYNC.
     */
    if (CANopen_SetTPDOTransmissionType(
            config->node_id,
            1U,
            1U,
            &readback_type,
            timeout_ms) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /*
     * TPDO2 -> synchronous cyclic, every SYNC.
     */
    if (CANopen_SetTPDOTransmissionType(
            config->node_id,
            2U,
            1U,
            &readback_type,
            timeout_ms) != HAL_OK)
    {
        /*
         * TPDO1 was already changed.
         * Try to return it to its original value.
         */
        (void)CANopen_SetTPDOTransmissionType(
            config->node_id,
            1U,
            config->original_tpdo1_type,
            &readback_type,
            timeout_ms);

        return HAL_ERROR;
    }

    config->synchronous_configured = true;

    return HAL_OK;
}
HAL_StatusTypeDef CANopen_TPDOSyncConfig_Restore(
    canopen_tpdo_sync_config_t *config,
    uint32_t timeout_ms)
{
    if (config == NULL)
    {
        return HAL_ERROR;
    }

    if ((!config->tpdo1_original_valid) ||
        (!config->tpdo2_original_valid))
    {
        return HAL_ERROR;
    }

    uint8_t readback_type = 0U;
    HAL_StatusTypeDef result = HAL_OK;

    /*
     * Restore TPDO1.
     */
    if (CANopen_SetTPDOTransmissionType(
            config->node_id,
            1U,
            config->original_tpdo1_type,
            &readback_type,
            timeout_ms) != HAL_OK)
    {
        result = HAL_ERROR;
    }

    /*
     * Restore TPDO2.
     */
    if (CANopen_SetTPDOTransmissionType(
            config->node_id,
            2U,
            config->original_tpdo2_type,
            &readback_type,
            timeout_ms) != HAL_OK)
    {
        result = HAL_ERROR;
    }

    if (result == HAL_OK)
    {
        config->synchronous_configured = false;
    }

    return result;
}
HAL_StatusTypeDef CANopen_ReadTPDOTransmissionType(
    uint8_t node_id,
    uint8_t tpdo_number,
    uint8_t *transmission_type,
    uint32_t timeout_ms)
{
    if (transmission_type == NULL)
    {
        return HAL_ERROR;
    }

    if ((tpdo_number < 1U) ||
        (tpdo_number > 8U))
    {
        return HAL_ERROR;
    }

    uint16_t index =
        (uint16_t)(0x1800U + (tpdo_number - 1U));

    return CANopen_ReadU8(
        node_id,
        index,
        0x02U,
        transmission_type,
        timeout_ms
    );
}
