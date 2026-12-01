#ifndef CAN_DRIVER_H
#define CAN_DRIVER_H

#include "stm32f7xx_hal.h"
#include <stdbool.h>
#include <stdint.h>
#define CAN_DRIVER_RX_RING_SIZE 64U

/* Compile-time, mutually exclusive transmit profiles. DEFAULT = diagnostics. */
#define CAN_TX_LEVEL_DIAGNOSTIC  0U
#define CAN_TX_LEVEL_CONFIG      1U
#define CAN_TX_LEVEL_MOTION      2U
#ifndef CAN_TX_LEVEL
#define CAN_TX_LEVEL CAN_TX_LEVEL_DIAGNOSTIC
#endif
#if ((CAN_TX_LEVEL != CAN_TX_LEVEL_DIAGNOSTIC) && \
     (CAN_TX_LEVEL != CAN_TX_LEVEL_CONFIG) && \
     (CAN_TX_LEVEL != CAN_TX_LEVEL_MOTION))
#error "Invalid CAN TX level: no unrestricted mode exists"
#endif


typedef struct
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    uint32_t dwt_timestamp;
} can_driver_rx_frame_t;
typedef struct
{
    uint32_t timestamp;
    uint32_t cob_id;
    uint32_t dlc;
    uint32_t free_mb;
    uint32_t herr;
    uint32_t can_state;
    uint32_t policy_ok;
    uint32_t hal_status;
} can_driver_tx_diag_t;

bool CAN_Driver_GetLastTxFailure(
    can_driver_tx_diag_t *diag
);
HAL_StatusTypeDef CAN_Driver_WaitTxFree(
    uint32_t timeout_ms
);

bool CAN_Driver_PopRxTimestamped(can_driver_rx_frame_t *frame);
bool CAN_Driver_PopSDOResponse(can_driver_rx_frame_t *frame);
uint32_t CAN_Driver_GetRxDroppedCount(void);
/* Narrow one-shot permission for a single X 0x607A download; no Z writes. */
bool CAN_Driver_ArmXTargetWrite(uint32_t expected_raw);
void CAN_Driver_CancelXTargetWrite(void);
/* Narrow one-shot configuration permissions. Default builds reject writes. */
bool CAN_Driver_ArmCSPPeriodWrite(uint8_t node_id, uint8_t subindex, uint8_t value);
void CAN_Driver_CancelCSPPeriodWrite(void);
bool CAN_Driver_ArmZPrepWrite(uint16_t index, uint8_t sub, uint32_t value);
void CAN_Driver_CancelZPrepWrite(void);

/*
 * Configure the existing CAN filter and start CAN.
 *
 * Important:
 * - Does NOT change CAN bitrate/timing.
 * - Uses CAN_RX_FIFO0, same as the current firmware.
 * - Keeps the current accept-all filter behavior.
 */
HAL_StatusTypeDef CAN_Driver_Start(CAN_HandleTypeDef *hcan);

/*
 * Generic CAN transmit wrapper.
 *
 * The caller still prepares the CAN header and payload.
 * This keeps CANopen protocol logic outside the driver.
 */
HAL_StatusTypeDef CAN_Driver_Transmit(
    CAN_HandleTypeDef *hcan,
    CAN_TxHeaderTypeDef *tx_header,
    uint8_t *data,
    uint32_t *mailbox
);

/*
 * Return number of frames waiting in RX FIFO0.
 */
uint32_t CAN_Driver_RxPending(
    CAN_HandleTypeDef *hcan
);

/*
 * Receive one CAN frame from RX FIFO0.
 */
HAL_StatusTypeDef CAN_Driver_Receive(
    CAN_HandleTypeDef *hcan,
    CAN_RxHeaderTypeDef *rx_header,
    uint8_t *data
);

#endif /* CAN_DRIVER_H */
