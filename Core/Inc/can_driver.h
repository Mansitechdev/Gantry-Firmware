#ifndef CAN_DRIVER_H
#define CAN_DRIVER_H

#include "stm32f7xx_hal.h"
#include <stdbool.h>
#include <stdint.h>
#define CAN_DRIVER_RX_RING_SIZE 64U

typedef struct
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    uint32_t dwt_timestamp;
    uint32_t rx_tick_ms; /* ISR observation, not main-loop processing time */
} can_driver_rx_frame_t;
typedef struct
{
    uint32_t failure_count;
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

void CAN_Driver_ServiceRx(void);
bool CAN_Driver_PopRxTimestamped(can_driver_rx_frame_t *frame);
bool CAN_Driver_PopSDOResponse(can_driver_rx_frame_t *frame);
uint32_t CAN_Driver_GetRxDroppedCount(void);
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
