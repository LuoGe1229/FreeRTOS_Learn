//
// Created by ASUS on 2026/12/10.
//
#include "bsp_can.h"
// #include "can.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static CAN_RxMonitor_t can_rx_monitor = {0};

volatile uint32_t can_rx_count = 0;

HAL_StatusTypeDef BSP_CAN_Init(void) {
    CAN_FilterTypeDef filter = {};
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0x0000;
    filter.FilterIdLow = 0x0000;

    filter.FilterMaskIdHigh = 0x0000;
    filter.FilterMaskIdLow = 0x0000;

    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;

    filter.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_CAN_ActivateNotification(
        &hcan1,
        CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        return HAL_ERROR;
    }
    return HAL_OK;
}


void HAL_CAN_RxFifo0MsgPendingCallback(
    CAN_HandleTypeDef* hcan) {
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if (hcan->Instance != CAN1) {
        return ;
    }
    if (HAL_CAN_GetRxMessage(
        &hcan1,
        CAN_RX_FIFO0,
        &rx_header,
        rx_data)==HAL_OK) {
        can_rx_count++;
        can_rx_monitor.ide = rx_header.IDE;
        can_rx_monitor.rtr = rx_header.RTR;

        can_rx_monitor.id =
            (rx_header.IDE == CAN_ID_STD)
            ? rx_header.StdId
            : rx_header.ExtId;

        can_rx_monitor.dlc = rx_header.DLC;

        memcpy(can_rx_monitor.data, rx_data, 8);

        can_rx_monitor.rx_count++;
    }
}

void BSP_CAN_GetRxMonitor(CAN_RxMonitor_t *snapshot)
{
    taskENTER_CRITICAL();

    *snapshot = can_rx_monitor;

    taskEXIT_CRITICAL();
}

HAL_StatusTypeDef BSP_CAN_Send(
    uint16_t std_id,
    const uint8_t *data,
    uint8_t len)
{
    CAN_TxHeaderTypeDef tx_header = {0};
    uint32_t tx_mailbox;
    uint8_t tx_data[8] = {0};

    if (std_id > 0x7FF || len > 8 || data == NULL)
    {
        return HAL_ERROR;
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0)
    {
        return HAL_BUSY;
    }

    tx_header.StdId = std_id;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = len;
    tx_header.TransmitGlobalTime = DISABLE;

    memcpy(tx_data, data, len);

    return HAL_CAN_AddTxMessage(
        &hcan1,
        &tx_header,
        tx_data,
        &tx_mailbox
    );
}