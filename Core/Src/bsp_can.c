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
static CAN_MotorFeedback_t motor1_feedback;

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


static int32_t CAN_ReadInt32LE(
    const uint8_t *data)
{
    uint32_t value =
          (uint32_t)data[0]
        | ((uint32_t)data[1] << 8)
        | ((uint32_t)data[2] << 16)
        | ((uint32_t)data[3] << 24);

    return (int32_t)value;
}

void HAL_CAN_RxFifo0MsgPendingCallback(
    CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    if (hcan != &hcan1)
    {
        return;
    }

    if (HAL_CAN_GetRxMessage(
            hcan,
            CAN_RX_FIFO0,
            &header,
            data) != HAL_OK)
    {
        return;
    }

    if (header.IDE != CAN_ID_STD ||
        header.RTR != CAN_RTR_DATA ||
        header.StdId != 0x001 ||
        header.DLC == 0 ||
        header.DLC > 8)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    switch (data[0])
    {
        case 0xA2:
        case 0xC1:
        {
            if (header.DLC != 5)
                break;

            motor1_feedback.speed_raw =
                CAN_ReadInt32LE(&data[1]);

            motor1_feedback.speed_tick = now;
            motor1_feedback.speed_valid = 1;
            motor1_feedback.speed_count++;

            break;
        }

        case 0xA1:
        case 0xC0:
        {
            if (header.DLC != 5)
                break;

            motor1_feedback.current_raw =
                CAN_ReadInt32LE(&data[1]);

            motor1_feedback.current_tick = now;
            motor1_feedback.current_valid = 1;
            motor1_feedback.current_count++;

            break;
        }

        case 0xAE:
        case 0xCF:
        {
            if (header.DLC != 8)
                break;

            motor1_feedback.temperature = data[5];
            motor1_feedback.mode = data[6];
            motor1_feedback.fault = data[7];

            if (data[7] != 0)
            {
                motor1_feedback.fault_latched |=
                    data[7];
            }

            motor1_feedback.status_tick = now;
            motor1_feedback.status_valid = 1;

            break;
        }

        default:
            break;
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

void BSP_CAN_GetMotorFeedback(
    CAN_MotorFeedback_t *feedback)
{
    if (feedback == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();

    *feedback = motor1_feedback;

    taskEXIT_CRITICAL();
}