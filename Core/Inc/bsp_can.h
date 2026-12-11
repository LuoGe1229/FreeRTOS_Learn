//
// Created by ASUS on 2026/12/10.
//

#ifndef FREERTOS_LEARN_BSP_CAN_H
#define FREERTOS_LEARN_BSP_CAN_H

#include "can.h"
typedef struct
{
    int32_t speed_raw;
    int32_t current_raw;

    uint32_t speed_tick;
    uint32_t current_tick;
    uint32_t status_tick;

    uint32_t speed_count;
    uint32_t current_count;

    uint8_t speed_valid;
    uint8_t current_valid;
    uint8_t status_valid;

    uint8_t temperature;
    uint8_t mode;
    uint8_t fault;
    uint8_t fault_latched;

} CAN_MotorFeedback_t;
typedef struct {
    uint32_t rx_count;

    uint32_t id;
    uint32_t ide;
    uint32_t rtr;

    uint8_t dlc;
    uint8_t data[8];

    uint32_t rx_tick;
}CAN_RxMonitor_t;

HAL_StatusTypeDef BSP_CAN_Send(
    uint16_t std_id,
    const uint8_t *data,
    uint8_t len
);

HAL_StatusTypeDef BSP_CAN_Init(void);
void BSP_CAN_GetRxMonitor(CAN_RxMonitor_t *snapshot);
void BSP_CAN_GetMotorFeedback(
    CAN_MotorFeedback_t *feedback);


#endif //FREERTOS_LEARN_BSP_CAN_H