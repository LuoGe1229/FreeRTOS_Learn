//
// Created by ASUS on 2026/12/10.
//

#ifndef FREERTOS_LEARN_BSP_CAN_H
#define FREERTOS_LEARN_BSP_CAN_H

#include "can.h"
typedef struct {
    uint32_t rx_count;

    uint32_t id;
    uint32_t ide;
    uint32_t rtr;

    uint8_t dlc;
    uint8_t data[8];
}CAN_RxMonitor_t;

HAL_StatusTypeDef BSP_CAN_Send(
    uint16_t std_id,
    const uint8_t *data,
    uint8_t len
);
HAL_StatusTypeDef BSP_CAN_Init(void);
void BSP_CAN_GetRxMonitor(CAN_RxMonitor_t *snapshot);


#endif //FREERTOS_LEARN_BSP_CAN_H