//
// Created by ASUS on 2026/12/10.
//

#ifndef FREERTOS_LEARN_MOTOR_H
#define FREERTOS_LEARN_MOTOR_H
#define MOTOR_FAULT_VOLTAGE   (1U << 0)
#define MOTOR_FAULT_CURRENT   (1U << 1)
#define MOTOR_FAULT_TEMP      (1U << 2)
#define MOTOR_FAULT_ENCODER   (1U << 3)
#define MOTOR_FAULT_COMM      (1U << 5)
#define MOTOR_FAULT_HARDWARE  (1U << 6)
#define MOTOR_FAULT_SOFTWARE  (1U << 7)
#include "bsp_can.h"
typedef enum
{
    MOTOR_MODE_DISABLED = 0,
    MOTOR_MODE_VOLTAGE  = 1,
    MOTOR_MODE_CURRENT  = 2,
    MOTOR_MODE_SPEED    = 3,
    MOTOR_MODE_POSITION = 4

} MotorMode_t;
typedef struct
{
    uint8_t id;

    // 速度反馈
    int32_t speed_raw;
    float speed_rpm;

    uint32_t last_rx_tick;
    uint32_t last_frame_count;
    uint32_t rx_count;

    uint8_t valid;

    // 状态反馈
    float bus_voltage;
    float bus_current;

    uint8_t temperature;
    MotorMode_t mode;
    uint8_t fault;

    uint32_t status_rx_tick;
    uint8_t status_valid;

} Motor_t;


HAL_StatusTypeDef Motor_SetCurrentLimit(
    const Motor_t *motor,
    uint32_t current_mA);

HAL_StatusTypeDef Motor_SetAcceleration(
    const Motor_t *motor,
    uint32_t acc_raw);

HAL_StatusTypeDef Motor_SetPositionSpeedLimit(
    const Motor_t *motor,
    uint32_t speed_raw);

HAL_StatusTypeDef Motor_SetCurrentSlope(
    const Motor_t *motor,
    uint32_t slope_mA_s);

HAL_StatusTypeDef Motor_SetTimeout(
    const Motor_t *motor,
    uint16_t timeout_ms,
    uint8_t action);

HAL_StatusTypeDef Motor_GetStatus(
    const Motor_t *motor);

HAL_StatusTypeDef Motor_Disable(
    const Motor_t *motor);

HAL_StatusTypeDef Motor_ClearFault(
    const Motor_t *motor);

uint8_t Motor_IsStatusFresh(
    const Motor_t *motor,
    uint32_t timeout_ms);

uint8_t Motor_HasFault(
    const Motor_t *motor);

uint8_t Motor_CanRun(
    const Motor_t *motor,
    uint32_t speed_timeout_ms,
    uint32_t status_timeout_ms);

HAL_StatusTypeDef Motor_ReadParameter(
    const Motor_t *motor,
    uint8_t cmd);

HAL_StatusTypeDef Motor_RequestSpeed(Motor_t *motor);

void Motor_ParseFeedback(
    Motor_t *motor,
    const CAN_RxMonitor_t *frame);

uint8_t Motor_IsOnline(
    const Motor_t *motor,
    uint32_t timeout_ms);

HAL_StatusTypeDef Motor_SetCurrent(
    const Motor_t *motor,
    float current_A,
    float max_current_A);

HAL_StatusTypeDef Motor_RequestCurrent(
    const Motor_t *motor);

#endif //FREERTOS_LEARN_MOTOR_H