//
// Created by ASUS on 2026/12/11.
//

#ifndef FREERTOS_LEARN_MOTOR_CONTORL_H
#define FREERTOS_LEARN_MOTOR_CONTORL_H
#include <stdint.h>

typedef enum
{
    MOTOR_CTRL_IDLE = 0,
    MOTOR_CTRL_RUN,
    MOTOR_CTRL_FAULT

} MotorCtrlState_t;


typedef enum
{
    MOTOR_CTRL_ERR_NONE = 0,
    MOTOR_CTRL_ERR_SPEED_TIMEOUT,
    MOTOR_CTRL_ERR_CURRENT_TIMEOUT,
    MOTOR_CTRL_ERR_STATUS_TIMEOUT,
    MOTOR_CTRL_ERR_OVERSPEED,
    MOTOR_CTRL_ERR_OVERCURRENT,
    MOTOR_CTRL_ERR_DRIVER,
    MOTOR_CTRL_ERR_CAN_TX,
    MOTOR_CTRL_ERR_INVALID_DATA

} MotorCtrlError_t;

typedef struct
{
    float max_target_rpm;
    float max_feedback_rpm;

    float max_current_A;
    float trip_current_A;

    uint32_t speed_timeout_ms;
    uint32_t current_timeout_ms;
    uint32_t status_timeout_ms;

} MotorCtrlConfig_t;

#endif //FREERTOS_LEARN_MOTOR_CONTORL_H