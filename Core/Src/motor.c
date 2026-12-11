//
// Created by ASUS on 2026/12/10.
//
#include "motor.h"
#include <math.h>
#include <stdint.h>

HAL_StatusTypeDef Motor_RequestSpeed(Motor_t *motor)
{
    if (motor == NULL)
    {
        return HAL_ERROR;
    }

    uint8_t cmd = 0xA2;

    return BSP_CAN_Send(
        0x100U + motor->id,
        &cmd,
        1
    );
}





uint8_t Motor_IsOnline(
    const Motor_t *motor,
    uint32_t timeout_ms)
{
    if (motor == NULL || motor->valid == 0)
    {
        return 0;
    }

    uint32_t now = HAL_GetTick();

    if ((uint32_t)(now - motor->last_rx_tick)
        > timeout_ms)
    {
        return 0;
    }

    return 1;
}

static void Motor_WriteInt32LE(
    uint8_t *data,
    int32_t value)
{
    uint32_t raw = (uint32_t)value;

    data[0] = (uint8_t)(raw);
    data[1] = (uint8_t)(raw >> 8);
    data[2] = (uint8_t)(raw >> 16);
    data[3] = (uint8_t)(raw >> 24);
}

HAL_StatusTypeDef Motor_SetSpeed(
    const Motor_t *motor,
    float target_rpm)
{
    if (motor == NULL ||
        motor->id == 0 ||
        motor->id == 0xFF)
    {
        return HAL_ERROR;
    }

    // 实验软件限幅，并非电机额定参数
    const float speed_limit = 15.0f;

    if (!isfinite(target_rpm) ||
        target_rpm > speed_limit ||
        target_rpm < -speed_limit)
    {
        return HAL_ERROR;
    }

    uint8_t data[5];

    int32_t speed_raw =
        (int32_t)(target_rpm * 100.0f);

    data[0] = 0xC1;

    Motor_WriteInt32LE(
        &data[1],
        speed_raw
    );

    return BSP_CAN_Send(
        0x100U | motor->id,
        data,
        5
    );
}



static HAL_StatusTypeDef Motor_SendCommand(
    const Motor_t *motor,
    const uint8_t *data,
    uint8_t len)
{
    if (motor == NULL ||
        data == NULL ||
        len == 0 ||
        len > 8)
    {
        return HAL_ERROR;
    }

    if (motor->id == 0 ||
        motor->id == 0xFF)
    {
        return HAL_ERROR;
    }

    return BSP_CAN_Send(
        0x100U | motor->id,
        data,
        len
    );
}

static void Motor_WriteUInt32LE(
    uint8_t *data,
    uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static uint32_t Motor_ReadUInt32LE(
    const uint8_t *data)
{
    return
          (uint32_t)data[0]
        | ((uint32_t)data[1] << 8)
        | ((uint32_t)data[2] << 16)
        | ((uint32_t)data[3] << 24);
}

static int32_t Motor_ReadInt32LE(
    const uint8_t *data)
{
    return (int32_t)Motor_ReadUInt32LE(data);
}


static HAL_StatusTypeDef Motor_WriteU32Param(
    const Motor_t *motor,
    uint8_t cmd,
    uint32_t value)
{
    uint8_t data[5];

    data[0] = cmd;

    Motor_WriteUInt32LE(&data[1], value);

    return Motor_SendCommand(motor, data, 5);
}

HAL_StatusTypeDef Motor_SetCurrentLimit(
    const Motor_t *motor,
    uint32_t current_mA)
{
    if (current_mA == 0)
    {
        return HAL_ERROR;
    }

    return Motor_WriteU32Param(
        motor,
        0xB3,
        current_mA
    );
}

HAL_StatusTypeDef Motor_SetAcceleration(
    const Motor_t *motor,
    uint32_t acc_raw)
{
    if (acc_raw == 0)
    {
        return HAL_ERROR;
    }

    return Motor_WriteU32Param(
        motor,
        0xB5,
        acc_raw
    );
}

HAL_StatusTypeDef Motor_SetPositionSpeedLimit(
    const Motor_t *motor,
    uint32_t speed_raw)
{
    if (speed_raw == 0)
    {
        return HAL_ERROR;
    }

    return Motor_WriteU32Param(
        motor,
        0xB2,
        speed_raw
    );
}

HAL_StatusTypeDef Motor_SetCurrentSlope(
    const Motor_t *motor,
    uint32_t slope_mA_s)
{
    if (slope_mA_s == 0)
    {
        return HAL_ERROR;
    }

    return Motor_WriteU32Param(
        motor,
        0xB4,
        slope_mA_s
    );
}

HAL_StatusTypeDef Motor_SetTimeout(
    const Motor_t *motor,
    uint16_t timeout_ms,
    uint8_t action)
{
    if (timeout_ms == 0 ||
        (action & 0xFCU) != 0)
    {
        return HAL_ERROR;
    }

    uint8_t data[5];

    data[0] = 0xCD;
    data[1] = 0x01;

    data[2] = (uint8_t)timeout_ms;
    data[3] = (uint8_t)(timeout_ms >> 8);

    data[4] = action;

    return Motor_SendCommand(motor, data, 5);
}

HAL_StatusTypeDef Motor_GetStatus(
    const Motor_t *motor)
{
    uint8_t cmd = 0xAE;

    return Motor_SendCommand(
        motor,
        &cmd,
        1
    );
}

static uint16_t Motor_ReadUInt16LE(
    const uint8_t *data)
{
    return (uint16_t)(
          (uint16_t)data[0]
        | ((uint16_t)data[1] << 8)
    );
}

static void Motor_ParseStatus(
    Motor_t *motor,
    const CAN_RxMonitor_t *frame)
{
    if (frame->dlc != 8)
    {
        return;
    }

    motor->bus_voltage =
        Motor_ReadUInt16LE(&frame->data[1])
        * 0.01f;

    motor->bus_current =
        Motor_ReadUInt16LE(&frame->data[3])
        * 0.01f;

    motor->temperature = frame->data[5];

    motor->mode =
        (MotorMode_t)frame->data[6];

    motor->fault = frame->data[7];

    motor->status_rx_tick = frame->rx_tick;
    motor->status_valid = 1;
}

void Motor_ParseFeedback(
    Motor_t *motor,
    const CAN_RxMonitor_t *frame)
{
    if (motor == NULL || frame == NULL)
        return;

    if (frame->rx_count ==
        motor->last_frame_count)
        return;

    if (frame->ide != CAN_ID_STD)
        return;

    if (frame->rtr != CAN_RTR_DATA)
        return;

    if (frame->id != motor->id)
        return;

    if (frame->dlc == 0 || frame->dlc > 8)
        return;

    motor->last_frame_count =
        frame->rx_count;

    switch (frame->data[0])
    {
        case 0xA2:
        case 0xC1:

            if (frame->dlc != 5)
                break;

            motor->speed_raw =
                Motor_ReadInt32LE(
                    &frame->data[1]);

            motor->speed_rpm =
                motor->speed_raw * 0.01f;

            motor->last_rx_tick =
                frame->rx_tick;

            motor->rx_count++;
            motor->valid = 1;

            break;

        case 0xAE:
        case 0xCF:

            Motor_ParseStatus(motor, frame);

            break;

        default:
            break;
    }
}

uint8_t Motor_IsStatusFresh(
    const Motor_t *motor,
    uint32_t timeout_ms)
{
    if (motor == NULL ||
        motor->status_valid == 0)
    {
        return 0;
    }

    return (uint32_t)(
        HAL_GetTick() -
        motor->status_rx_tick
    ) <= timeout_ms;
}

uint8_t Motor_HasFault(
    const Motor_t *motor)
{
    if (motor == NULL ||
        motor->status_valid == 0)
    {
        return 1;
    }

    return motor->fault != 0;
}

uint8_t Motor_CanRun(
    const Motor_t *motor,
    uint32_t speed_timeout_ms,
    uint32_t status_timeout_ms)
{
    if (!Motor_IsOnline(
            motor, speed_timeout_ms))
    {
        return 0;
    }

    if (!Motor_IsStatusFresh(
            motor, status_timeout_ms))
    {
        return 0;
    }

    if (Motor_HasFault(motor))
    {
        return 0;
    }

    return 1;
}

HAL_StatusTypeDef Motor_Disable(
    const Motor_t *motor)
{
    uint8_t cmd = 0xCF;

    return Motor_SendCommand(
        motor,
        &cmd,
        1
    );
}

HAL_StatusTypeDef Motor_ClearFault(
    const Motor_t *motor)
{
    uint8_t cmd = 0xAF;

    return Motor_SendCommand(
        motor,
        &cmd,
        1
    );
}

HAL_StatusTypeDef Motor_ReadParameter(
    const Motor_t *motor,
    uint8_t cmd)
{
    switch (cmd)
    {
        case 0xB2:
        case 0xB3:
        case 0xB4:
        case 0xB5:
        case 0xB8:
        case 0xB9:
        case 0xCD:

            return Motor_SendCommand(
                motor, &cmd, 1);

        default:
            return HAL_ERROR;
    }
}



HAL_StatusTypeDef Motor_SetCurrent(
    const Motor_t *motor,
    float current_A,
    float max_current_A)
{
    if (motor == NULL)
    {
        return HAL_ERROR;
    }

    if (!isfinite(current_A) ||
        !isfinite(max_current_A))
    {
        return HAL_ERROR;
    }

    if (max_current_A <= 0.0f ||
        max_current_A > 1000.0f)
    {
        return HAL_ERROR;
    }

    if (current_A > max_current_A)
    {
        current_A = max_current_A;
    }
    else if (current_A < -max_current_A)
    {
        current_A = -max_current_A;
    }

    int32_t current_raw =
        (int32_t)(current_A * 1000.0f);

    uint8_t data[5];

    data[0] = 0xC0;

    Motor_WriteUInt32LE(
        &data[1],
        (uint32_t)current_raw);

    return Motor_SendCommand(
        motor, data, 5);
}

HAL_StatusTypeDef Motor_RequestCurrent(
    const Motor_t *motor)
{
    uint8_t cmd = 0xA1;

    return Motor_SendCommand(
        motor, &cmd, 1);
}