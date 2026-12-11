//
// Created by ASUS on 2026/12/11.
#include "motor_control.h"
#include "bsp_can.h"
#include <math.h>

MotorCtrlError_t MotorCtrl_CheckFeedback(
    const CAN_MotorFeedback_t *fb,
    const MotorCtrlConfig_t *cfg,
    uint32_t now)
{
    if (fb == NULL || cfg == NULL)
    {
        return MOTOR_CTRL_ERR_INVALID_DATA;
    }

    if (!isfinite(cfg->max_feedback_rpm) ||
        !isfinite(cfg->trip_current_A) ||
        cfg->max_feedback_rpm <= 0.0f ||
        cfg->trip_current_A <= 0.0f)
    {
        return MOTOR_CTRL_ERR_INVALID_DATA;
    }

    if (fb->fault != 0 ||
        fb->fault_latched != 0)
    {
        return MOTOR_CTRL_ERR_DRIVER;
    }

    if (!fb->speed_valid ||
        now - fb->speed_tick >
            cfg->speed_timeout_ms)
    {
        return MOTOR_CTRL_ERR_SPEED_TIMEOUT;
    }

    if (!fb->current_valid ||
        now - fb->current_tick >
            cfg->current_timeout_ms)
    {
        return MOTOR_CTRL_ERR_CURRENT_TIMEOUT;
    }

    if (!fb->status_valid ||
        now - fb->status_tick >
            cfg->status_timeout_ms)
    {
        return MOTOR_CTRL_ERR_STATUS_TIMEOUT;
    }

    float speed =
        fb->speed_raw * 0.01f;

    float current =
        fb->current_raw * 0.001f;

    if (fabsf(speed) >
        cfg->max_feedback_rpm)
    {
        return MOTOR_CTRL_ERR_OVERSPEED;
    }

    if (fabsf(current) >
        cfg->trip_current_A)
    {
        return MOTOR_CTRL_ERR_OVERCURRENT;
    }

    return MOTOR_CTRL_ERR_NONE;
}

