
#include "pid.h"
#include <stddef.h>
#include <math.h>


static float PID_Limit(
    float value,
    float limit)
{
    if (value > limit)
        return limit;

    if (value < -limit)
        return -limit;

    return value;
}


/* 初始化控制器 */
uint8_t PID_Init(
    PID_t *pid,
    float kp,
    float ki,
    float kd,
    float dt,
    float max_out,
    float max_i_out)
{
    if (pid == NULL)
        return 0;

    *pid = (PID_t){0};

    if (!isfinite(kp) ||
        !isfinite(ki) ||
        !isfinite(kd) ||
        !isfinite(dt) ||
        !isfinite(max_out) ||
        !isfinite(max_i_out))
    {
        return 0;
    }

    if (kp < 0.0f ||
        ki < 0.0f ||
        kd < 0.0f ||
        dt <= 0.0f ||
        max_out <= 0.0f ||
        max_i_out < 0.0f ||
        max_i_out > max_out)
    {
        return 0;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->dt = dt;
    pid->max_out = max_out;
    pid->max_i_out = max_i_out;

    /* 默认进阶配置 */
    pid->aw_mode = PID_AW_CLAMP;
    pid->d_on_measurement = 1;

    pid->configured = 1;

    return 1;
}


/* 配置进阶功能 */
uint8_t PID_ConfigAdvanced(
    PID_t *pid,
    PID_AWMode_t aw_mode,
    float kaw,
    float i_sep,
    float d_cutoff_hz,
    uint8_t d_on_measurement)
{
    if (pid == NULL ||
        !pid->configured)
    {
        return 0;
    }

    if (aw_mode != PID_AW_NONE &&
        aw_mode != PID_AW_CLAMP &&
        aw_mode != PID_AW_BACK_CALC)
    {
        return 0;
    }

    if (!isfinite(kaw) ||
        !isfinite(i_sep) ||
        !isfinite(d_cutoff_hz))
    {
        return 0;
    }

    if (kaw < 0.0f ||
        i_sep < 0.0f ||
        d_cutoff_hz < 0.0f ||
        d_on_measurement > 1)
    {
        return 0;
    }

    /* 截止频率必须低于奈奎斯特频率 */
    if (d_cutoff_hz > 0.0f &&
        d_cutoff_hz >= 0.5f / pid->dt)
    {
        return 0;
    }

    /* 保守限制反计算修正步长 */
    if (aw_mode == PID_AW_BACK_CALC &&
        (kaw <= 0.0f ||
         kaw * pid->dt > 1.0f))
    {
        return 0;
    }

    pid->aw_mode = aw_mode;
    pid->kaw = kaw;
    pid->i_sep = i_sep;
    pid->d_cutoff_hz = d_cutoff_hz;

    pid->d_on_measurement =
        d_on_measurement;

    PID_Reset(pid);

    return 1;
}


/* 在线修改控制参数 */
uint8_t PID_SetGains(
    PID_t *pid,
    float kp,
    float ki,
    float kd)
{
    if (pid == NULL ||
        !pid->configured)
    {
        return 0;
    }

    if (!isfinite(kp) ||
        !isfinite(ki) ||
        !isfinite(kd) ||
        kp < 0.0f ||
        ki < 0.0f ||
        kd < 0.0f)
    {
        return 0;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    /* 关闭积分时清除历史积分 */
    if (ki == 0.0f)
        pid->i_out = 0.0f;

    /* 关闭微分时清除滤波状态 */
    if (kd == 0.0f)
        pid->d_out = 0.0f;

    return 1;
}


/* 基础计算接口 */
float PID_Calculate(
    PID_t *pid,
    float target,
    float feedback)
{
    return PID_CalculateEx(
        pid,
        target,
        feedback,
        0.0f);
}


/* 完整计算接口 */
float PID_CalculateEx(
    PID_t *pid,
    float target,
    float feedback,
    float feedforward)
{
    if (pid == NULL)
        return 0.0f;

    if (!pid->configured ||
        !isfinite(target) ||
        !isfinite(feedback) ||
        !isfinite(feedforward))
    {
        PID_Reset(pid);
        pid->calc_error = 1;

        return 0.0f;
    }

    pid->calc_error = 0;

    /* 1. 更新输入 */
    pid->target = target;
    pid->feedback = feedback;
    pid->ff_out = feedforward;

    pid->error = target - feedback;

    /* 2. 比例项 */
    pid->p_out =
        pid->kp * pid->error;

    /* 3. 微分项 */
    float d_raw = 0.0f;

    if (pid->initialized &&
        pid->kd != 0.0f)
    {
        if (pid->d_on_measurement)
        {
            d_raw = -pid->kd *
                (feedback -
                 pid->last_feedback)
                / pid->dt;
        }
        else
        {
            d_raw = pid->kd *
                (pid->error -
                 pid->last_error)
                / pid->dt;
        }
    }

    /* 4. 微分低通滤波 */
    if (pid->kd == 0.0f)
    {
        pid->d_out = 0.0f;
    }
    else if (pid->d_cutoff_hz > 0.0f)
    {
        float tau = 1.0f /
            (6.2831853f *
             pid->d_cutoff_hz);

        float alpha =
            pid->dt / (tau + pid->dt);

        pid->d_out += alpha *
            (d_raw - pid->d_out);
    }
    else
    {
        pid->d_out = d_raw;
    }

    /* 5. 积分分离 */
    float delta_i = 0.0f;

    if (pid->i_sep == 0.0f ||
        fabsf(pid->error) <= pid->i_sep)
    {
        delta_i =
            pid->ki *
            pid->error *
            pid->dt;
    }

    float base_output =
        pid->p_out +
        pid->d_out +
        pid->ff_out;

    if (!isfinite(pid->error) ||
        !isfinite(base_output) ||
        !isfinite(delta_i))
    {
        goto calculation_error;
    }

    /* 6. 抗积分饱和 */
    if (pid->ki == 0.0f)
    {
        pid->i_out = 0.0f;
    }
    else
    {
        switch (pid->aw_mode)
        {
            case PID_AW_CLAMP:
            {
                float i_candidate =
                    PID_Limit(
                        pid->i_out + delta_i,
                        pid->max_i_out);

                float raw =
                    base_output + i_candidate;

                if (!isfinite(raw))
                    goto calculation_error;

                if (!(
                    (raw > pid->max_out &&
                     i_candidate > pid->i_out)
                    ||
                    (raw < -pid->max_out &&
                     i_candidate < pid->i_out)))
                {
                    pid->i_out = i_candidate;
                }

                break;
            }

            case PID_AW_BACK_CALC:
            {
                float raw =
                    base_output + pid->i_out;

                if (!isfinite(raw))
                    goto calculation_error;

                float sat = PID_Limit(
                    raw, pid->max_out);

                pid->i_out +=
                    delta_i +
                    pid->kaw *
                    (sat - raw) *
                    pid->dt;

                break;
            }

            case PID_AW_NONE:
            {
                pid->i_out += delta_i;
                break;
            }

            default:
                goto calculation_error;
        }
    }

    if (!isfinite(pid->i_out))
        goto calculation_error;

    /* 7. 积分限幅 */
    pid->i_out = PID_Limit(
        pid->i_out,
        pid->max_i_out);

    /* 8. 计算总输出 */
    pid->raw_output =
        base_output + pid->i_out;

    if (!isfinite(pid->raw_output))
        goto calculation_error;

    /* 9. 总输出限幅 */
    pid->output = PID_Limit(
        pid->raw_output,
        pid->max_out);

    pid->saturated =
        (pid->raw_output > pid->max_out ||
         pid->raw_output < -pid->max_out);

    /* 10. 保存历史状态 */
    pid->last_error = pid->error;
    pid->last_feedback = feedback;

    pid->initialized = 1;

    return pid->output;


calculation_error:

    PID_Reset(pid);
    pid->calc_error = 1;

    return 0.0f;
}


/* 清除运行状态，保留配置参数 */
void PID_Reset(PID_t *pid)
{
    if (pid == NULL)
        return;

    pid->target = 0.0f;
    pid->feedback = 0.0f;

    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->last_feedback = 0.0f;

    pid->p_out = 0.0f;
    pid->i_out = 0.0f;
    pid->d_out = 0.0f;
    pid->ff_out = 0.0f;

    pid->raw_output = 0.0f;
    pid->output = 0.0f;

    pid->initialized = 0;
    pid->saturated = 0;
    pid->calc_error = 0;
}

float ApplyDeadband(
    float value,
    float deadband)
{
    if (fabsf(value) <= deadband)
        return 0.0f;

    return value;
}