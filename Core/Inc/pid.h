
#ifndef PID_H
#define PID_H

#include <stdint.h>

/* 抗积分饱和模式 */
typedef enum
{
    PID_AW_NONE = 0,
    PID_AW_CLAMP,
    PID_AW_BACK_CALC

} PID_AWMode_t;


typedef struct
{
    /* 基础参数 */
    float kp;
    float ki;
    float kd;
    float dt;

    /* 限幅参数 */
    float max_out;
    float max_i_out;

    /* 进阶参数 */
    float i_sep;
    float kaw;
    float d_cutoff_hz;

    PID_AWMode_t aw_mode;
    uint8_t d_on_measurement;

    /* 输入及历史状态 */
    float target;
    float feedback;

    float error;
    float last_error;
    float last_feedback;

    /* 各项输出 */
    float p_out;
    float i_out;
    float d_out;
    float ff_out;

    /* 总输出 */
    float raw_output;
    float output;

    /* 状态标志 */
    uint8_t configured;
    uint8_t initialized;
    uint8_t saturated;
    uint8_t calc_error;

} PID_t;


uint8_t PID_Init(
    PID_t *pid,
    float kp,
    float ki,
    float kd,
    float dt,
    float max_out,
    float max_i_out);


uint8_t PID_ConfigAdvanced(
    PID_t *pid,
    PID_AWMode_t aw_mode,
    float kaw,
    float i_sep,
    float d_cutoff_hz,
    uint8_t d_on_measurement);


uint8_t PID_SetGains(
    PID_t *pid,
    float kp,
    float ki,
    float kd);


float PID_Calculate(
    PID_t *pid,
    float target,
    float feedback);


float PID_CalculateEx(
    PID_t *pid,
    float target,
    float feedback,
    float feedforward);


void PID_Reset(PID_t *pid);

#endif
