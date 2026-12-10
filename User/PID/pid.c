/**
 * pid.c — 位置式 PID：P + I（积分分离/抗饱和）+ D（作用在测量值上）
 */
#include "pid.h"

#define PID_EPSILON     1e-6f

/** 初始化参数并清状态；积分上限按"最多贡献一个满输出"折算 */
void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float output_max, float integral_band)
{
    pid->kp            = kp;
    pid->ki            = ki;
    pid->kd            = kd;
    pid->integral_band = integral_band;
    pid->output_max    = output_max;

    /* 积分最多贡献一个满输出，再多没有意义 */
    pid->integral_max = (ki > PID_EPSILON) ? (output_max / ki) : 0.0f;

    PID_Reset(pid);
}

/** 清积分和微分基准（换模式、停机、重新开始时调用） */
void PID_Reset(PID_t *pid)
{
    pid->integral             = 0.0f;
    pid->previous_measurement = 0.0f;
    pid->has_previous         = 0U;
}

/** 算一拍：P + 积分分离的 I + 测量值微分的 D，返回限幅后的输出 */
float PID_Calc(PID_t *pid, float error, float measurement, float dt_seconds)
{
    float proportional;
    float derivative = 0.0f;
    float output;
    uint8_t can_integrate = 1U;

    /* P */
    proportional = pid->kp * error;

    /* D：作用在测量值上。复位后第一拍只记基准，避免假冲击 */
    if (pid->has_previous == 0U)
    {
        pid->previous_measurement = measurement;
        pid->has_previous         = 1U;
    }
    else if (dt_seconds > 0.0f)
    {
        derivative = -pid->kd * (measurement - pid->previous_measurement) / dt_seconds;
    }
    pid->previous_measurement = measurement;

    /* I：先决定这一拍能不能积分
     *   |误差| > integral_band 时：
     *     积分与误差同号 -> 不攒（防饱和）；
     *     积分与误差反号 -> 已过冲/目标大幅下调，直接清零，让 P 全力拉回。 */
    if ((pid->integral_band > 0.0f) &&
        ((error > pid->integral_band) || (error < -pid->integral_band)))
    {
        if ((error * pid->integral) >= 0.0f)
        {
            can_integrate = 0U;
        }
        else
        {
            pid->integral = 0.0f;
            can_integrate = 0U;
        }
    }

    output = proportional + (pid->ki * pid->integral) + derivative;

    /* 输出已顶到限幅、误差还在同方向推：不能再积 */
    if (can_integrate != 0U)
    {
        if (((output >= pid->output_max) && (error > 0.0f)) ||
            ((output <= -pid->output_max) && (error < 0.0f)))
        {
            can_integrate = 0U;
        }
    }

    if (can_integrate != 0U)
    {
        pid->integral += error * dt_seconds;

        if (pid->integral > pid->integral_max)       { pid->integral = pid->integral_max; }
        else if (pid->integral < -pid->integral_max) { pid->integral = -pid->integral_max; }

        output = proportional + (pid->ki * pid->integral) + derivative;
    }

    /* 输出限幅 */
    if (output > pid->output_max)       { output = pid->output_max; }
    else if (output < -pid->output_max) { output = -pid->output_max; }

    return output;
}
