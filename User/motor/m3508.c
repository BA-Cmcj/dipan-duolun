/**
 * m3508.c — 单颗 M3508+C620 速度环
 *
 * 每 1ms：run 0->1 / 1->0 时清 PID；反馈超时输出 0；换向/过冲清积分；
 * 误差 -> PI -> 电流指令（限幅在 PID 里）。
 */
#include "m3508.h"

/** 反馈是否在超时时间内（上电没收到过帧不算在线） */
static bool is_online(const M3508_t *motor)
{
    return (motor->has_rx_frame != 0U) &&
           ((motor->tick - motor->last_rx_tick) <= (uint32_t)M3508_RX_TIMEOUT_MS);
}

/** 初始化：填 PID 参数，状态清零 */
void M3508_Init(M3508_t *motor, const M3508_Config_t *config)
{
    PID_Init(&motor->speed_pid, config->kp, config->ki, config->kd,
             (float)config->out_limit, config->i_band);

    motor->running         = false;
    motor->last_target_rpm = 0;

    motor->tick         = 0U;
    motor->has_rx_frame = 0U;
    motor->last_rx_tick = 0U;
    motor->rpm          = 0;
}

/** 1ms 速度环：run 跳变清 PID、换向清积分，返回本拍电流指令（离线输出 0） */
int16_t M3508_Task1ms(M3508_t *motor, uint8_t run, int16_t target_rpm)
{
    float    error;
    float    absolute_error;
    uint8_t  run_now = (run != 0U) ? 1U : 0U;

    motor->tick++;

    /* run 变化的那一拍清 PID：起转、停机都从零开始，不带着旧积分走 */
    if (run_now != (uint8_t)motor->running)
    {
        motor->running         = (run_now != 0U);
        motor->last_target_rpm = 0;
        PID_Reset(&motor->speed_pid);
    }

    if ((!motor->running) || (!is_online(motor)))
    {
        PID_Reset(&motor->speed_pid);
        return 0;
    }

    /* 换向清积分，避免旧积分顶着往反方向冲 */
    if (((target_rpm > 0) && (motor->last_target_rpm < 0)) ||
        ((target_rpm < 0) && (motor->last_target_rpm > 0)))
    {
        PID_Reset(&motor->speed_pid);
    }

    motor->last_target_rpm = target_rpm;

    /* 已过冲/目标下调：积分与误差反号时清积分，交给 P 往下拉 */
    error          = (float)target_rpm - (float)motor->rpm;
    absolute_error = (error < 0.0f) ? -error : error;

    if ((absolute_error > M3508_SPEED_I_CLEAR_RPM) &&
        ((error * motor->speed_pid.integral) < 0.0f))
    {
        PID_Reset(&motor->speed_pid);
    }

    return (int16_t)PID_Calc(&motor->speed_pid, error, (float)motor->rpm, M3508_CTRL_DT_S);
}

/** 收一帧 C620 反馈：取 data[2..3] 转速，刷新在线时间戳 */
void M3508_OnFeedback(M3508_t *motor, const uint8_t *data)
{
    motor->rpm = (int16_t)(((uint16_t)data[2] << 8) | (uint16_t)data[3]);

    motor->has_rx_frame = 1U;
    motor->last_rx_tick = motor->tick;
}
