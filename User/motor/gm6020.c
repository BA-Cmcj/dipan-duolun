/**
 * gm6020.c — 单颗 GM6020 转向电机：角度环 + 速度环
 *
 * 每 1ms：
 *   run 0->1 / 1->0 时清 PID；反馈超时输出 0；
 *   目标角度（编码器计数）- 实测多圈角度 -> 角度 PI -> 目标 rpm
 *   -> 速度 PI + 前馈 -> 电压指令（限幅）。
 *
 * 角度基准：6020 反馈的绝对单圈角（上电就读到电机真实机械角，同一物理位置每次上电读数一样）
 *   + 软件多圈累计；使能/断使能不清零。轮子"朝前"对应哪个电机角由 vehicle_config.h 的
 *   VEH_6020_HOME_DEG（归位角）和 VEH_6020_THETA_ZERO_DEG（theta 坐标）人工标定。
 */
#include "gm6020.h"

/** 反馈是否在超时时间内（上电没收到过帧不算在线） */
static bool is_online(const GM6020_t *motor)
{
    return (motor->has_rx_frame != 0U) &&
           ((motor->tick - motor->last_rx_tick) <= (uint32_t)GM6020_RX_TIMEOUT_MS);
}

/** 初始化：填 PID 参数，状态清零 */
void GM6020_Init(GM6020_t *motor, const GM6020_Config_t *config)
{
    motor->config = config;

    PID_Init(&motor->pid_angle, config->angle_kp, config->angle_ki, config->angle_kd,
             (float)config->angle_max_rpm, config->angle_i_band);
    PID_Init(&motor->pid_speed, config->speed_kp, config->speed_ki, config->speed_kd,
             (float)config->out_limit, config->speed_i_band);

    motor->running = false;

    motor->tick            = 0U;
    motor->has_rx_frame    = 0U;
    motor->last_rx_tick    = 0U;
    motor->angle           = 0U;
    motor->angle_abs       = 0;
    motor->angle_abs_valid = false;
    motor->rpm             = 0;
}

/** 1ms 角度环：目标角度 -> 角度 PI -> 速度 PI + 前馈，返回本拍电压指令 */
int16_t GM6020_Task1ms(GM6020_t *motor, uint8_t run, float target_deg)
{
    float   angle_error;
    float   speed_target;
    float   output;
    uint8_t run_now = (run != 0U) ? 1U : 0U;

    motor->tick++;

    /* run 变化的那一拍清 PID：起转、停机都从零开始，不带着旧积分走 */
    if (run_now != (uint8_t)motor->running)
    {
        motor->running = (run_now != 0U);
        PID_Reset(&motor->pid_angle);
        PID_Reset(&motor->pid_speed);
    }

    if ((!motor->running) || (!is_online(motor)))
    {
        PID_Reset(&motor->pid_angle);
        PID_Reset(&motor->pid_speed);
        return 0;
    }

    /* 目标角度（度）-> 编码器计数，和实测多圈角度比较 */
    angle_error = (target_deg * GM6020_COUNTS_PER_DEG) - (float)motor->angle_abs;

    /* 角度环：误差 -> 目标转速（限幅 = angle_max_rpm） */
    speed_target = PID_Calc(&motor->pid_angle, angle_error,
                            (float)motor->angle_abs, GM6020_CTRL_DT_S);

    /* 速度环：前馈 + PI */
    output = (speed_target * motor->config->ff_gain) +
             PID_Calc(&motor->pid_speed,
                      speed_target - (float)motor->rpm,
                      (float)motor->rpm,
                      GM6020_CTRL_DT_S);

    /* 前馈加上后可能超过 PID 的限幅，再限一次 */
    if (output > (float)motor->config->out_limit)       { output = (float)motor->config->out_limit; }
    else if (output < -(float)motor->config->out_limit) { output = -(float)motor->config->out_limit; }

    return (int16_t)output;
}

/** 收一帧 GM6020 反馈：单圈编码器数圈累计 + 转速，刷新在线时间戳 */
void GM6020_OnFeedback(GM6020_t *motor, const uint8_t *data)
{
    uint16_t raw = (uint16_t)(((uint16_t)data[0] << 8) | (uint16_t)data[1]);

    /* 绝对角 + 多圈累计：单圈编码器 0~8191 是绝对角（同一物理位置每次上电读数一样），
     * 第一帧直接拿它当基准；之后靠相邻两帧的差值数圈，连续多圈、可正可负。 */
    if (!motor->angle_abs_valid)
    {
        motor->angle_abs       = (int32_t)raw;
        motor->angle_abs_valid = true;
    }
    else
    {
        int32_t delta = (int32_t)raw - (int32_t)motor->angle;

        if (delta >  GM6020_COUNTS_HALF_REV) { delta -= GM6020_COUNTS_PER_REV; }
        else if (delta < -GM6020_COUNTS_HALF_REV) { delta += GM6020_COUNTS_PER_REV; }

        motor->angle_abs += delta;
    }

    motor->angle        = raw;
    motor->rpm          = (int16_t)(((uint16_t)data[2] << 8) | (uint16_t)data[3]);
    motor->has_rx_frame = 1U;
    motor->last_rx_tick = motor->tick;
}

/** 当前角度（度，绝对角 + 多圈，可正可负；同一物理位置每次上电读数一致） */
float GM6020_GetAngleDeg(const GM6020_t *motor)
{
    return (float)motor->angle_abs * GM6020_DEG_PER_COUNT;
}
