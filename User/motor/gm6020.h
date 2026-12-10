/**
 * gm6020.h — 单颗 GM6020 转向电机：角度环 + 速度环（电压控制）
 *
 * 目标角度（度，连续多圈）-> 角度 PI -> 目标 rpm -> 速度 PI + 前馈 -> 电压指令。
 * 角度基准：**6020 绝对单圈角（同一物理位置每次上电读数一样）+ 软件多圈**，可正可负；
 *   使能/断使能不再清零。四颗的 CAN 收发和调度在 motor_can.c（都在 CAN1 一条总线）。
 */
#ifndef __GM6020_H
#define __GM6020_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#include "pid.h"

#define GM6020_CTRL_DT_S        0.001f              /* 控制周期（s），1 kHz */
#define GM6020_RX_TIMEOUT_MS    100U                /* 反馈超时（ms） */

#define GM6020_COUNTS_PER_REV   8192                /* 12 位单圈编码器 */
#define GM6020_COUNTS_HALF_REV  4096
#define GM6020_COUNTS_PER_DEG   ((float)GM6020_COUNTS_PER_REV / 360.0f)
#define GM6020_DEG_PER_COUNT    (360.0f / (float)GM6020_COUNTS_PER_REV)

/* 每颗电机的参数（vehicle_config.h 给，四颗共用） */
typedef struct
{
    int16_t out_limit;          /* 电压限幅（协议上限 30000） */
    float   ff_gain;            /* 前馈：1 rpm 需要多少电压 */

    float   speed_kp;
    float   speed_ki;
    float   speed_kd;
    float   speed_i_band;       /* 转速环积分分离带（rpm） */

    float   angle_kp;
    float   angle_ki;
    float   angle_kd;
    float   angle_i_band;       /* 角度环积分分离带（编码器计数） */

    int16_t angle_max_rpm;      /* 角度环输出的目标转速上限 */
} GM6020_Config_t;

/* 单颗电机的运行状态 */
typedef struct
{
    const GM6020_Config_t *config;

    PID_t pid_speed;
    PID_t pid_angle;

    bool running;               /* run 的锁存值 */

    /* CAN 中断写、主循环读 */
    volatile uint32_t tick;
    volatile uint8_t  has_rx_frame;
    volatile uint32_t last_rx_tick;
    volatile uint16_t angle;        /* 实测单圈编码器 0~8191 */
    volatile int32_t  angle_abs;    /* 绝对角计数 = 上电读到的绝对单圈角 + 多圈累积 */
    volatile bool     angle_abs_valid;
    volatile int16_t  rpm;          /* 实测转速 rpm */
} GM6020_t;

/** 初始化：填 PID 参数，状态清零（上电调一次） */
void GM6020_Init(GM6020_t *motor, const GM6020_Config_t *config);

/** 1ms 角度环：目标角度 -> 角度 PI -> 速度 PI + 前馈；停机/掉线返回 0 */
int16_t GM6020_Task1ms(GM6020_t *motor, uint8_t run, float target_deg);

/** 收一帧 GM6020 反馈：单圈编码器数圈累计 + 转速，刷新在线时间戳（中断里调） */
void GM6020_OnFeedback(GM6020_t *motor, const uint8_t *data);

/** 当前角度（度，绝对角 + 多圈，可正可负）—— 控制层算最短路径用 */
float GM6020_GetAngleDeg(const GM6020_t *motor);

#ifdef __cplusplus
}
#endif

#endif /* __GM6020_H */
