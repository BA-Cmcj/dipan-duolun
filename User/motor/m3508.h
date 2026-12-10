/**
 * m3508.h — 单颗 M3508+C620 速度环（驱动轮）
 *
 * 目标转子 rpm -> PI -> 电流指令；未使能或反馈超时（100ms）输出 0。
 * 四颗的 CAN 收发和调度在 motor_can.c。
 */
#ifndef __M3508_H
#define __M3508_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#include "pid.h"

#define M3508_CTRL_DT_S         0.001f  /* 控制周期（s），1 kHz */
#define M3508_RX_TIMEOUT_MS     100U    /* 反馈超时（ms） */
#define M3508_SPEED_I_CLEAR_RPM 50.0f   /* 降速/换向时清积分的门槛（rpm） */

/* 每颗电机的速度环参数（vehicle_config.h 给，四颗共用） */
typedef struct
{
    int16_t out_limit;      /* 电流限幅（C620 协议上限 16384 = 20A） */
    float   kp;
    float   ki;
    float   kd;
    float   i_band;         /* 积分分离带（rpm） */
} M3508_Config_t;

/* 单颗电机的运行状态 */
typedef struct
{
    PID_t speed_pid;

    bool    running;            /* run 的锁存值 */
    int16_t last_target_rpm;    /* 上一拍目标（判换向用） */

    /* CAN 中断写、主循环读 */
    volatile uint32_t tick;
    volatile uint8_t  has_rx_frame;
    volatile uint32_t last_rx_tick;
    volatile int16_t  rpm;
} M3508_t;

/** 初始化：填 PID 参数，状态清零（上电调一次） */
void M3508_Init(M3508_t *motor, const M3508_Config_t *config);

/** 1ms 速度环：run 跳变清 PID、换向清积分，返回本拍电流指令（停机/掉线返回 0） */
int16_t M3508_Task1ms(M3508_t *motor, uint8_t run, int16_t target_rpm);

/** 收一帧 C620 反馈：取 data[2..3] 转速，刷新在线时间戳（中断里调） */
void M3508_OnFeedback(M3508_t *motor, const uint8_t *data);

#ifdef __cplusplus
}
#endif

#endif /* __M3508_H */
