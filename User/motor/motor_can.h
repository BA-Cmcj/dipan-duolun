/**
 * motor_can.h — 8 颗电机的执行层：一条 CAN1 收发 + 1ms 调度
 *
 * 8 颗电机全在 **FDCAN1** 一条总线（2026-12-10 用户确认；FDCAN2 不用了）。
 * 控制层（vehicle.c）只写这四个数组：
 *   转向 GM6020（角度环）：g_6020_run[i] / g_6020_target_deg[i]
 *   驱动 M3508（速度环）：g_3508_run[i] / g_3508_target_rpm[i]
 * 下标 i = 模组号 0..3，和两路电机 CAN ID 一一对应（顺序见 vehicle_config.h）。
 *
 * 数据流（每 1ms）：
 *   四个数组 -> GM6020_Task1ms / M3508_Task1ms（单电机闭环）
 *   -> 0x1FF（转向）、0x200（驱动）都发 CAN1
 *   CAN 反馈中断 -> GM6020_OnFeedback / M3508_OnFeedback
 *
 * ⚠️ 带宽提醒：1Mbps 下 8×1kHz 反馈 + 2 帧/ms 控制帧约 1.1Mbps，接近/超过物理上限，
 *    实车可能丢帧或 bus-off；先按这条线跑，出问题再考虑分到 CAN2。
 */
#ifndef __MOTOR_CAN_H
#define __MOTOR_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "vehicle_config.h"

/* 控制层输入（vehicle.c 每 1ms 写） */

/* 转向：1 = 使能；目标角度是电机轴角度（度，连续多圈） */
extern volatile uint8_t g_6020_run[VEH_MODULE_COUNT];
extern volatile float   g_6020_target_deg[VEH_MODULE_COUNT];

/* 驱动：1 = 使能；目标转速是 M3508 转子 rpm */
extern volatile uint8_t g_3508_run[VEH_MODULE_COUNT];
extern volatile int16_t g_3508_target_rpm[VEH_MODULE_COUNT];

/* 执行层输出（只读，调试/Live Watch 直接看）：每 1ms 刷新的转向角
 * （度，绝对单圈角 0~360，即轮子当前电机角；不含多圈） */
extern volatile float g_6020_angle_deg[VEH_MODULE_COUNT];

/** 初始化：CAN1 的滤波器/接收中断 + 8 颗电机的 PID。
 *  **必须在 HAL_FDCAN_Start(&hfdcan1) 之前调用**。 */
void MotorCan_Init(void);

/** 1ms 任务：8 颗电机各算一拍 -> 0x1FF / 0x200 都发 CAN1 */
void MotorCan_Task1ms(void);

/** 取某模组转向电机的当前角度（度，绝对角 + 多圈）—— vehicle.c 算最短路径用 */
float MotorCan_GetSteerAngleDeg(uint8_t module_index);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_CAN_H */
