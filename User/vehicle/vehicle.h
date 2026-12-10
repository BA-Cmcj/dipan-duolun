/**
 * vehicle.h — 车体控制层
 *
 * 每 1ms 由 main.c 调用：
 *   g_rc ──► x/y/w ──►（使能归位 / 逆解 / 最短路径 / 斜坡）──► g_6020_* / g_3508_*
 *
 * 已实现：遥控->x/y/w（取值/死区/符号/行驶开关）、每轮 0° 位置、遥控使能先归位、
 *         四轮逆解（vehicle_math.c）、最短路径、换向等 6020（3508 后动）、斜坡。
 * 底部模块：m3508.c（速度环）/ gm6020.c（角度环）/ motor_can.c（CAN 收发调度）/
 *           remote_control.c（链路 g_rc）/ pid.c。参数入口：vehicle_config.h。
 */
#ifndef __VEHICLE_H
#define __VEHICLE_H

#ifdef __cplusplus
extern "C" {
#endif

/** 上电初始化：车体命令/斜坡/归位状态/电机目标清零（停车）。在 main 里、MotorCan_Init 之后调用 */
void Vehicle_Init(void);

/** 每 1ms 调一次（在 MotorCan_Task1ms 之前）：遥控 -> x/y/w -> 归位/逆解 -> 写目标 */
void Vehicle_Task1ms(void);

#ifdef __cplusplus
}
#endif

#endif /* __VEHICLE_H */
