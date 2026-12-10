/**
 * vehicle_math.h — 车体数学：四轮逆解、等比例限幅、最短路径、斜坡
 *
 * 参数名沿用控制草图：x/y/w 是车体命令（-1..+1，x 前进、y 左移、w 逆时针），
 * k 是旋转权重，每轮 vx/vy 是草图公式算出的速度矢量，theta 是方向角，
 * vector 是矢量大小。这里只做数学，不碰 g_rc / CAN / 电机。
 *
 * 模组顺序（和电机层/ID 一致）：0=FL 左上、1=RL 左下、2=RR 右后、3=FR 右前。
 */
#ifndef __VEHICLE_MATH_H
#define __VEHICLE_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "vehicle_config.h"

/* 一个模组的逆解结果 */
typedef struct
{
    float   vx;      /* 速度矢量 x 分量（归一化） */
    float   vy;      /* 速度矢量 y 分量（归一化） */
    float   theta;   /* 方向角（度，atan2(vy, vx)，-180..+180） */
    float   vector;  /* 速度矢量大小 = sqrt(vx² + vy²) */
    int16_t rpm;     /* 等比例限幅后的 3508 目标转速（转子 rpm，正 = 朝 theta 方向滚；
                        最快轮走 VEH_RPM_MIN..VEH_RPM_MAX 曲线，其余轮按比例） */
} VehicleMath_Wheel_t;

/** 四轮逆解：x/y/w 按草图公式算每轮 vx/vy/theta/vector，再等比例限幅映射成 rpm */
void VehicleMath_Inverse(float x, float y, float w,
                         VehicleMath_Wheel_t wheel[VEH_MODULE_COUNT]);

/**
 * 最短路径转向：目标方向 theta + 6020 当前实际角度 current_deg（同一套角度坐标，
 * 6020 绝对角 + 多圈）-> 输出 6020 目标角度（度，连续多圈）。
 * 最短差值在 90..180° 时：目标再转 180°（这样 6020 最多转 90°），
 * 并把 *reversed 置 1（3508 转速要反向），否则 *reversed = 0。
 */
float VehicleMath_SteerTarget(float theta, float current_deg, uint8_t *reversed);

/** 两个角度之差，折到 -180..+180（度） */
float VehicleMath_AngleDiff(float target_deg, float current_deg);

/** 斜坡：current 朝 target 每拍最多走 accel_step / decel_step（rpm） */
float VehicleMath_Ramp(float current, float target, float accel_step, float decel_step);

#ifdef __cplusplus
}
#endif

#endif /* __VEHICLE_MATH_H */
