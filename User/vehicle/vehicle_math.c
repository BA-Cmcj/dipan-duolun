/**
 * vehicle_math.c — 车体数学：四轮逆解、等比例限幅、最短路径、斜坡
 *
 * 逆解公式照控制草图；参数名也用草图的 x/y/w/k/vx/vy/theta/vector。
 */
#include <math.h>

#include "vehicle_math.h"

#define VEHICLE_MATH_RAD_TO_DEG     57.2957795f



/** 四轮逆解：草图公式 -> 方向角/矢量大小 -> 等比例限幅 -> 3508 rpm */
void VehicleMath_Inverse(float x, float y, float w,
                         VehicleMath_Wheel_t wheel[VEH_MODULE_COUNT])
{
    float   k = VEH_K;
    float   vector_max = 0.0f;
    float   demand;
    float   speed_max;
    float   scale;
    uint8_t i;

    /* 草图公式；顺序 0=FL、1=RL、2=RR、3=FR */
    wheel[0].vx = x - w * k;    wheel[0].vy = y + w * k;    /* FL 左上 */
    wheel[1].vx = x - w * k;    wheel[1].vy = y - w * k;    /* RL 左下 */
    wheel[2].vx = x + w * k;    wheel[2].vy = y - w * k;    /* RR 右后 */
    wheel[3].vx = x + w * k;    wheel[3].vy = y + w * k;    /* FR 右前 */

    for (i = 0U; i < VEH_MODULE_COUNT; i++)
    {
        wheel[i].theta  = atan2f(wheel[i].vy, wheel[i].vx) * VEHICLE_MATH_RAD_TO_DEG;
        wheel[i].vector = sqrtf(wheel[i].vx * wheel[i].vx + wheel[i].vy * wheel[i].vy);

        if (wheel[i].vector > vector_max) { vector_max = wheel[i].vector; }
    }

    /* 等比例限幅（参考麦轮 vehicle.c）：先把四轮最大矢量按杆量压到 1 以内当 0..1 杆量，
     * 最快轮按 VEH_RPM_MIN..VEH_RPM_MAX 曲线给转速，其余轮按比例缩；比例/方向不变。 */
    if (vector_max > 0.0001f)
    {
        demand    = (vector_max > 1.0f) ? 1.0f : vector_max;
        speed_max = (float)VEH_RPM_MIN +
                    (((float)VEH_RPM_MAX - (float)VEH_RPM_MIN) * demand);
        scale     = speed_max / vector_max;

        for (i = 0U; i < VEH_MODULE_COUNT; i++)
        {
            wheel[i].rpm = (int16_t)(wheel[i].vector * scale);
        }
    }
    else
    {
        for (i = 0U; i < VEH_MODULE_COUNT; i++)
        {
            wheel[i].rpm = 0;
        }
    }
}

/** 两个角度之差，折到 -180..+180（度） */
float VehicleMath_AngleDiff(float target_deg, float current_deg)
{
    float delta = target_deg - current_deg;

    while (delta > 180.0f)  { delta -= 360.0f; }
    while (delta < -180.0f) { delta += 360.0f; }

    return delta;
}

/** 最短路径转向：|差值| >90° 时目标再转 180°、3508 反向（6020 最多转 90°） */
float VehicleMath_SteerTarget(float theta, float current_deg, uint8_t *reversed)
{
    float delta = VehicleMath_AngleDiff(theta, current_deg);

    *reversed = 0U;

    /* 90..180°（最短路径要转大半圈）：6020 目标再转 180°，3508 反向，
     * 这样 6020 只需转 <=90°，避免轮子甩大半圈。 */
    if (delta > 90.0f)
    {
        delta -= 180.0f;
        *reversed = 1U;
    }
    else if (delta < -90.0f)
    {
        delta += 180.0f;
        *reversed = 1U;
    }

    return current_deg + delta;
}
//说真的，上面这一段写的比预想的好，本来以为逻辑错了，结果绕半天看完才发现没问题，过早否定还是急了



/** 斜坡：每拍朝目标最多走一步（加速/减速步长不同） */
float VehicleMath_Ramp(float current, float target, float accel_step, float decel_step)
{
    float step = (fabsf(target) > fabsf(current)) ? accel_step : decel_step;

    if (target > (current + step)) { return current + step; }
    if (target < (current - step)) { return current - step; }

    return target;
}
