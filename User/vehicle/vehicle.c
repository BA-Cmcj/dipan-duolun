/*
 * vehicle.c — 车体控制层：遥控 -> x/y/w -> 逆解 -> 8 个电机目标
 *
 * 控制路线从这里看：remote_to_command() 把 g_rc 变成 x/y/w（-1..+1），
 * VehicleMath_Inverse() 逆解出每轮方向角/矢量（算法在 vehicle_math.c），
 * 再按最短路径 + 斜坡写成 g_6020_* / g_3508_*。
 */
#include "vehicle.h"
#include "motor_can.h"
#include "remote_control.h"
#include "vehicle_config.h"
#include "vehicle_math.h"

typedef struct
{
    uint8_t enable;
    float   x;
    float   y;
    float   w;
} Vehicle_Cmd_t;

static Vehicle_Cmd_t s_command;                 /* 本拍车体命令 */

static float s_rpm_ramp[VEH_MODULE_COUNT];      /* 斜坡后的 3508 目标（rpm） */
static float s_hold_deg[VEH_MODULE_COUNT];      /* 零矢量时保持的 6020 目标角（度） */

static const float s_steer_sign[VEH_MODULE_COUNT]   = VEH_6020_SIGN;
static const float s_drive_sign[VEH_MODULE_COUNT]   = VEH_3508_SIGN;
static const float s_home_deg[VEH_MODULE_COUNT]     = VEH_6020_HOME_DEG;
static const float s_theta_deg[VEH_MODULE_COUNT]    = VEH_6020_THETA_ZERO_DEG;

static uint8_t s_homing;        /* 1 = 使能后正在归位 */
static uint8_t s_enabled_last;  /* 上一拍使能状态（抓 0->1 上升沿） */

/** 停车：电机目标清零、放开使能（不走斜坡，断使能要立刻停） */
static void stop_all(void)
{
    uint8_t i;

    s_homing       = 0U;
    s_enabled_last = 0U;

    for (i = 0U; i < VEH_MODULE_COUNT; i++)
    {
        s_rpm_ramp[i]        = 0.0f;
        s_hold_deg[i]        = 0.0f;
        g_6020_run[i]        = 0U;
        g_3508_run[i]        = 0U;
    }
}



/** 上电初始化：车体命令/斜坡/电机目标清零 */
void Vehicle_Init(void)
{
    s_command.enable = 0U;
    s_command.x      = 0.0f;
    s_command.y      = 0.0f;
    s_command.w      = 0.0f;

    stop_all();
}

//看着不爽两个全放前面来hehe




/** 摇杆原始值（±1000）-> -1..+1；死区内当 0 */
static float axis_to_unit(int16_t axis_value)
{
    if ((axis_value >= -siqu) && (axis_value <= siqu)) { return 0.0f; }

    return (float)axis_value / 1000.0f;
}





/** 遥控 -> 车体命令：只做取值/死区/符号/行驶开关 */
static void remote_to_command(const volatile RC_State_t *rc, Vehicle_Cmd_t *command)
{
    uint8_t drive_switch = (rc->sliders[VEH_ARM_SLIDER] >= (uint16_t)VEH_ARM_LEVEL) ? 1U : 0U;

    command->enable = ((rc->enabled != 0U) && (drive_switch != 0U)) ? 1U : 0U;
    command->x      = axis_to_unit(rc->axes[VEH_AXIS_VX]) * VEH_VX_SIGN;
    command->y      = axis_to_unit(rc->axes[VEH_AXIS_VY]) * VEH_VY_SIGN;
    command->w      = axis_to_unit(rc->axes[VEH_AXIS_W])  * VEH_W_SIGN;
}






/** 1ms：遥控 -> x/y/w -> 每模组转向角/轮速 */
void Vehicle_Task1ms(void)
{
    VehicleMath_Wheel_t wheel[VEH_MODULE_COUNT];
    float   accel_step = VEH_RPM_ACCEL * VEH_CTRL_DT_S;
    float   decel_step = VEH_RPM_DECEL * VEH_CTRL_DT_S;
    uint8_t i;

    remote_to_command(&g_rc, &s_command);

    if (s_command.enable == 0U)
    {
        stop_all();
        return;
    }

    /* 遥控每次使能（0->1）先归位到各轮 0° 位置一次；归位期间 3508 不动 */
    if (s_enabled_last == 0U) { s_homing = 1U; }
    s_enabled_last = 1U;

    if (s_homing != 0U)
    {
        uint8_t aligned = 1U;

        for (i = 0U; i < VEH_MODULE_COUNT; i++)
        {
            float   current_deg = MotorCan_GetSteerAngleDeg(i);
            /* 归位到上电角度（取离当前最近的整圈等价角），不是 ±180 的轮线 */
            float   target_deg  = current_deg + VehicleMath_AngleDiff(s_home_deg[i], current_deg);
            float   angle_error = VehicleMath_AngleDiff(target_deg, current_deg);

            if (angle_error < 0.0f) { angle_error = -angle_error; }
            if (angle_error > VEH_HOMING_DONE_DEG) { aligned = 0U; }

            s_rpm_ramp[i]        = 0.0f;
            s_hold_deg[i]        = target_deg;
            g_6020_run[i]        = 1U;
            g_6020_target_deg[i] = target_deg;
            g_3508_run[i]        = 1U;
            g_3508_target_rpm[i] = 0;
        }

        if (aligned != 0U) { s_homing = 0U; }
        return;
    }

    VehicleMath_Inverse(s_command.x, s_command.y, s_command.w, wheel);
    //逆解函数在这，藏在math区了




    for (i = 0U; i < VEH_MODULE_COUNT; i++)
    {
        float   current_deg = MotorCan_GetSteerAngleDeg(i);
        float   target_deg;
        float   target_rpm;
        uint8_t reversed = 0U;

        if (wheel[i].vector < 0.0001f)
        {
            target_deg = s_hold_deg[i];     /* 没动：锁住上次目标角，别让轮子被外力带跑 */
        }
        else
        {
            /* 6020 目标 = theta 坐标 + 车体方向角 * 安装方向；走最短路径 */
            target_deg = s_theta_deg[i] + wheel[i].theta * s_steer_sign[i];
            target_deg = VehicleMath_SteerTarget(target_deg, current_deg, &reversed);
            s_hold_deg[i] = target_deg;
        }

        /* 3508 目标转速：矢量大小映射的 rpm；最短路径走了半圈就反向 */
        target_rpm = (float)wheel[i].rpm * s_drive_sign[i];
        if (reversed != 0U) { target_rpm = -target_rpm; }

        /* 3508 后动：只有换向（轮子要翻 180°）时才等 6020 转到位再给驱动；
         * 正常行驶中转向调整不打断 3508（不换向就不重新响应，否则不顺滑）。 */
        if ((reversed != 0U) && (target_rpm != 0.0f))
        {
            float angle_error = VehicleMath_AngleDiff(target_deg, current_deg);

            if (angle_error < 0.0f) { angle_error = -angle_error; }
            if (angle_error > VEH_STEER_ALIGN_DEG) { target_rpm = 0.0f; }
        }

        /* 斜坡后再写目标，避免阶跃 */
        s_rpm_ramp[i] = VehicleMath_Ramp(s_rpm_ramp[i], target_rpm, accel_step, decel_step);

        g_6020_run[i]        = 1U;
        g_6020_target_deg[i] = target_deg;
        g_3508_run[i]        = 1U;
        g_3508_target_rpm[i] = (int16_t)s_rpm_ramp[i];
    }
}
