/**
 * motor_can.c — 8 颗电机的执行层：一条 CAN1 收发 + 1ms 调度
 *
 * 上层（vehicle.c）只写 g_6020_* / g_3508_*；本文件每 1ms：
 *   1) 转向 4 颗：GM6020_Task1ms（角度环），拼成一帧 0x1FF 发 CAN1
 *   2) 驱动 4 颗：M3508_Task1ms（速度环），拼成一帧 0x200 发 CAN1
 *   3) 每 100ms 查一次 bus-off（拔一次 CAN 线就会进 bus-off）
 *
 * 8 颗电机全在 FDCAN1 一条总线上（用户 2026-12-10 确认）。
 * 收：全工程只有这里一个 HAL_FDCAN_RxFifo0Callback，按 ID 分发。
 */
#include "motor_can.h"
#include "m3508.h"
#include "gm6020.h"
#include "fdcan.h"

/* ==========================================================================
 * CAN 身份（DJI 协议）：ID1..ID4 对应槽位 0..3，转向/驱动帧 ID 不重叠
 * ========================================================================== */
#define STEER_TX_ID             0x1FFU      /* GM6020 电压控制帧（槽 0..3 = ID1..ID4） */
#define STEER_RX_FIRST          0x205U      /* GM6020 反馈：0x205..0x208 */
#define STEER_RX_LAST           0x208U

#define DRIVE_TX_ID             0x200U      /* M3508 电流控制帧（槽 0..3 = ID1..ID4） */
#define DRIVE_RX_FIRST          0x201U      /* M3508 反馈：0x201..0x204 */
#define DRIVE_RX_LAST           0x204U

/** bus-off 检查周期（ms） */
#define BUSOFF_CHECK_MS         100U

/* ==========================================================================
 * 控制层输入（vehicle.c 每 1ms 写）
 * ========================================================================== */
volatile uint8_t g_6020_run[VEH_MODULE_COUNT]        = {0};
volatile float   g_6020_target_deg[VEH_MODULE_COUNT] = {0.0f};
volatile uint8_t g_3508_run[VEH_MODULE_COUNT]        = {0};
volatile int16_t g_3508_target_rpm[VEH_MODULE_COUNT] = {0};

/* 调试用输出：每 1ms 刷新的转向角（度，绝对单圈角 0~360），Live Watch 直接看 */
volatile float   g_6020_angle_deg[VEH_MODULE_COUNT]  = {0.0f};

/* ==========================================================================
 * 两套电机参数（数值全部来自 vehicle_config.h）
 * ========================================================================== */
static const GM6020_Config_t s_cfg_steer =
{
    .out_limit     = GM6020_OUT_LIMIT,
    .ff_gain       = GM6020_FF_GAIN,
    .speed_kp      = GM6020_SPEED_KP,
    .speed_ki      = GM6020_SPEED_KI,
    .speed_kd      = GM6020_SPEED_KD,
    .speed_i_band  = GM6020_SPEED_I_BAND,
    .angle_kp      = GM6020_ANGLE_KP,
    .angle_ki      = GM6020_ANGLE_KI,
    .angle_kd      = GM6020_ANGLE_KD,
    .angle_i_band  = GM6020_ANGLE_I_BAND,
    .angle_max_rpm = GM6020_ANGLE_MAX_RPM,
};

static const M3508_Config_t s_cfg_drive =
{
    .out_limit = M3508_OUT_LIMIT,
    .kp        = M3508_SPEED_KP,
    .ki        = M3508_SPEED_KI,
    .kd        = M3508_SPEED_KD,
    .i_band    = M3508_SPEED_I_BAND,
};

/* ==========================================================================
 * 运行状态
 * ========================================================================== */
static GM6020_t s_steer[VEH_MODULE_COUNT];
static M3508_t  s_drive[VEH_MODULE_COUNT];
static uint32_t s_tick = 0U;    /* 只管 bus-off 检查周期 */

/* ==========================================================================
 * 发送：一帧 8 字节 = 4 个槽位（int16 大端），每颗电机占自己模组的槽
 * ========================================================================== */
/** 把 4 路指令拼成一帧 8 字节，发到 CAN1 */
static void send_motor_frame(uint32_t identifier, const int16_t value[VEH_MODULE_COUNT])
{
    FDCAN_TxHeaderTypeDef tx = {0};
    uint8_t data[8] = {0};
    uint8_t i;

    for (i = 0U; i < VEH_MODULE_COUNT; i++)
    {
        uint16_t raw = (uint16_t)value[i];

        data[2U * i]      = (uint8_t)(raw >> 8);
        data[2U * i + 1U] = (uint8_t)(raw & 0x00FFU);
    }

    tx.Identifier          = identifier;
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = FDCAN_DLC_BYTES_8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0U;

    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, data);
}

/* ==========================================================================
 * 接收：中断里按 ID 分发到 8 颗电机
 *  ⚠️ 全工程只有这一个 HAL_FDCAN_RxFifo0Callback 定义
 * ========================================================================== */
/** 8 颗电机都在 CAN1：0x201..0x204 -> M3508，0x205..0x208 -> GM6020 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[8];

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) { return; }

    /* 一次可能来了多帧，循环取空 */
    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, data) == HAL_OK)
    {
        if (rx.IdType != FDCAN_STANDARD_ID) { continue; }

        if ((rx.Identifier >= DRIVE_RX_FIRST) && (rx.Identifier <= DRIVE_RX_LAST))
        {
            M3508_OnFeedback(&s_drive[rx.Identifier - DRIVE_RX_FIRST], data);
        }
        else if ((rx.Identifier >= STEER_RX_FIRST) && (rx.Identifier <= STEER_RX_LAST))
        {
            GM6020_OnFeedback(&s_steer[rx.Identifier - STEER_RX_FIRST], data);
        }
    }
}

/* ==========================================================================
 * bus-off 恢复（拔一次 CAN 线就会进 bus-off）
 * ========================================================================== */
/** 总线进了 bus-off 就 Stop + Start 拉起来 */
static void recover_bus_off(FDCAN_HandleTypeDef *hfdcan)
{
    if ((hfdcan->Instance->PSR & FDCAN_PSR_BO) == 0U) { return; }

    (void)HAL_FDCAN_Stop(hfdcan);
    (void)HAL_FDCAN_Start(hfdcan);
}

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

/** 初始化：CAN1 的滤波/接收中断 + 8 颗电机的 PID，必须在 HAL_FDCAN_Start 之前 */
void MotorCan_Init(void)
{
    FDCAN_FilterTypeDef filter = {0};
    uint8_t i;

    /* 1) 全通过滤波：中断里按 ID 分发 */
    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0U;
    filter.FilterType   = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = 0x000U;
    filter.FilterID2    = 0x000U;
    (void)HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);

    /* 2) 远程帧丢弃（DJI 只用数据帧） */
    (void)HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                       FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    /* 3) 打开 RxFifo0 新消息中断 */
    (void)HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U);

    /* 4) 8 颗电机 */
    for (i = 0U; i < VEH_MODULE_COUNT; i++)
    {
        GM6020_Init(&s_steer[i], &s_cfg_steer);
        M3508_Init(&s_drive[i], &s_cfg_drive);
    }

    /* 5) 上电先停：目标清零（控制层 Vehicle_Init 也会再清一遍） */
    for (i = 0U; i < VEH_MODULE_COUNT; i++)
    {
        g_6020_run[i]        = 0U;
        g_6020_target_deg[i] = 0.0f;
        g_6020_angle_deg[i]  = 0.0f;
        g_3508_run[i]        = 0U;
        g_3508_target_rpm[i] = 0;
    }

    s_tick = 0U;
}

/** 1ms：8 颗电机各算一拍 -> 0x1FF / 0x200 都发 CAN1 */
void MotorCan_Task1ms(void)
{
    int16_t steer_cmd[VEH_MODULE_COUNT];
    int16_t drive_cmd[VEH_MODULE_COUNT];
    uint8_t i;

    s_tick++;

    for (i = 0U; i < VEH_MODULE_COUNT; i++)
    {
        steer_cmd[i] = GM6020_Task1ms(&s_steer[i], g_6020_run[i], g_6020_target_deg[i]);
        drive_cmd[i] = M3508_Task1ms(&s_drive[i], g_3508_run[i], g_3508_target_rpm[i]);

        /* 调试输出：当前转向角（度，绝对单圈角 0~360） */
        g_6020_angle_deg[i] = (float)s_steer[i].angle * GM6020_DEG_PER_COUNT;
    }

    /* 两帧控制指令都走 CAN1：0x1FF 转向、0x200 驱动 */
    send_motor_frame(STEER_TX_ID, steer_cmd);
    send_motor_frame(DRIVE_TX_ID, drive_cmd);

    /* 每 100ms 查一次 bus-off */
    if ((s_tick % BUSOFF_CHECK_MS) == 0U)
    {
        recover_bus_off(&hfdcan1);
    }
}

/** 取某模组转向电机的当前角度（度，绝对角 + 多圈） */
float MotorCan_GetSteerAngleDeg(uint8_t module_index)
{
    return GM6020_GetAngleDeg(&s_steer[module_index]);
}
