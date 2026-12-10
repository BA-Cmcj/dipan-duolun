# YAYA-duolun — 四舵轮底盘

STM32H723VGT6 + 4×M3508+C620 驱动 + 4×GM6020 转向，**8 颗电机全在 FDCAN1 一条总线**。

> 当前状态（2026-12-10）：
> - 底层（PID / 两套电机环 / 单 CAN 收发 / 模拟遥控）完成；
> - **控制层完成**：遥控 -> x/y/w -> 四轮逆解 -> 等比例映射 -> 最短路径 -> 换向等 6020（3508 后动）-> 斜坡；
> - **每轮转向角入口分开**：`VEH_6020_HOME_DEG`（上电/使能归位角）和 `VEH_6020_THETA_ZERO_DEG`
>   （theta 坐标，轮子朝前时的电机角）；**遥控每次使能先归位一次**；
> - 实车参数（3508 方向、k、PID、零位）暂定，上电后人工调。

## 1. 硬件与接线

| 项 | 说明 |
|---|---|
| 主控 | STM32H723VGT6，HSI 64 MHz，FDCAN1 Classic 1 Mbps |
| 驱动 | 4 × M3508 + C620，FDCAN1（PD0=RX / PD1=TX，AF9），速度环 |
| 转向 | 4 × GM6020，FDCAN1（同一条总线），角度环 |
| 遥控 | UART8（PE0=RX / PE1=TX，115200 8N1）+ TIM5 1ms，模拟遥控帧 |
| 烧录 | SWD：**CMSIS-DAP 调试器**（Horco CMSIS-DAP v2）+ openocd（`.vscode/flash.ps1` / VSCode 任务）；换 ST-Link 就把脚本里 `interface` 改回 `stlink.cfg` |

> ⚠️ CAN 带宽提醒：1Mbps 下 8×1kHz 反馈（0x201~0x208）+ 2 帧/ms 控制帧（0x200/0x1FF）
> 约 1.1Mbps，**接近/超过 1Mbps 物理上限**，实车可能丢帧或 bus-off。先按一条线跑，
> 出问题就把 6020 分回 FDCAN2（代码原来就是双总线结构，改回来不难）。

模组下标 = 两路电机 CAN ID（控制层/电机层共用）：

| 下标 | 位置（草图名） | 驱动 M3508 控制/反馈 | 转向 GM6020 控制/反馈 |
|---|---|---|---|
| 0 | 左上 FL | `0x200` 槽 0 / `0x201` | `0x1FF` 槽 0 / `0x205` |
| 1 | 左下 RL | `0x200` 槽 1 / `0x202` | `0x1FF` 槽 1 / `0x206` |
| 2 | 右后 RR | `0x200` 槽 2 / `0x203` | `0x1FF` 槽 2 / `0x207` |
| 3 | 右前 FR | `0x200` 槽 3 / `0x204` | `0x1FF` 槽 3 / `0x208` |

两帧都是 8 字节 = 4 个 int16 大端，每 1ms 各发一帧（都在 CAN1）。

## 2. 目录与数据流

```
User/
├── PID/pid.c/.h                位置式 PID
├── motor/m3508.c/.h            单颗 M3508 速度环（驱动）
│       gm6020.c/.h             单颗 GM6020 角度环 + 速度环（转向，含角度回读）
│       motor_can.c/.h          执行层：8 实例 + CAN1 收发 + 1ms 调度 + 反馈分发 + bus-off
├── remote_control/...          遥控链路：20 字节 A5 5A 模拟帧 -> g_rc（300ms 断链回中性）
└── vehicle/vehicle.c/.h        控制层：遥控 -> x/y/w -> 逆解 -> 写 g_6020_* / g_3508_*
        vehicle_math.c/.h       车体数学：四轮逆解、等比例映射、最短路径、斜坡
        vehicle_config.h        唯一调参入口
```

数据流（每 1ms）：

```
g_rc ─vehicle.c: remote_to_command─► x/y/w（-1..+1）
     ─vehicle_math.c: VehicleMath_Inverse─► 每轮 vx/vy/theta/vector/rpm
     ─VehicleMath_SteerTarget（最短路径）─► g_6020_target_deg
     ─VehicleMath_Ramp─► g_3508_target_rpm
     ─motor_can.c（8 颗电机闭环）─► 0x1FF / 0x200 都发 CAN1
CAN 反馈中断 ─► motor_can.c 按 ID 分发 ─► *_OnFeedback
```

## 3. 控制算法（按草图）

1. **遥控 -> x/y/w**：`axis_to_unit()`（±1000 -> -1..+1、死区 `siqu=60`）+ 符号 + 行驶开关。
2. **四轮逆解**（k = `VEH_K`，暂 1.7）：
   ```
   FL: vx = x - w*k, vy = y + w*k      RL: vx = x - w*k, vy = y - w*k
   RR: vx = x + w*k, vy = y - w*k      FR: vx = x + w*k, vy = y + w*k
   theta = atan2(vy, vx)（度），vector = sqrt(vx² + vy²)
   ```
3. **等比例映射**：四轮最大 vector 按杆量压到 ≤1 当杆量 0..1，最快轮按
   `VEH_RPM_MIN..VEH_RPM_MAX` 曲线给转速，其余三轮按 vector 比例；半杆半速、
   方向和四轮比例不变（不是"最大轮固定满速"的归一化）。
4. **最短路径**：theta 转成电机坐标（`THETA_ZERO + 方向`），和 6020 实际角度
   （绝对角 + 多圈）比，差值折到 ±180°；**差值 90..180° 时 6020 目标再转 180°、3508 反向**
   （6020 最多转 90°）。
5. **换向才等 6020**：只有最短路径翻 180°（换向）且 6020 目标/实际差 > `VEH_STEER_ALIGN_DEG`
   时，3508 目标先给 0；正常行驶中转向调整不打断驱动（设 180 可关掉这个等待）。
6. **斜坡**：3508 目标 rpm 每拍按 `VEH_RPM_ACCEL/DECEL` 逼近；松杆/断使能直接停。
7. **两个转向角参数分开了**：`VEH_6020_HOME_DEG`（上电/使能归位角，现在调好的，别动）和
   `VEH_6020_THETA_ZERO_DEG`（theta 坐标：轮子朝前时的电机角，4 个值 = 330 30 55 150）。
   转向目标 = `THETA_ZERO[i] + theta*方向`；每次使能归位到 `HOME[i]`。
8. **使能归位**：遥控每次使能（0→1）先让四轮转到各自 `HOME`（归位期间 3508 不动），
   转到位（±`VEH_HOMING_DONE_DEG`=2°）后自动恢复遥控控制；再断使能→再使能会重新归位。

## 4. 参数说明（`vehicle_config.h`）

### 4.1 车体数学（控制用）

| 参数 | 含义 |
|---|---|
| `VEH_K` | k：旋转权重，越大原地转分配的轮速越强（先沿用麦轮 YAW_GAIN 1.7） |
| `VEH_RPM_MIN` | 3508 轮速曲线下限（转子 rpm）：摇杆刚出死区时最快轮的转速（低速偏置，照麦轮 300） |
| `VEH_RPM_MAX` | 3508 轮速曲线上限（转子 rpm）：满杆时最快轮的目标转速（照麦轮 1500） |
| `VEH_RPM_ACCEL` / `VEH_RPM_DECEL` | 斜坡（rpm/s），加速 2500 / 减速 1500 |
| `VEH_CTRL_DT_S` | 控制周期 0.001 s，斜坡换算每一步用 |
| `VEH_6020_HOME_DEG` | 上电/使能归位角（度，4 个，0..3 = FL/RL/RR/FR）：每次使能四轮先转到各自这个角；现在调好的，别动 |
| `VEH_6020_THETA_ZERO_DEG` | theta 坐标（度，4 个）= 轮子朝前时电机角：转向目标 = 它 + theta*方向；和归位角分开调 |
| `VEH_STEER_ALIGN_DEG` | **换向时** 3508 等 6020 转到位阈值（度），超了先不给驱动；180 = 不等待 |
| `VEH_HOMING_DONE_DEG` | **使能归位**的完成阈值（度）：四轮 6020 目标/实际差都小于它才恢复遥控控制 |
| `VEH_6020_SIGN` / `VEH_3508_SIGN` | 每模组装反改 -1；**暂定全部 +1（全正转）** |
| `siqu` | 摇杆死区 ±60 |

> 调试（Live Watch）直接看角度：`g_6020_angle_deg[0..3]` = 每轮当前转向角（度，绝对单圈角 0~360，
> 也就是"轮子朝前时该填进 `VEH_6020_THETA_ZERO_DEG` 的数"）；`g_6020_target_deg[0..3]` = 目标角（度，连续多圈）。

### 4.2 电机 PID（负载理论预调，实车再手调）

| 参数 | 值 | 说明 |
|---|---|---|
| `M3508_SPEED_KP/KI` | 6.0 / 25.0 | 轮子承重 + 减速箱负载，比空载大才不掉速；抖降 KP、掉速升 KI |
| `M3508_SPEED_I_BAND` | 2000 | 积分分离带（rpm） |
| `GM6020_SPEED_KP/KI` | 80 / 350 | 转向带轮负载，速度环加大抗负载掉速 |
| `GM6020_ANGLE_KP/KI` | 0.08 / 0.10 | 角度环顶过转向轴静摩擦 |
| `GM6020_ANGLE_MAX_RPM` | 120 | 转向最快速度（角度环输出上限） |
| `GM6020_FF_GAIN` | 94 | 速度环前馈（电压/rpm） |

## 5. 编译 / 烧录

```bat
cd /d F:\RM\YAYA-duolun

cmake --preset Debug   && cmake --build build/Debug
cmake --preset Release && cmake --build build/Release

powershell -ExecutionPolicy Bypass -File .vscode\flash.ps1
```

用户代码已开 `-Wextra -Wshadow`，当前 0 告警。

## 6. 主机回归（不接板子）

```bash
bash C:/dsheee/ssss/checks/duolun_base/build_and_run.sh
```

- 电机层 + 控制集成：**182 项**（单总线帧、ID 分发、转向绝对角、反馈超时、未知 ID、
  模拟遥控、控制集成：前进、自转（先转到位再驱动、90-180° 换向）、每次使能归位）；
- 车体数学：**96 项**（四轮逆解、半杆比例、限幅、最短路径、角度差、斜坡、零输入）。

代码在工作区 `checks/duolun_base/`，工程目录里不放测试文件。

## 7. 待确认 / 假设

1. **CAN 一条线**：8 颗电机 1Mbps 带宽接近上限，先按一条线跑；丢帧就分 CAN2。
2. 两个转向角参数按实车填：`VEH_6020_THETA_ZERO_DEG` = 轮子朝前时的 6020 绝对角（330 30 55 150）；
   `VEH_6020_HOME_DEG` = 每次使能归位的角（现在 285 75 15 195）。
3. 3508 方向暂定全正转；轮速上下限（`VEH_RPM_MIN/MAX` = 300/1500，照麦轮）、`k`、PID、
   斜坡、对齐阈值都是起始值，实车再调。
4. 3508 后动只在**换向**时等 6020（`VEH_STEER_ALIGN_DEG`）；正常转向调整不打断驱动。
5. `ioc` 已按单 FDCAN1 清理，还没用 CubeMX 打开验证过。

## 8. 验证记录（2026-12-10）

| 项 | 结果 |
|---|---|
| Debug 编译 | 0 告警，FLASH 31956 B / 3.05% |
| Release 编译 | 0 告警，FLASH 18596 B / 1.77% |
| 主机回归 | 182（电机层+集成）+ 96（车体数学）项全过 |
| 实车 / 烧录 | **没验证** |
