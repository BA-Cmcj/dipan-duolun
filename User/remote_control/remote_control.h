/**
 * remote_control.h — 遥控接收机驱动（UART8 + TIM5）
 *
 * 协议：20 字节帧，A5 5A 开头，CRC16-CCITT 校验。
 */
#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include <stdint.h>

#ifndef RC_HOST_TEST
#include "stm32h7xx_hal.h"
#else
typedef int HAL_StatusTypeDef;
#endif

/* 接收极性：直连 UART 用正常极性（1 = 反相） */
#ifndef RC_RX_INVERT
#define RC_RX_INVERT 0
#endif
#if RC_RX_INVERT != 0 && RC_RX_INVERT != 1
#error "RC_RX_INVERT must be 0 or 1"
#endif

/* 解析后的遥控状态。g_rc 由接收中断写、主循环分字段读（字段都是单字，读写原子）。
 * 注意：下面几个成员名被工作区的模拟遥控（rc-tune 桥）按 DWARF 直接读写，
 * 删掉/改名会让它报"结构体里没有成员 xxx"。固件只读 enabled。 */
typedef struct
{
    int16_t  axes[4];
    uint16_t sliders[4];
    uint8_t  enabled;       /* 面板"使能"位；断链/急停时驱动自动清 0 */
    uint8_t  stopped;       /* 面板"急停"位（固件不读，模拟遥控会写） */
    uint8_t  sequence;      /* 帧序号（固件不读，模拟遥控会写） */
    uint8_t  link_valid;    /* 收到过有效帧（固件不读，模拟遥控会写） */
    uint32_t valid_frames;  /* 收到的有效帧数（只给调试看链路；rc-tune 不依赖，但别删） */
    uint32_t crc_errors;    /* CRC 错的帧数（只给调试看链路） */
} RC_State_t;

extern volatile RC_State_t g_rc;

/* 初始化：所有 MX_*_Init 之后、其他 UART 业务之前调用。
 * baud 是显式的波特率（bit/s），例如 115200U，不做自动识别。
 * 独占 UART8（PE1 TX / PE0 RX）和 TIM5；CubeMX 生成的 UART 初始化没被调用也没关系。
 * 返回 HAL_BUSY：UART 有 DMA/中断/发送在跑，或 TIM5 被占用；此时状态不变。
 * Init 之后不要再用 HAL 或别的协议共用这个 UART。
 * 同波特率重复 Init 是空操作；不同波特率返回 HAL_BUSY。
 * 不依赖 HAL 的 UART/TIM 模块和生成的 peripheral/IRQ 文件。
 * Init/Reset 或超时之后，第一帧有效数据可以直接使能控制。 */
HAL_StatusTypeDef RC_Init(uint32_t baud);

/* 清解析状态并回中性（上电 / 重新初始化） */
void RC_Reset(void);

/* 接收中断里每收到一个字节喂一次 */
void RC_ProcessByte(uint8_t data_byte);

/* 1ms 调一次：300 ms 没刷新就回中性（清 enabled）。
 * 刷新来源：UART 新帧，或模拟遥控（rc-tune）直接写 g_rc 时 sequence 变化。 */
void RC_Tick1ms(void);

#endif /* REMOTE_CONTROL_H */
