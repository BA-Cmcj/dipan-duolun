/**
 * remote_control.c — 遥控接收机驱动（UART8 + TIM5）
 *
 * 数据流：UART8 中断 -> RC_ProcessByte 组帧 -> 校验/解析 -> g_rc
 *         TIM5 1ms 中断 -> RC_Tick1ms 判超时
 */
#include "remote_control.h"
#include <string.h>

volatile RC_State_t g_rc;

static uint8_t  s_rx_buffer[20];
static uint8_t  s_rx_length;
static uint8_t  s_has_sequence;
static uint8_t  s_last_sequence;
static uint8_t  s_link_expired;
static uint16_t s_link_age_ms;
static uint8_t  s_seen_sequence;    /* 上一次看到的 g_rc.sequence（UART 帧和模拟遥控写入都算） */

#ifndef RC_HOST_TEST
/** 关中断并返回原 PRIMASK（保护中断/主循环共享状态） */
static uint32_t irq_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/** 恢复 PRIMASK */
static void irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}
#else
/** 主机测试版：没有中断，空锁 */
static uint32_t irq_lock(void) { return 0U; }
/** 主机测试版：空恢复 */
static void irq_restore(uint32_t primask) { (void)primask; }
#endif

/* 回中性：轴/滑块清零、断开使能 */
static void reset_to_neutral(void)
{
    unsigned i;

    for (i = 0; i < 4; i++) { g_rc.axes[i] = 0; }
    for (i = 0; i < 4; i++) { g_rc.sliders[i] = 0; }

    g_rc.enabled    = 0U;
    g_rc.stopped    = 1U;
    g_rc.link_valid = 0U;
}

/** 清解析状态和 g_rc，回到上电状态（初始化/重新同步用） */
void RC_Reset(void)
{
    uint32_t key = irq_lock();

    s_rx_length     = 0U;
    s_has_sequence  = 0U;
    s_last_sequence = 0U;
    s_link_expired  = 1U;
    s_link_age_ms   = 0U;
    s_seen_sequence = 0U;

    reset_to_neutral();

    g_rc.valid_frames = 0U;
    g_rc.crc_errors   = 0U;

    irq_restore(key);
}

/** 1ms 超时计时：300 ms 没刷新就回中性，判链路失效。
 *  刷新有两种来源：UART 收到新帧（publish_frame 清 s_link_age_ms），
 *  或模拟遥控（rc-tune）直接写 g_rc 时 sequence 变了；光靠 UART 计时的话，
 *  rc-tune 停控后 g_rc 会一直保留最后一帧，车体层会继续按旧指令动。 */
void RC_Tick1ms(void)
{
    uint32_t key = irq_lock();

    if (g_rc.sequence != s_seen_sequence)
    {
        s_seen_sequence = g_rc.sequence;
        s_link_expired  = 0U;
        s_link_age_ms   = 0U;
    }

    if (s_link_age_ms < 300U) { s_link_age_ms++; }

    /* 300 ms 没刷新：判掉线，回中性 */
    if ((s_link_age_ms == 300U) && (s_link_expired == 0U))
    {
        s_link_expired = 1U;
        reset_to_neutral();
    }

    irq_restore(key);
}

/** 小端读 16 位无符号 */
static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

/** 小端读 16 位有符号 */
static int16_t read_i16_le(const uint8_t *data)
{
    uint16_t raw = read_u16_le(data);

    return (int16_t)((raw <= 32767U) ? (int32_t)raw : (int32_t)raw - 65536);
}

/* CRC16-CCITT（多项式 0x1021，初值 0xFFFF），算第 2..17 字节 */
static uint16_t crc16(const uint8_t *frame)
{
    uint16_t crc = 0xFFFFU;
    unsigned i;
    unsigned bit;

    for (i = 2; i < 18; i++)
    {
        crc ^= (uint16_t)((uint16_t)frame[i] << 8);
        for (bit = 0; bit < 8; bit++)
        {
            crc = (uint16_t)((crc & 0x8000U) ? ((crc << 1) ^ 0x1021U) : (uint32_t)crc << 1);
        }
    }

    return crc;
}

/* 控制字：mode 1 在第 16 字节，mode 2 在第 17 字节 */
static uint8_t control_flags(const uint8_t *frame)
{
    return frame[(frame[2] == 1U) ? 16 : 17];
}

/* 滑块：mode 1 是 16 位（前两个），mode 2 是四个 10 位压位 */
static uint16_t read_slider(const uint8_t *frame, unsigned index)
{
    if (frame[2] == 1U)
    {
        return (index < 2U) ? read_u16_le(frame + 12 + 2 * index) : 0U;
    }

    {
        unsigned bit    = 10 * index;
        unsigned offset = 12 + bit / 8;
        unsigned shift  = bit % 8;
        uint16_t raw    = (uint16_t)((uint16_t)frame[offset] |
                                     ((uint16_t)frame[offset + 1] << 8));

        return (uint16_t)((raw >> shift) & 1023U);
    }
}

/* 帧合法性：帧头、模式、控制字、轴/滑块范围；未使能时轴/滑块必须是 0 */
static int frame_is_valid(const uint8_t *frame)
{
    unsigned i;
    int inactive;

    if ((frame[0] != 0xA5U) || (frame[1] != 0x5AU) ||
        ((frame[2] != 1U) && (frame[2] != 2U)) ||
        ((control_flags(frame) & (uint8_t)~3U) != 0U) ||
        ((frame[2] == 1U) && (frame[17] != 0U)))
    {
        return 0;
    }

    inactive = (((control_flags(frame) & 1U) == 0U) ||
                ((control_flags(frame) & 2U) != 0U)) ? 1 : 0;

    for (i = 0; i < 4; i++)
    {
        int16_t axis = read_i16_le(frame + 4 + 2 * i);

        if ((axis < -1000) || (axis > 1000) || (inactive && (axis != 0)))
        {
            return 0;
        }
    }

    for (i = 0; i < 4; i++)
    {
        uint16_t slider = read_slider(frame, i);

        if ((slider > 1000U) || (inactive && (slider != 0U)))
        {
            return 0;
        }
    }

    return 1;
}

/* 收到整帧：判重复/回绕后发布到 g_rc */
static void publish_frame(const uint8_t *frame)
{
    uint8_t  sequence      = frame[3];
    uint8_t  flags         = control_flags(frame);
    uint8_t  delta         = (uint8_t)(sequence - s_last_sequence);
    unsigned i;
    uint32_t key = irq_lock();

    /* 没超时的情况下：同序号或倒退超过 128 的，当旧帧丢弃 */
    if ((s_link_expired == 0U) && (s_has_sequence != 0U) &&
        ((delta == 0U) || (delta >= 128U)))
    {
        irq_restore(key);
        return;
    }

    s_has_sequence  = 1U;
    s_last_sequence = sequence;
    s_link_expired  = 0U;
    s_link_age_ms   = 0U;

    /* 控制字：bit0 面板使能、bit1 急停；急停优先 */
    g_rc.sequence   = sequence;
    g_rc.link_valid = 1U;
    g_rc.valid_frames++;
    g_rc.stopped    = (uint8_t)((flags & 2U) != 0U);
    g_rc.enabled    = (uint8_t)(((flags & 1U) != 0U) && (g_rc.stopped == 0U));

    for (i = 0; i < 4; i++)
    {
        g_rc.axes[i] = (g_rc.enabled != 0U) ? read_i16_le(frame + 4 + 2 * i) : 0;
    }

    for (i = 0; i < 4; i++)
    {
        g_rc.sliders[i] = (g_rc.enabled != 0U) ? read_slider(frame, i) : 0U;
    }

    irq_restore(key);
}

/** 组帧状态机：每收到一个字节喂一次，凑满 20 字节校验后发布 */
void RC_ProcessByte(uint8_t data_byte)
{
    unsigned i;

    /* 帧头 A5 5A：状态机逐字节收 */
    if (s_rx_length == 0U)
    {
        if (data_byte == 0xA5U)
        {
            s_rx_buffer[0] = data_byte;
            s_rx_length    = 1U;
        }
        return;
    }

    if (s_rx_length == 1U)
    {
        if (data_byte == 0x5AU)
        {
            s_rx_buffer[1] = data_byte;
            s_rx_length    = 2U;
        }
        else if (data_byte != 0xA5U)
        {
            s_rx_length = 0U;
        }
        return;
    }

    s_rx_buffer[s_rx_length++] = data_byte;
    if (s_rx_length < 20U) { return; }

    if (read_u16_le(s_rx_buffer + 18) == crc16(s_rx_buffer))
    {
        if (frame_is_valid(s_rx_buffer))
        {
            publish_frame(s_rx_buffer);
            s_rx_length = 0U;
            return;
        }
    }
    else
    {
        g_rc.crc_errors++;
    }

    /* 校验/解析失败：在缓冲里找下一个帧头，把尾巴挪到前面接着收 */
    for (i = 1; i < 19; i++)
    {
        if ((s_rx_buffer[i] == 0xA5U) && (s_rx_buffer[i + 1] == 0x5AU)) { break; }
    }

    if (i < 19)
    {
        s_rx_length = (uint8_t)(20U - i);
        memmove(s_rx_buffer, s_rx_buffer + i, s_rx_length);
    }
    else if (s_rx_buffer[19] == 0xA5U)
    {
        s_rx_buffer[0] = 0xA5U;
        s_rx_length    = 1U;
    }
    else
    {
        s_rx_length = 0U;
    }
}

#ifndef RC_HOST_TEST
#define RC_VECTOR_COUNT     (16u + (unsigned)TIM24_IRQn + 1u)

static uint32_t s_vector_table[RC_VECTOR_COUNT] __ALIGNED(1024);
static uint32_t s_initialized_baud;

static void uart8_irq_handler(void);
static void tim5_irq_handler(void);

/* GetPeriphCLKFreq 不支持 USART，这里按实际选中的时钟源自己算 */
static uint32_t uart_kernel_clock_hz(void)
{
    switch (__HAL_RCC_GET_USART234578_SOURCE())
    {
    case RCC_USART234578CLKSOURCE_PCLK1:
        return HAL_RCC_GetPCLK1Freq();

    case RCC_USART234578CLKSOURCE_PLL2:
    {
        PLL2_ClocksTypeDef clocks;

        if ((RCC->CR & RCC_CR_PLL2RDY) == 0U)          { return 0U; }
        if ((RCC->PLLCFGR & RCC_PLLCFGR_DIVQ2EN) == 0U) { return 0U; }

        HAL_RCCEx_GetPLL2ClockFreq(&clocks);
        return clocks.PLL2_Q_Frequency;
    }

    case RCC_USART234578CLKSOURCE_PLL3:
    {
        PLL3_ClocksTypeDef clocks;

        if ((RCC->CR & RCC_CR_PLL3RDY) == 0U)          { return 0U; }
        if ((RCC->PLLCFGR & RCC_PLLCFGR_DIVQ3EN) == 0U) { return 0U; }

        HAL_RCCEx_GetPLL3ClockFreq(&clocks);
        return clocks.PLL3_Q_Frequency;
    }

    case RCC_USART234578CLKSOURCE_HSI:
        return (RCC->CR & RCC_CR_HSIRDY)
               ? (HSI_VALUE >> ((RCC->CR & RCC_CR_HSIDIV) >> RCC_CR_HSIDIV_Pos))
               : 0U;

    case RCC_USART234578CLKSOURCE_CSI:
        return (RCC->CR & RCC_CR_CSIRDY) ? CSI_VALUE : 0U;

    case RCC_USART234578CLKSOURCE_LSE:
        return (RCC->BDCR & RCC_BDCR_LSERDY) ? LSE_VALUE : 0U;

    default:
        return 0U;
    }
}

/* TIM5 挂在 APB1 上，按 APB1 分频和 TIMPRE 推内核时钟 */
static uint32_t timer_kernel_clock_hz(void)
{
    RCC_ClkInitTypeDef cfg;
    uint32_t latency;
    uint32_t pclk;

    HAL_RCC_GetClockConfig(&cfg, &latency);
    pclk = HAL_RCC_GetPCLK1Freq();

    if ((RCC->CFGR & RCC_CFGR_TIMPRE) == 0U)
    {
        return (cfg.APB1CLKDivider == RCC_HCLK_DIV1) ? pclk : (pclk * 2U);
    }

    if (cfg.APB1CLKDivider == RCC_HCLK_DIV1) { return pclk; }
    if (cfg.APB1CLKDivider == RCC_HCLK_DIV2) { return pclk * 2U; }

    return pclk * 4U;
}

/* UART8 或 TIM5 已被别人（HAL / CubeMX 生成代码）占用了就返回 1 */
static int peripherals_occupied(void)
{
    if ((RCC->APB1LENR & RCC_APB1LENR_UART8EN) != 0U)
    {
        if ((UART8->CR1 & (USART_CR1_IDLEIE | USART_CR1_RXNEIE_RXFNEIE |
                           USART_CR1_TCIE | USART_CR1_TXEIE_TXFNFIE |
                           USART_CR1_PEIE | USART_CR1_CMIE | USART_CR1_RTOIE |
                           USART_CR1_EOBIE | USART_CR1_TXFEIE | USART_CR1_RXFFIE)) != 0U)
        {
            return 1;
        }

        if ((UART8->CR2 & USART_CR2_LBDIE) != 0U) { return 1; }

        if ((UART8->CR3 & (USART_CR3_EIE | USART_CR3_DMAR | USART_CR3_DMAT |
                           USART_CR3_CTSIE | USART_CR3_WUFIE | USART_CR3_TXFTIE |
                           USART_CR3_TCBGTIE | USART_CR3_RXFTIE)) != 0U)
        {
            return 1;
        }

        if (((UART8->CR1 & (USART_CR1_UE | USART_CR1_TE)) == (USART_CR1_UE | USART_CR1_TE)) &&
            ((UART8->ISR & USART_ISR_TC) == 0U))
        {
            return 1;
        }
    }
    else if (NVIC_GetEnableIRQ(UART8_IRQn) != 0U)
    {
        return 1;
    }

    if ((RCC->APB1LENR & RCC_APB1LENR_TIM5EN) != 0U) { return 1; }

    return (NVIC_GetEnableIRQ(TIM5_IRQn) != 0U) ? 1 : 0;
}

/* 拷一份原向量表，把 UART8/TIM5 换成自己的 ISR，再切 VTOR */
static void install_vectors(void)
{
    const uint32_t *original_table = (const uint32_t *)(uintptr_t)SCB->VTOR;
    unsigned i;

    for (i = 0; i < RC_VECTOR_COUNT; i++)
    {
        s_vector_table[i] = original_table[i];
    }

    s_vector_table[16u + UART8_IRQn] = (uint32_t)(uintptr_t)uart8_irq_handler;
    s_vector_table[16u + TIM5_IRQn]  = (uint32_t)(uintptr_t)tim5_irq_handler;

    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        SCB_CleanDCache_by_Addr(s_vector_table, (int32_t)sizeof(s_vector_table));
    }

    __DSB();
    SCB->VTOR = (uint32_t)(uintptr_t)s_vector_table;
    __DSB();
    __ISB();
}

/** 初始化 UART8 + TIM5：算好波特率/1ms 周期并接管中断；被占用返回 HAL_BUSY */
HAL_StatusTypeDef RC_Init(uint32_t baud)
{
    uint32_t uart_clock_hz;
    uint32_t timer_clock_hz;
    uint32_t baud_divisor;
    uint32_t timer_divisor;
    uint32_t timer_period;
    uint32_t key;
    HAL_StatusTypeDef result;

    if (baud == 0U) { return HAL_ERROR; }

    key = irq_lock();

    if (s_initialized_baud != 0U)
    {
        result = (baud == s_initialized_baud) ? HAL_OK : HAL_BUSY;
        irq_restore(key);
        return result;
    }

    if (peripherals_occupied() != 0)
    {
        irq_restore(key);
        return HAL_BUSY;
    }

    uart_clock_hz  = uart_kernel_clock_hz();
    timer_clock_hz = timer_kernel_clock_hz();

    /* UART8 的 BRR 直接写"内核时钟/波特率" */
    baud_divisor = (uint32_t)(((uint64_t)uart_clock_hz + baud / 2U) / baud);

    /* TIM5：先算 1MHz 计数需要的分频，再算 1kHz 中断的周期 */
    timer_divisor = (timer_clock_hz + 999999U) / 1000000U;

    if ((baud_divisor < 16U) || (baud_divisor > 65535U) ||
        (timer_divisor == 0U) || (timer_divisor > 65536U))
    {
        irq_restore(key);
        return HAL_ERROR;
    }

    timer_period = (timer_clock_hz + timer_divisor * 500U) / (timer_divisor * 1000U);

    if ((timer_period == 0U) || (timer_period > 65536U))
    {
        irq_restore(key);
        return HAL_ERROR;
    }

    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_UART8_CLK_ENABLE();
    __HAL_RCC_TIM5_CLK_ENABLE();

    /* PE0/PE1 复用 AF8，PE0 上拉（接收空闲电平） */
    MODIFY_REG(GPIOE->OTYPER, 3U, 0U);
    MODIFY_REG(GPIOE->OSPEEDR, 15U, 0U);
    MODIFY_REG(GPIOE->PUPDR, 15U, 1U);
    MODIFY_REG(GPIOE->AFR[0], 0xFFU, 0x88U);
    MODIFY_REG(GPIOE->MODER, 15U, 10U);

    UART8->CR1  = 0U;
    UART8->CR2  = (RC_RX_INVERT != 0) ? USART_CR2_RXINV : 0U;
    UART8->CR3  = 0U;
    UART8->PRESC = 0U;
    UART8->ICR  = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    UART8->RQR  = USART_RQR_RXFRQ;
    UART8->BRR  = baud_divisor;

    TIM5->CR1  = 0U;
    TIM5->CR2  = 0U;
    TIM5->SMCR = 0U;
    TIM5->DIER = 0U;
    TIM5->CCER = 0U;
    TIM5->PSC  = timer_divisor - 1U;
    TIM5->ARR  = timer_period - 1U;
    TIM5->EGR  = TIM_EGR_UG;
    TIM5->SR   = 0U;
    TIM5->CNT  = 0U;

    RC_Reset();

    install_vectors();

    NVIC_ClearPendingIRQ(UART8_IRQn);
    NVIC_ClearPendingIRQ(TIM5_IRQn);
    NVIC_SetPriority(UART8_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 5, 0));
    NVIC_SetPriority(TIM5_IRQn,  NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 5, 0));

    UART8->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE;
    TIM5->DIER = TIM_DIER_UIE;
    TIM5->CR1  = TIM_CR1_CEN;

    s_initialized_baud = baud;

    NVIC_EnableIRQ(UART8_IRQn);
    NVIC_EnableIRQ(TIM5_IRQn);

    irq_restore(key);
    return HAL_OK;
}

/** UART8 接收中断：读一个字节喂状态机，有错先清标志 */
static void uart8_irq_handler(void)
{
    uint32_t status = UART8->ISR;
    uint32_t error_mask = USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE;

    if ((status & USART_ISR_RXNE_RXFNE) != 0U)
    {
        uint8_t data_byte = (uint8_t)UART8->RDR;

        if ((status & error_mask) == 0U)
        {
            RC_ProcessByte(data_byte);
        }
    }

    /* 有错就清一下标志，干净了再继续收 */
    if ((status & error_mask) != 0U)
    {
        UART8->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }
}

/** TIM5 1ms 中断：驱动超时计时 */
static void tim5_irq_handler(void)
{
    if (((TIM5->SR & TIM_SR_UIF) != 0U) && ((TIM5->DIER & TIM_DIER_UIE) != 0U))
    {
        TIM5->SR = ~(uint32_t)TIM_SR_UIF;
        RC_Tick1ms();
    }
}
#endif /* RC_HOST_TEST */
