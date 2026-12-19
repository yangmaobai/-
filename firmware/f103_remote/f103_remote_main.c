/**
  ******************************************************************************
  * @file    main.c
  * @brief   相机遥控三轴: X / Y 天车  +  底部转盘每次 60°   (STM32F103C8T6)
  *
  *  架构:  MaixCAM2 (触屏遥控) --UART0--> STM32 --UART2/3--> 三台 PD42S1
  *
  *  ============================== 接 线 ==============================
  *   相机 -> STM32
  *      MaixCAM2 A28 (U0T) --> STM32 PA10 (USART1_RX)
  *      MaixCAM2 A29 (U0R) --> STM32 PA9  (USART1_TX)
  *      MaixCAM2 GND       --> STM32 GND
  *
  *   X 轴 (地址 01) + 转盘 (地址 03)  共用一路
  *      STM32 PA2 (USART2_TX) --> X 驱动器 R/B/L  和  转盘驱动器 R/B/L  (并联)
  *      STM32 PA3 (USART2_RX) --> 两台驱动器的 T/A/H 都不接 (只发不收)
  *
  *   Y 轴 (地址 02) 独立一路
  *      STM32 PB10 (USART3_TX) --> Y 驱动器 R/B/L
  *      STM32 PB11 (USART3_RX) --> Y 驱动器 T/A/H   (接不接都行)
  *
  *   电源: 三台驱动器 V+ 接 24V, GND 接 24V 负极, 并且和 STM32 共地
  *
  *   !! 三台驱动器的 ID 地址必须在面板里设成不一样:
  *         X = 01      Y = 02      转盘 = 03
  *      出厂都是 01, 不设就会"点一个动两个"。
  *
  *  ========================= 相机 -> STM32 协议 =========================
  *   115200 8N1, 每条指令以 \n 结尾, 单位 0.1mm
  *      JX+10 / JX-10    X 相对点动 1.0mm
  *      JY+10 / JY-10    Y 相对点动 1.0mm
  *      RT+1  / RT-1     转盘 +60° / -60°
  *      TS3              转盘走到第 3 格 (0~5, 最近方向)
  *      GH               XY 回零 (走回 0,0)
  *      ZH               当前位置记为 0 点
  *      PS               查询位置
  *      ST               急停(锁存, 发 MD 解除)
  *      MD / AT          手动(遥控) / 自动(拒绝点动) 模式
  *      ?               心跳 (手动模式下 3 秒没指令自动停机)
  *
  *   STM32 -> 相机:  READY / OK / DONE / ERR / POS,x,y,slot
  *
  *  ===================== 加固版改动 (2026-11-29, 仓库版) =====================
  *   基于板上 f103_remote 快照 (stm32_snapshot/f103_remote/), 指令格式不变, 只改了:
  *   1) 上电串口静默: 不再发 READY; 收到第一条合法指令才回包, 3 秒没有合法指令重新静默.
  *      静默期间的非法行(MaixCAM 开机日志)既不执行也不回 ERR, 防止打断 U-Boot.
  *   2) X/Y 等待时间计入加减速斜坡(f1_move_ms), DONE 在模型时间 + 250ms 后才回;
  *      斜坡比例 WK,<千分比> 可现场调, WK? 查询.
  *   3) 连续点动 JG 改为分段(每段 5mm)相对移动, 位置 = 实际发出的计数之和;
  *      JGS 松手不再刹车, 当前段走完即停(最多再走 5mm).
  *   4) MD 模式 3 秒无指令停机保留.
  *   5) 修 PK,<千分比> 永远回 ERR 的问题(原来是整串比较).
  *   与硬件无关的逻辑在 f103_logic.c, 主机测试 test_f103_logic.c.
  *
  *  ============================== 说 明 ================================
  *   1) X/Y 用 0xF3 相对运动 + 本机记账, 不依赖驱动器零点
  *   2) 转盘 60° 用"余数滚动": 6 次正好 51200, 长期不累积误差
  *   3) 转盘若是 A4988/TB6600 脉冲型, 把 TURNTABLE_PULSE 改成 1
  ******************************************************************************
  */

#include "stm32f10x.h"
#include <string.h>

#include "f103_logic.h"

/* ============================== 1. 参数 ============================== */

#define COUNTS_PER_REV    51200          /* PD42S1 位置单位: 一圈 */

#define ADDR_X            0x01u
#define ADDR_Y            0x02u
#define ADDR_TT           0x03u

#define XY_RPM            120u           /* X/Y 速度 */
#define XY_ACCEL          180u           /* X/Y 加减速 0~255 */
#define TT_RPM            15u            /* 转盘巡航速度 */
#define TT_ACCEL          100u           /* 转盘加减速档 (100 = 干脆地起停) */
#define TT_DEG            60u            /* 每格 60 度 */
#define TT_FIN_CNT        1000           /* 两段式: 最后这段用慢速贴近(位置单位) */
#define TT_FIN_RPM        3u             /* 两段式: 最后这段的速度(3 RPM, 过冲 <1 度) */

#define SOFT_LIMIT_10     2800           /* XY 软限位 0 ~ 280.0mm (单位 0.1mm) */
#define LIM_FREE_10       3000           /* 关掉软限位后可走范围: +/-300.0mm */
#define WAIT_MARGIN_MS    250u           /* 等运动到位的余量 */

/* 按住连动 (2026-11-29 改): 分段相对移动, 每段走完再发下一段, 松手后当前段走完即停;
 * 位置 = 实际发给驱动器的计数之和, 不再按"时间 x 速度"估算 */
#define JOG_RPM           120u           /* 连动速度 */
#define JOG_ACCEL         180u           /* 连动加减速 */
#define JOG_CHUNK_10      50             /* 每段 5.0mm: 松手后最多再走这么远 */
#define JOG_GAP_MS        80u            /* 每段模型时间之外的余量 */

/* 等待时间里的加减速斜坡比例(千分比), WK 指令可改; 0 = 和原固件一样不算斜坡 */
#define RAMP_SCALE_DEFAULT 1000u

/* 手动模式 3 秒无指令 -> 停机: 见 f103_logic.h 的 F1_LINK_TIMEOUT_MS */

/* 回零: 先快速接近, 最后 HOME_FAST_10 换低速压进去, 避免撞极限和嗡叫 */
#define HOME_FAST_10      80             /* 最后 8.0mm 开始低速 */
#define HOME_SLOW_RPM     50u            /* 低速段速度(约 4.2mm/s) */
#define HOME_SLOW_ACCEL   60u

/* 1 = 转盘用脉冲型驱动器 (A4988/TB6600); 0 = 转盘也是 PD42S1 串口 */
#define TURNTABLE_PULSE   0

#if (TURNTABLE_PULSE == 1)
#define TT_PULSES_PER_REV 3200           /* 细分 16 时: 200*16 */
#define TT_FREQ_HZ        2000u
#define TT_DIR_POS        1
#endif

/* 一圈走多少 mm (实测: 2 圈 = 7.3mm -> 3.65) */
#define MM_PER_REV_X     36.5f          /* 一圈走多少 mm (实测: 屏幕 10.0 -> 实际约 10cm) */
#define MM_PER_REV_Y     36.5f          /* 一圈走多少 mm (同上, Y 请复核) */

/* 0.1mm 对应多少个位置单位 */
#define CNT_PER_MM10_X    ((int32_t)(COUNTS_PER_REV / MM_PER_REV_X / 10.0f + 0.5f))
#define CNT_PER_MM10_Y    ((int32_t)(COUNTS_PER_REV / MM_PER_REV_Y / 10.0f + 0.5f))

#define LED_PORT   GPIOC
#define LED_PIN    GPIO_Pin_13

/* ============================== 2. 基础 ============================== */

/* 用 TIM4 做 1ms 时基(SysTick 在 stm32f10x_it.c 里已经被占用了) */
static volatile uint32_t s_ms = 0u;


void Sv_Tick(void);              /* 舵机斜坡, 实现在 5b 段 */
void TIM4_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM4, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
        s_ms++;
        Sv_Tick();
    }
}

static void Tick_Init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    NVIC_InitTypeDef        nvic;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    tb.TIM_Prescaler         = 72u - 1u;        /* 1MHz */
    tb.TIM_Period            = 1000u - 1u;      /* 1kHz -> 1ms */
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM4, &tb);

    TIM_ClearFlag(TIM4, TIM_FLAG_Update);
    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);

    nvic.NVIC_IRQChannel                   = TIM4_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2;
    nvic.NVIC_IRQChannelSubPriority        = 2;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    TIM_Cmd(TIM4, ENABLE);
}

static void DelayMs(uint32_t ms)
{
    uint32_t t0 = s_ms;

    while ((s_ms - t0) < ms)
    {
    }
}

static int32_t Abs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

/* 走 counts 个位置单位、速度 rpm 时的理论耗时(ms) */
static uint32_t MoveMs(int32_t counts, uint32_t rpm)
{
    if (rpm == 0u) { rpm = 1u; }
    /* 用 64 位算, 280mm 时 counts*60000 会超过 32 位 */
    return (uint32_t)(((uint64_t)Abs32(counts) * 60000ull) /
                      ((uint64_t)COUNTS_PER_REV * (uint64_t)rpm));
}

/* X/Y 运动的等待时间(ms, 不含余量): 匀速 + 加减速斜坡, 见 f103_logic.c */
static uint32_t s_ramp_scale = RAMP_SCALE_DEFAULT;

static uint32_t XyWaitMs(int32_t counts, uint32_t rpm, uint8_t accel)
{
    return f1_move_ms(counts, rpm, accel, s_ramp_scale, COUNTS_PER_REV);
}

static void Led_Init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    g.GPIO_Pin   = LED_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(LED_PORT, &g);

    GPIO_SetBits(LED_PORT, LED_PIN);        /* 低电平亮 */
}

static void Led_On(void)  { GPIO_ResetBits(LED_PORT, LED_PIN); }
static void Led_Off(void) { GPIO_SetBits(LED_PORT, LED_PIN); }

/* ============================== 3. 串口 ============================== */

#define RXBUF_SIZE  256

static volatile uint8_t  s_rx[RXBUF_SIZE];
static volatile uint16_t s_rx_head = 0u;
static volatile uint16_t s_rx_tail = 0u;
static volatile uint8_t  s_rx_drop = 0u;   /* 1=缓冲满, 丢弃到下一个换行, 防止半个命令被解析 */

static void Uart_SendBuf(USART_TypeDef *u, const uint8_t *p, uint8_t n)
{
    uint8_t i;

    for (i = 0u; i < n; i++)
    {
        while (USART_GetFlagStatus(u, USART_FLAG_TXE) == RESET) { }
        USART_SendData(u, p[i]);
    }
    while (USART_GetFlagStatus(u, USART_FLAG_TC) == RESET) { }
}

static void Uart_InitAll(void)
{
    GPIO_InitTypeDef  g;
    USART_InitTypeDef u;
    NVIC_InitTypeDef  nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_USART1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2 | RCC_APB1Periph_USART3, ENABLE);

    g.GPIO_Speed = GPIO_Speed_50MHz;

    /* USART1: PA9 TX / PA10 RX  -> 相机 */
    g.GPIO_Pin = GPIO_Pin_9;  g.GPIO_Mode = GPIO_Mode_AF_PP;        GPIO_Init(GPIOA, &g);
    g.GPIO_Pin = GPIO_Pin_10; g.GPIO_Mode = GPIO_Mode_IN_FLOATING;  GPIO_Init(GPIOA, &g);

    /* USART2: PA2 TX / PA3 RX  -> X(01) + 转盘(03) */
    g.GPIO_Pin = GPIO_Pin_2;  g.GPIO_Mode = GPIO_Mode_AF_PP;        GPIO_Init(GPIOA, &g);
    g.GPIO_Pin = GPIO_Pin_3;  g.GPIO_Mode = GPIO_Mode_IN_FLOATING;  GPIO_Init(GPIOA, &g);

    /* USART3: PB10 TX / PB11 RX -> Y(02) */
    g.GPIO_Pin = GPIO_Pin_10; g.GPIO_Mode = GPIO_Mode_AF_PP;        GPIO_Init(GPIOB, &g);
    g.GPIO_Pin = GPIO_Pin_11; g.GPIO_Mode = GPIO_Mode_IN_FLOATING;  GPIO_Init(GPIOB, &g);

    u.USART_BaudRate            = 115200;
    u.USART_WordLength          = USART_WordLength_8b;
    u.USART_StopBits            = USART_StopBits_1;
    u.USART_Parity              = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(USART1, &u);
    USART_Init(USART2, &u);
    USART_Init(USART3, &u);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 1;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART1, ENABLE);
    USART_Cmd(USART2, ENABLE);
    USART_Cmd(USART3, ENABLE);
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t  c = (uint8_t)USART_ReceiveData(USART1);
        if (s_rx_drop != 0u)
        {
            /* 缓冲曾经满过: 丢掉一切直到换行, 保证不会解析半截命令 */
            if (c == 0x0Au) { s_rx_drop = 0u; }
        }
        else
        {
            uint16_t next = (uint16_t)((s_rx_head + 1u) % RXBUF_SIZE);

            if (next != s_rx_tail)
            {
                s_rx[s_rx_head] = c;
                s_rx_head = next;
            }
            else
            {
                s_rx_drop = 1u;
            }
        }
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}

static int16_t Rx_Get(void)
{
    uint8_t c;

    if (s_rx_head == s_rx_tail)
    {
        return -1;
    }
    c = s_rx[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1u) % RXBUF_SIZE);
    return (int16_t)c;
}

static void Reply(const char *s)
{
    Uart_SendBuf(USART1, (const uint8_t *)s, (uint8_t)strlen(s));
}

/* ========================= 4. PD42S1 私有协议 ========================= */
/*   帧: 0xC5 | 地址 | 功能码 | 数据... | 校验 | 0x5C                    */
/*   校验 = (0xC5 + 地址 + 功能码 + 所有数据) & 0xFF                     */

static void Pd42_Frame(USART_TypeDef *u, uint8_t addr, uint8_t func,
                       const uint8_t *d, uint8_t n)
{
    uint8_t buf[16];
    uint8_t i;
    uint8_t sum = (uint8_t)(0xC5u + addr + func);

    buf[0] = 0xC5u;
    buf[1] = addr;
    buf[2] = func;

    for (i = 0u; i < n; i++)
    {
        buf[3u + i] = d[i];
        sum = (uint8_t)(sum + d[i]);
    }
    buf[3u + n] = sum;
    buf[4u + n] = 0x5Cu;

    Uart_SendBuf(u, buf, (uint8_t)(n + 5u));
}

/* 无参数指令: 使能 / 清故障 / 解除堵转 / 立即停止 */
static void Pd42_NoData(USART_TypeDef *u, uint8_t addr, uint8_t func)
{
    uint8_t d[1];

    d[0] = 0u;
    Pd42_Frame(u, addr, func, d, 0u);
    DelayMs(4u);
}


/* 相对运动: 0xF3 | 方向 | 加速度 | 速度(2B,RPM) | 位置单位(4B,大端) */
static void Pd42_MoveRel(USART_TypeDef *u, uint8_t addr, int32_t delta,
                         uint32_t rpm, uint8_t accel)
{
    uint8_t  d[8];
    uint32_t n = (uint32_t)Abs32(delta);

    d[0] = (delta < 0) ? 1u : 0u;          /* 0=正转 1=反转 */
    d[1] = accel;
    d[2] = (uint8_t)((rpm >> 8) & 0xFFu);
    d[3] = (uint8_t)( rpm       & 0xFFu);
    d[4] = (uint8_t)((n >> 24) & 0xFFu);
    d[5] = (uint8_t)((n >> 16) & 0xFFu);
    d[6] = (uint8_t)((n >>  8) & 0xFFu);
    d[7] = (uint8_t)( n        & 0xFFu);

    Pd42_Frame(u, addr, 0xF3u, d, 8u);
    DelayMs(4u);
}

/* 绝对位置: 0xF2 | 方向 | 加速度 | 速度(2B,RPM) | 目标位置(4B,大端)
 * !! 实测: 驱动器把位置字段当【无符号】, 只能发 >= 0 的值, 负数会变成 42 亿 -> 一直转
 *    所以绝对位置只给"只朝正方向转"的转盘用(计数单调递增, 永远 >= 0);
 *    X/Y 有负半区(Y 是 -50~+90mm), 必须用相对移动。 */
static void Pd42_MoveAbs(USART_TypeDef *u, uint8_t addr, int32_t pos,
                         uint32_t rpm, uint8_t accel, uint8_t dir)
{
    uint8_t  d[8];
    uint32_t n;

    if (pos < 0) { return; }           /* 防御: 绝不给驱动器发负数 */
    n = (uint32_t)pos;

    d[0] = dir;
    d[1] = accel;
    d[2] = (uint8_t)((rpm >> 8) & 0xFFu);
    d[3] = (uint8_t)( rpm       & 0xFFu);
    d[4] = (uint8_t)((n >> 24) & 0xFFu);
    d[5] = (uint8_t)((n >> 16) & 0xFFu);
    d[6] = (uint8_t)((n >>  8) & 0xFFu);
    d[7] = (uint8_t)( n        & 0xFFu);

    Pd42_Frame(u, addr, 0xF2u, d, 8u);
    DelayMs(4u);
}


/* ====================== 5. 转盘 (串口或脉冲) ====================== */

#if (TURNTABLE_PULSE == 1)

static void TT_Init(void)
{
    GPIO_InitTypeDef        g;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef       oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    g.GPIO_Pin = GPIO_Pin_6;  g.GPIO_Mode = GPIO_Mode_AF_PP;  g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &g);
    g.GPIO_Pin = GPIO_Pin_7;  g.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA, &g);
    g.GPIO_Pin = GPIO_Pin_0;  g.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB, &g);

    GPIO_ResetBits(GPIOB, GPIO_Pin_0);      /* EN 低 = 使能 */

    tb.TIM_Prescaler         = 72u - 1u;                       /* 1MHz */
    tb.TIM_Period            = (1000000u / TT_FREQ_HZ) - 1u;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM3, &tb);

    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = (1000000u / TT_FREQ_HZ) / 2u;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(TIM3, &oc);
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, DISABLE);
    TIM_Cmd(TIM3, DISABLE);
}

static void TT_MovePulses(int32_t steps)
{
    uint32_t n;
    uint32_t sent = 0u;

    if (steps == 0)
    {
        return;
    }

    if (steps > 0)
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_7, TT_DIR_POS ? Bit_SET : Bit_RESET);
        n = (uint32_t)steps;
    }
    else
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_7, TT_DIR_POS ? Bit_RESET : Bit_SET);
        n = (uint32_t)(-steps);
    }

    DelayMs(2u);

    TIM_Cmd(TIM3, DISABLE);
    TIM_SetCounter(TIM3, 0u);
    TIM_ClearFlag(TIM3, TIM_FLAG_Update);
    TIM_Cmd(TIM3, ENABLE);

    while (sent < n)
    {
        if (TIM_GetFlagStatus(TIM3, TIM_FLAG_Update) != RESET)
        {
            TIM_ClearFlag(TIM3, TIM_FLAG_Update);
            sent++;
        }
    }
    TIM_Cmd(TIM3, DISABLE);
}

#endif

#if (TURNTABLE_PULSE == 1)
static int32_t s_tt_rem  = 0;      /* 转盘余数(脉冲模式专用) */
#endif
static int32_t s_slot    = 0;      /* 当前格位 0~5 */

/* d > 0 正转 d 个 60°, d < 0 反转; 6 次正好一圈 */
/* 6 个格位的绝对位置(位置单位, 一圈 = 51200; 51200/6 = 8533.33, 取四舍五入) */
static const int32_t kTtSlot[6] = { 0, 8533, 17067, 25600, 34133, 42667 };
static int32_t s_tt_cnt = 0;        /* 驱动器绝对位置(记账), 与 kTtSlot 同一坐标系 */

/* 运行时可调的转盘参数(默认取上面的宏); TP/TG 指令可改, 不用重新烧录 */
static uint32_t s_tt_rpm     = TT_RPM;
static uint32_t s_tt_acc     = TT_ACCEL;
static int32_t  s_tt_fin_cnt = (int32_t)TT_FIN_CNT;
static uint32_t s_tt_fin_rpm = TT_FIN_RPM;

/* 走到第 n 格(绝对位置). 两段式:
 *   第一段: 快速走到"离目标 fin_cnt 个位置单位"
 *   第二段: 慢速(fin_rpm)贴到目标 -> 终点速度极低, 过冲很小
 * fin_cnt = 0 表示不分段(一段走完). */
/* 转盘的等待时间(毫秒): 匀速时间 + 斜坡时间 + 余量.
 * 斜坡时间按"最坏 0.5 倍匀速时间, 上限 1200ms"估.
 * 因为用的是【绝对位置】, 即使等短了提前发下一条, 也只是重新定位到同一目标, 不会跑偏. */
static uint32_t TT_WaitMs(int32_t cnt, uint32_t rpm)
{
    uint32_t t;
    uint32_t extra;

    t     = MoveMs(cnt, rpm);
    extra = t / 2u;
    if (extra > 1200u) { extra = 1200u; }

    return t + extra + 300u;
}

/* 走到第 n 格. 规则（按机械要求：只朝一个方向转，消除反向空程差）:
 *   1) 永远【正方向】转：目标格在当前位置"顺时针"最近处
 *      T+60 -> 正转 1 格(60°)
 *      T-60 -> 正转 5 格(300°)，一次连续走完，不是分 5 次
 *   2) 用 0xF2 绝对位置：目标 = 当前记账 + 位移，位移恒为正 -> 目标永远 >= 0
 *      （驱动器把绝对位置当无符号，负数会跑飞；这里从结构上杜绝）
 *   3) 两段式：最后 fin_cnt 个计数用 fin_rpm 慢速贴合，减小过冲 */
static void TT_GotoSlot(int32_t n)
{
    int32_t delta;
    int32_t target;
    int32_t fin;

    if ((n < 0) || (n > 5))  { return; }
    if (n == s_slot)         { return; }

    delta = kTtSlot[n] - kTtSlot[s_slot];
    if (delta <= 0) { delta += (int32_t)COUNTS_PER_REV; }   /* 只往正方向 */

    target = s_tt_cnt + delta;
    if (target < 0) { target = delta; }

    Led_On();

    if ((s_tt_fin_cnt > 0) && (delta > s_tt_fin_cnt))
    {
        fin = s_tt_fin_cnt;

        Pd42_MoveAbs(USART2, ADDR_TT, target - fin, s_tt_rpm, (uint8_t)s_tt_acc, 0u);
        DelayMs(TT_WaitMs(delta - fin, s_tt_rpm));

        Pd42_MoveAbs(USART2, ADDR_TT, target, s_tt_fin_rpm, (uint8_t)s_tt_acc, 0u);
        DelayMs(TT_WaitMs(fin, s_tt_fin_rpm));
    }
    else
    {
        Pd42_MoveAbs(USART2, ADDR_TT, target, s_tt_rpm, (uint8_t)s_tt_acc, 0u);
        DelayMs(TT_WaitMs(delta, s_tt_rpm));
    }

    Led_Off();

    s_tt_cnt = target;
    s_slot   = n;
}

/* d > 0 正转 d 格, d < 0 反转 d 格; 自动绕回 0~5 (每格都是绝对定位) */
static void TT_MoveSlots(int32_t d)
{
#if (TURNTABLE_PULSE == 1)
    int32_t num;
    int32_t step;

    if (d == 0) { return; }

    num  = s_tt_rem + d * (int32_t)TT_PULSES_PER_REV;
    step = (num >= 0) ? ((num + 3) / 6) : ((num - 3) / 6);
    s_tt_rem = num - step * 6;

    Led_On();
    TT_MovePulses(step);
    Led_Off();

    s_slot = (s_slot + d) % 6;
    if (s_slot < 0) { s_slot += 6; }
#else
    int32_t ns;

    if (d == 0) { return; }

    ns = s_slot + d;
    while (ns < 0) { ns += 6; }
    while (ns > 5) { ns -= 6; }
    TT_GotoSlot(ns);
#endif
}

/* ============ 5b. 三路舵机 (PCA9685, I2C: PB6=SCL / PB7=SDA) ============ */
/* 信号输出: PCA9685 的 CH0 / CH1 / CH2 (由 I2C 写寄存器产生脉冲, 不占定时器)
 *   CH0 = 上层旋转    CH1 = 中间升降    CH2 = 下层夹爪
 * 原 TIM3(PA6/PA7/PB0) 已释放, 引脚空出来了
 *
 * 标准航模舵机的定义(唯一可信的约定):
 *   帧周期 20ms (50Hz), 每帧一个 500~2500us 的正脉冲, 高电平宽度决定指令
 *   180° 定位舵机 : 脉宽 -> 角度    1000us≈0°, 1500us≈90°, 2000us≈180°
 *   360° 连续旋转 : 脉宽 -> 转速/方向  1500us≈停止, 离 1500 越远越快, 过 1500 换向
 *                   它不是定位器件, 给"角度"没有意义, 只能给"速度"
 *   脉宽 0        : 该路不发脉冲 -> 舵机收不到信号 -> 线圈不出力
 *
 * 本模块只做"脉宽 -> 引脚"一件事; 360° 的真实停止点(很多颗不是准 1500)、
 * 死区、速度档、180° 的角度换算, 全部在相机端做, 所以调参不用再烧 STM32。
 * 注意: 用舵机时 TURNTABLE_PULSE 必须为 0, 否则 TIM3 被转盘脉冲占用 */

#define SV_N        3u
#define SV_MIN_US   500u
#define SV_MAX_US   2500u
#define SV_SLEW     2u          /* 斜坡: 每毫秒最多改 2us (=2000us/s) */

/* 上电时给 CH2(升降 180° 舵机) 的保持脉宽: 180° 舵机没有脉冲不出力, 升降臂会掉;
 * CH1/CH3 上电仍不发脉冲. 若你的升降中位不在 1500, 改这个数 */
#define SV_BOOT_US2 1500u

static uint16_t s_sv_cur[SV_N]; /* 当前实际输出(us), 0 = 无脉冲 */
static uint16_t s_sv_tgt[SV_N]; /* 目标输出(us),   0 = 无脉冲 */

/* ---- 软件 I2C (PB6=SCL, PB7=SDA, 开漏输出) ---- */
#define I2C_PORT      GPIOB
#define I2C_SCL_PIN   GPIO_Pin_6
#define I2C_SDA_PIN   GPIO_Pin_7
#define PCA_ADDR      0x40u          /* PCA9685 默认地址 */

/* I2C 是"主循环 + 1ms 定时中断"两处都会用的共享总线, 必须互斥:
 * 主循环做传输时临时关掉 TIM4 中断, 否则中断里的舵机刷新会把帧插进来 -> 串帧 */
static void I2C_Lock(void)
{
    TIM_ITConfig(TIM4, TIM_IT_Update, DISABLE);
}

static void I2C_Unlock(void)
{
    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);
}

static void I2C_Delay(void)
{
    volatile uint32_t i;
    for (i = 0u; i < 20u; i++) { }
}

static void I2C_InitPins(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    g.GPIO_Pin   = I2C_SCL_PIN | I2C_SDA_PIN;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_Mode  = GPIO_Mode_Out_OD;
    GPIO_Init(I2C_PORT, &g);
    GPIO_SetBits(I2C_PORT, I2C_SCL_PIN | I2C_SDA_PIN);
}

static void I2C_Scl(uint8_t v)
{
    if (v != 0u) { GPIO_SetBits(I2C_PORT, I2C_SCL_PIN); }
    else         { GPIO_ResetBits(I2C_PORT, I2C_SCL_PIN); }
}

static void I2C_Sda(uint8_t v)
{
    if (v != 0u) { GPIO_SetBits(I2C_PORT, I2C_SDA_PIN); }
    else         { GPIO_ResetBits(I2C_PORT, I2C_SDA_PIN); }
}

static uint8_t I2C_SdaRead(void)
{
    return (GPIO_ReadInputDataBit(I2C_PORT, I2C_SDA_PIN) != 0u) ? 1u : 0u;
}

static void I2C_Start(void)
{
    I2C_Sda(1u); I2C_Delay();
    I2C_Scl(1u); I2C_Delay();
    I2C_Sda(0u); I2C_Delay();
    I2C_Scl(0u); I2C_Delay();
}

static void I2C_Stop(void)
{
    I2C_Sda(0u); I2C_Delay();
    I2C_Scl(1u); I2C_Delay();
    I2C_Sda(1u); I2C_Delay();
}

/* 返回 0 = 收到应答 */
static uint8_t I2C_WriteByte(uint8_t b)
{
    uint8_t i;
    uint8_t ack;

    for (i = 0u; i < 8u; i++)
    {
        I2C_Sda((uint8_t)(((b & 0x80u) != 0u) ? 1u : 0u));
        I2C_Delay();
        I2C_Scl(1u); I2C_Delay();
        I2C_Scl(0u); I2C_Delay();
        b = (uint8_t)(b << 1);
    }

    I2C_Sda(1u); I2C_Delay();
    I2C_Scl(1u); I2C_Delay();
    ack = I2C_SdaRead();
    I2C_Scl(0u); I2C_Delay();

    return ack;
}

static uint8_t I2C_ReadByte(uint8_t ack)
{
    uint8_t i;
    uint8_t b = 0u;

    I2C_Sda(1u);
    for (i = 0u; i < 8u; i++)
    {
        I2C_Delay();
        I2C_Scl(1u); I2C_Delay();
        b = (uint8_t)(b << 1);
        if (I2C_SdaRead() != 0u) { b = (uint8_t)(b | 1u); }
        I2C_Scl(0u);
    }

    I2C_Sda((ack != 0u) ? 0u : 1u);     /* 0 = 应答(还要继续读) */
    I2C_Delay(); I2C_Scl(1u); I2C_Delay();
    I2C_Scl(0u); I2C_Delay();
    I2C_Sda(1u);

    return b;
}

static void Pca_Write(uint8_t reg, uint8_t val)
{
    I2C_Lock();
    I2C_Start();
    I2C_WriteByte((uint8_t)(PCA_ADDR << 1));
    I2C_WriteByte(reg);
    I2C_WriteByte(val);
    I2C_Stop();
    I2C_Unlock();
}

/* 读一个寄存器; 返回 0 表示没有应答(没接板子/线错/地址错) */
static uint8_t Pca_Read(uint8_t reg, uint8_t *out)
{
    uint8_t ok = 0u;

    I2C_Lock();
    I2C_Start();
    if (I2C_WriteByte((uint8_t)(PCA_ADDR << 1)) == 0u)
    {
        I2C_WriteByte(reg);
        I2C_Start();
        if (I2C_WriteByte((uint8_t)((PCA_ADDR << 1) | 1u)) == 0u)
        {
            *out = I2C_ReadByte(0u);
            ok = 1u;
        }
    }
    I2C_Stop();
    I2C_Unlock();

    return ok;
}

/* 一路输出: us=0 表示关掉这一路脉冲(PCA9685 的 FULL-OFF 位)
 * 一次事务写 4 个寄存器(靠 MODE1 的自动递增), 比 4 次事务快 4 倍 */
static uint32_t s_pca_scale = 1067u;   /* 脉宽比例校准(千分比): 实测板子周期 18.75ms -> 需要 x1.067 */

static void Pca_SetUs(uint8_t ch, uint16_t us)
{
    uint8_t  base;
    uint8_t  offl;
    uint8_t  offh;
    uint16_t off;

    if (ch > 15u) { return; }
    base = (uint8_t)(0x06u + 4u * ch);

    if (us == 0u)
    {
        offl = 0u;
        offh = 0x10u;                  /* bit4 = FULL OFF */
    }
    else
    {
        off = (uint16_t)((((uint64_t)us * 4096ull * (uint64_t)s_pca_scale) + 10000000ull) / 20000000ull);
        if (off > 4095u) { off = 4095u; }
        offl = (uint8_t)(off & 0xFFu);
        offh = (uint8_t)((off >> 8) & 0x0Fu);
    }

    I2C_Lock();
    I2C_Start();
    I2C_WriteByte((uint8_t)(PCA_ADDR << 1));
    I2C_WriteByte(base);               /* LEDn_ON_L */
    I2C_WriteByte(0u);                 /* ON_L  = 0 */
    I2C_WriteByte(0u);                 /* ON_H  = 0 */
    I2C_WriteByte(offl);               /* OFF_L */
    I2C_WriteByte(offh);               /* OFF_H */
    I2C_Stop();
    I2C_Unlock();
}

/* PCA9685 初始化: 50Hz, 自动递增, 唤醒 */
static void Pca_Init(void)
{
    I2C_InitPins();

    Pca_Write(0x00u, 0x10u);           /* MODE1: SLEEP=1 (写预分频前必须睡) */
    Pca_Write(0xFEu, 121u);            /* PRE_SCALE: 25MHz/(4096x50)-1 = 121 -> 50Hz */
    Pca_Write(0x00u, 0x20u);           /* MODE1: AI=1, 唤醒 */
    DelayMs(3u);                       /* 等内部振荡器稳定(>500us) */
}

static void Sv_Write(uint8_t ch, uint16_t us)
{
    s_sv_cur[ch] = us;
    Pca_SetUs(ch, us);
}

static void Servo_Init(void)
{
    uint8_t ch;

    Pca_Init();

    for (ch = 0u; ch < SV_N; ch++)
    {
        s_sv_cur[ch] = 0u;
        s_sv_tgt[ch] = 0u;
    }

    /* 上电默认: CH1(旋转)/CH3(夹爪) 不发脉冲; CH2(升降 180°) 立刻给保持位,
     * 否则升降舵机无脉冲不出力, 机械臂会掉下来 */
    s_sv_cur[1] = SV_BOOT_US2;
    s_sv_tgt[1] = SV_BOOT_US2;

    for (ch = 0u; ch < SV_N; ch++)
    {
        Pca_SetUs(ch, (ch == 1u) ? SV_BOOT_US2 : 0u);
    }
}

/* 设某一路的目标脉宽; us == 0 表示关掉这一路脉冲 */
static void Sv_Set(uint8_t ch, uint16_t us)
{
    if (ch >= SV_N) { return; }

    if (us != 0u)
    {
        if (us < SV_MIN_US) { us = SV_MIN_US; }
        if (us > SV_MAX_US) { us = SV_MAX_US; }
    }

    s_sv_tgt[ch] = us;
    if (us == 0u) { Sv_Write(ch, 0u); }     /* 关脉冲立即生效 */
}

/* 每 1ms 由 TIM4 中断调用: 输出按 SV_SLEW 逼近目标, 避免舵机猛跳抽动 */
void Sv_Tick(void)
{
    uint8_t ch;

    for (ch = 0u; ch < SV_N; ch++)
    {
        uint16_t cur = s_sv_cur[ch];
        uint16_t tgt = s_sv_tgt[ch];

        if (cur == tgt) { continue; }
        if (tgt == 0u)  { Sv_Write(ch, 0u); continue; }
        if (cur == 0u)  { Sv_Write(ch, tgt); continue; }

        if (tgt > cur)
        {
            cur = (uint16_t)(cur + SV_SLEW);
            if (cur > tgt) { cur = tgt; }
        }
        else
        {
            cur = (uint16_t)(cur - SV_SLEW);
            if (cur < tgt) { cur = tgt; }
        }
        Sv_Write(ch, cur);
    }
}

/* 回 "SV,<ch1>,<ch2>,<ch3>": 三路当前实际输出脉宽(0 = 无脉冲) */
static void ReplySv(void)
{
    char    buf[32];
    uint8_t i = 0u;
    uint8_t k;
    char    tmp[6];

    buf[i++] = 'S'; buf[i++] = 'V';
    for (k = 0u; k < SV_N; k++)
    {
        uint16_t v = s_sv_cur[k];
        uint8_t  m = 0u;

        do { tmp[m++] = (char)('0' + (v % 10u)); v /= 10u; } while (v > 0u);
        buf[i++] = ',';
        while (m > 0u) { buf[i++] = tmp[--m]; }
    }
    buf[i++] = '\n';
    buf[i]   = 0;
    Reply(buf);
}
/* ============================ 6. 运动控制 ============================ */

static int32_t s_x_cnt = 0;        /* X 位置(驱动器计数) */
static int32_t s_y_cnt = 0;        /* Y 位置(驱动器计数) */
static F1Jog    s_jog;             /* 连动状态(分段), 见 f103_logic.h */

static void JogStop(void);
static void JogAbort(void);
static uint8_t s_lim = 1u;         /* 1=软限位 ON(用下面的分轴范围) 0=OFF(+-LIM_FREE) */

/* 分轴软限位, 单位 0.1mm, 允许负值; 运行时可用 SL 指令改:
 *   SL,<xlo>,<xhi>,<ylo>,<yhi>     例: SL,0,250,-100,100 */
static int32_t s_xlo10 = 0;         /* X 下限 0mm */
static int32_t s_xhi10 = 1930;      /* X 上限 193.0mm (实测 0~193mm) */
static int32_t s_ylo10 = -500;      /* Y 下限 -50.0mm (实测 -5cm) */
static int32_t s_yhi10 = 900;       /* Y 上限 +90.0mm (实测 +9cm) */

/* 软限位上下界(单位: 驱动器计数) */
static int32_t LimXLo(void) { return s_lim ? (s_xlo10 * CNT_PER_MM10_X) : (-LIM_FREE_10 * CNT_PER_MM10_X); }
static int32_t LimXHi(void) { return s_lim ? (s_xhi10 * CNT_PER_MM10_X) : ( LIM_FREE_10 * CNT_PER_MM10_X); }
static int32_t LimYLo(void) { return s_lim ? (s_ylo10 * CNT_PER_MM10_Y) : (-LIM_FREE_10 * CNT_PER_MM10_Y); }
static int32_t LimYHi(void) { return s_lim ? (s_yhi10 * CNT_PER_MM10_Y) : ( LIM_FREE_10 * CNT_PER_MM10_Y); }

static uint8_t s_auto = 0u;        /* 0=手动 1=自动 */
static uint8_t s_estop = 0u;
/* 未对零锁定（2026-11-29 撞墙事故后加，见 docs/实机事故记录.md）：
 * 没有限位开关，上电/复位后记账 (0,0) 只是"复位时夹爪恰好在的位置"，不是零点标记。
 * ZH 之前拒绝 GX/GH（回 ERR,NOZERO），只允许点动去对零点标记；ZQ 查询（ZQ,0 / ZQ,1）。 */
static uint8_t s_homed = 0u;
static uint8_t s_link_lost = 0u;       /* 急停锁存 */

static void StopAll(void)
{
    JogAbort();
    Pd42_NoData(USART2, ADDR_X,  0xFCu);
    Pd42_NoData(USART3, ADDR_Y,  0xFCu);
#if (TURNTABLE_PULSE == 0)
    Pd42_NoData(USART2, ADDR_TT, 0xFCu);
#else
    TIM_Cmd(TIM3, DISABLE);
#endif
}

/* 解除刹车：StopAll 发的 0xFC 会让驱动器停在"刹车"状态，不发 0xFB 之后的运动指令都不执行，
 * 但本机记账照常累加（2026-11-30 标定时"按了移动键电机没转、坐标却变了"）。
 * 断联停机后收到第一条指令时调用，和 EN 发的是同一组指令。 */
static void ReleaseBrakes(void)
{
    Pd42_NoData(USART2, ADDR_X,  0xFBu);
    Pd42_NoData(USART3, ADDR_Y,  0xFBu);
#if (TURNTABLE_PULSE == 0)
    Pd42_NoData(USART2, ADDR_TT, 0xFBu);
#endif
}

/* 按"驱动器计数"走 XY, 指定速度/加减速, 阻塞到走完(等待时间含加减速斜坡) */
static void XY_MoveCntS(int32_t cx, int32_t cy, uint32_t rpm, uint8_t accel)
{
    uint32_t tx = 0u;
    uint32_t ty = 0u;
    uint32_t t;

    if (cx != 0)
    {
        tx = XyWaitMs(cx, rpm, accel);
        Pd42_MoveRel(USART2, ADDR_X, cx, rpm, accel);
    }
    if (cy != 0)
    {
        ty = XyWaitMs(cy, rpm, accel);
        Pd42_MoveRel(USART3, ADDR_Y, cy, rpm, accel);
    }

    t = (tx > ty) ? tx : ty;
    if (t != 0u)
    {
        Led_On();
        DelayMs(t + WAIT_MARGIN_MS);
        Led_Off();
    }
}

/* 默认速度版本 */
static void XY_MoveCnt(int32_t cx, int32_t cy)
{
    XY_MoveCntS(cx, cy, XY_RPM, (uint8_t)XY_ACCEL);
}

/* 连动的记账同步到 s_x_cnt / s_y_cnt */
static void JogSync(void)
{
    if (s_jog.axis == 0u) { s_x_cnt = s_jog.pos; }
    else                  { s_y_cnt = s_jog.pos; }
}

/* 主循环调用: 上一段走完就记账; 还按着就发下一段 */
static void JogTick(void)
{
    int32_t d;

    if (!f1_jog_busy(&s_jog)) { return; }

    d = f1_jog_poll(&s_jog, s_ms);
    JogSync();
    if (d != 0)
    {
        if (s_jog.axis == 0u) { Pd42_MoveRel(USART2, ADDR_X, d, JOG_RPM, (uint8_t)JOG_ACCEL); }
        else                  { Pd42_MoveRel(USART3, ADDR_Y, d, JOG_RPM, (uint8_t)JOG_ACCEL); }
        f1_jog_sent(&s_jog, d, s_ms,
                    XyWaitMs(d, JOG_RPM, (uint8_t)JOG_ACCEL) + JOG_GAP_MS);
    }
    if (f1_jog_busy(&s_jog)) { Led_On(); } else { Led_Off(); }
}

/* 松手 / 要发别的运动之前: 不刹车, 等正在走的那一段走完(最多一段 5mm), 记账准确 */
static void JogStop(void)
{
    if (!f1_jog_busy(&s_jog)) { return; }

    f1_jog_release(&s_jog);
    DelayMs(f1_jog_remaining_ms(&s_jog, s_ms));
    (void)f1_jog_poll(&s_jog, s_ms);
    JogSync();
    Led_Off();
}

/* 急停: 立即刹车, 被打断的那一段按时间占比估算(误差不超过一段) */
static void JogAbort(void)
{
    uint8_t ax;

    if (!f1_jog_busy(&s_jog)) { return; }

    ax = s_jog.axis;
    if (ax == 0u) { Pd42_NoData(USART2, ADDR_X, 0xFCu); }
    else          { Pd42_NoData(USART3, ADDR_Y, 0xFCu); }

    (void)f1_jog_abort(&s_jog, s_ms);
    JogSync();

    /* 0xFC 会让驱动器停在"刹车"状态, 不清掉下一次就不动; 0xFB 清除状态 */
    DelayMs(20u);
    if (ax == 0u) { Pd42_NoData(USART2, ADDR_X, 0xFBu); }
    else          { Pd42_NoData(USART3, ADDR_Y, 0xFBu); }
    Led_Off();
}
/* ============================ 7. 指令解析 ============================ */

static int32_t ParseInt(const char **pp)
{
    const char *s = *pp;
    int32_t v = 0;
    uint8_t neg = 0u;

    while (*s == ' ') { s++; }
    if ((*s == '+') || (*s == '-'))
    {
        neg = (uint8_t)(*s == '-');
        s++;
    }
    while ((*s >= '0') && (*s <= '9'))
    {
        v = v * 10 + (*s - '0');
        s++;
    }
    *pp = s;
    return neg ? -v : v;
}

static void ReplyPos(void)
{
    char    buf[40];
    uint8_t i = 0u;
    uint8_t k;
    int32_t vals[3];
    uint8_t n;

    vals[0] = s_x_cnt / CNT_PER_MM10_X;
    vals[1] = s_y_cnt / CNT_PER_MM10_Y;
    vals[2] = s_slot;

    buf[i++] = 'P'; buf[i++] = 'O'; buf[i++] = 'S';

    for (n = 0u; n < 3u; n++)
    {
        int32_t t = vals[n];
        char    tmp[12];
        uint8_t m = 0u;

        buf[i++] = (n == 0u) ? ',' : ',';
        if (t < 0) { buf[i++] = '-'; t = -t; }
        do {
            tmp[m++] = (char)('0' + (t % 10));
            t /= 10;
        } while ((t > 0) && (m < 11u));
        for (k = m; k > 0u; k--)
        {
            buf[i++] = tmp[k - 1u];
        }
    }
    buf[i++] = '\n';
    buf[i]   = 0;
    Reply(buf);
}

/* 走到 X/Y 的指定记账位置(计数).
 * 用"相对移动 + 方向字节", 不用 0xF2 绝对位置: 实测驱动器把绝对位置当【无符号】,
 * 目标为负数时会变成 42 亿的巨值 -> 一直转不停 (转盘反向就是这个坑).
 * 相对移动的终点由驱动器闭环保证, 精度一样. */
static void GoAbsCnt(int32_t cx, int32_t cy)
{
    int32_t  dx;
    int32_t  dy;
    uint32_t tx = 0u;
    uint32_t ty = 0u;
    uint32_t t;

    dx = cx - s_x_cnt;
    dy = cy - s_y_cnt;

    if (dx != 0)
    {
        tx = XyWaitMs(dx, XY_RPM, (uint8_t)XY_ACCEL);
        Pd42_MoveRel(USART2, ADDR_X, dx, XY_RPM, (uint8_t)XY_ACCEL);
    }
    if (dy != 0)
    {
        ty = XyWaitMs(dy, XY_RPM, (uint8_t)XY_ACCEL);
        Pd42_MoveRel(USART3, ADDR_Y, dy, XY_RPM, (uint8_t)XY_ACCEL);
    }

    t = (tx > ty) ? tx : ty;
    if (t != 0u)
    {
        Led_On();
        DelayMs(t + WAIT_MARGIN_MS);
        Led_Off();
    }

    s_x_cnt = cx;
    s_y_cnt = cy;
}


static void Handle(char *line)
{
    const char *p;

    if (strcmp(line, "?") == 0)
    {
        Reply("READY\n");
        return;
    }

    if (s_estop != 0u)
    {
        if ((strcmp(line, "MD") == 0) || (strcmp(line, "md") == 0) ||
            (strcmp(line, "EN") == 0) || (strcmp(line, "en") == 0))
        {
            s_estop = 0u;
            Pd42_NoData(USART2, ADDR_X,  0xFBu);   /* 清刹车/堵转/失能, 不发 0xFA(会使驱动器显示异常) */
            Pd42_NoData(USART3, ADDR_Y,  0xFBu);
#if (TURNTABLE_PULSE == 0)
            Pd42_NoData(USART2, ADDR_TT, 0xFBu);
#endif
            Reply("OK\n");
        }

        else if ((strcmp(line, "PS") == 0) || (strcmp(line, "ps") == 0))
        {
            ReplyPos();
        }
        else
        {
            Reply("ERR\n");
        }
        return;
    }

    /* 查询 */
    if ((strcmp(line, "PS") == 0) || (strcmp(line, "ps") == 0))
    {
        ReplyPos();
        return;
    }
    if (strcmp(line, "?") == 0)
    {
        Reply("READY\n");
        return;
    }
    /* WK,<千分比>: X/Y 等待时间里加减速斜坡的比例(默认 1000, 0 = 不算斜坡, 与原固件相同)
     * WK? 查询 -> WK,<千分比>. 实测发现 DONE 早于实际停稳就调大, 见烧录说明 */
    if (((line[0] == 'W') || (line[0] == 'w')) && ((line[1] == 'K') || (line[1] == 'k')))
    {
        int32_t v;
        char    buf[16];
        uint8_t k = 0u;
        char    tmp[6];
        uint8_t m = 0u;
        uint32_t sc;

        if (line[2] == '?')
        {
            sc = s_ramp_scale;
            buf[k++] = 'W'; buf[k++] = 'K'; buf[k++] = ',';
            do { tmp[m++] = (char)('0' + (sc % 10u)); sc /= 10u; } while (sc > 0u);
            while (m > 0u) { buf[k++] = tmp[--m]; }
            buf[k++] = '\n'; buf[k] = 0;
            Reply(buf);
            return;
        }
        p = line + 2;
        while (*p == ',') { p++; }
        v = ParseInt(&p);
        if ((v < 0) || (v > 5000)) { Reply("ERR\n"); return; }
        s_ramp_scale = (uint32_t)v;
        Reply("OK\n");
        return;
    }

    /* 软限位开关: LM0 关(可自由挪到角上) / LM1 开 / LM? 查询 */
    if (((line[0] == 'L') || (line[0] == 'l')) && ((line[1] == 'M') || (line[1] == 'm')))
    {
        if (line[2] == '0') { s_lim = 0u; Reply("OK\n"); return; }
        if (line[2] == '1') { s_lim = 1u; Reply("OK\n"); return; }
        Reply(s_lim ? "LM1\n" : "LM0\n");
        return;
    }

    /* 设分轴软限位: SL,<xlo>,<xhi>,<ylo>,<yhi>   单位 0.1mm, 允许负值
     * 例: SL,0,250,-100,100   -> X 0~25.0mm, Y -10.0~10.0mm */
    if (((line[0] == 'S') || (line[0] == 's')) && ((line[1] == 'L') || (line[1] == 'l')))
    {
        int32_t a;
        int32_t b;
        int32_t c;
        int32_t e;

        p = line + 2;
        while (*p == ',') { p++; }
        a = ParseInt(&p);
        while (*p == ',') { p++; }
        b = ParseInt(&p);
        while (*p == ',') { p++; }
        c = ParseInt(&p);
        while (*p == ',') { p++; }
        e = ParseInt(&p);

        if ((a >= b) || (c >= e)) { Reply("ERR\n"); return; }
        if ((a < -(int32_t)LIM_FREE_10) || (b > (int32_t)LIM_FREE_10) ||
            (c < -(int32_t)LIM_FREE_10) || (e > (int32_t)LIM_FREE_10)) { Reply("ERR\n"); return; }

        s_xlo10 = a;
        s_xhi10 = b;
        s_ylo10 = c;
        s_yhi10 = e;
        Reply("OK\n");
        return;
    }
    if ((strcmp(line, "MD") == 0) || (strcmp(line, "md") == 0))
    {
        s_auto = 0u;
        Reply("OK\n");
        return;
    }
    if ((strcmp(line, "AT") == 0) || (strcmp(line, "at") == 0))
    {
        s_auto = 1u;
        Reply("OK\n");
        return;
    }
    /* EN: 重新清状态 + 使能三台驱动器(异常/掉使能后不用断电, 相机上点 ENABLE 即可) */
    if ((strcmp(line, "EN") == 0) || (strcmp(line, "en") == 0))
    {
        ReleaseBrakes();
        s_estop = 0u;
        Reply("OK\n");
        return;
    }


    if ((strcmp(line, "ST") == 0) || (strcmp(line, "st") == 0))
    {
        StopAll();
        s_estop = 1u;
        Reply("OK\n");
        return;
    }
    if ((strcmp(line, "ZQ") == 0) || (strcmp(line, "zq") == 0))
    {
        Reply(s_homed ? "ZQ,1\n" : "ZQ,0\n");
        return;
    }
    if ((strcmp(line, "ZH") == 0) || (strcmp(line, "zh") == 0))
    {
        JogStop();
        s_homed = 1u;
        s_x_cnt = 0;
        s_y_cnt = 0;
        s_slot = 0;
        s_tt_cnt = 0;
        Pd42_NoData(USART2, ADDR_TT, 0xF8u);   /* 转盘绝对位置清零 */
        Pd42_NoData(USART2, ADDR_X, 0xF8u);      /* 驱动器位置清零 */
        Pd42_NoData(USART3, ADDR_Y, 0xF8u);
        Reply("OK\n");
        return;
    }
    /* GX,<x10>,<y10>: 走绝对坐标, 单位 0.1mm (视觉/上位机用). 例: GX,1250,830
     *   - 速度/加减速与手动点动完全相同
     *   - 软限位开启时超范围回 ERR, 不发起运动
     *   - 到点回 DONE; 结束后记账 = 目标(顺带校准漂移) */
    if (((line[0] == 'G') || (line[0] == 'g')) &&
        ((line[1] == 'X') || (line[1] == 'x')))
    {
        int32_t x10;
        int32_t y10;
        int32_t cx;
        int32_t cy;

        p = line + 2;
        while (*p == ',') { p++; }
        if (!(((*p >= 0x30) && (*p <= 0x39)) || (*p == 0x2D) || (*p == 0x2B))) { Reply("ERR\n"); return; }
        x10 = ParseInt(&p);
        while (*p == ',') { p++; }
        if (!(((*p >= 0x30) && (*p <= 0x39)) || (*p == 0x2D) || (*p == 0x2B))) { Reply("ERR\n"); return; }
        y10 = ParseInt(&p);

        cx = x10 * CNT_PER_MM10_X;
        cy = y10 * CNT_PER_MM10_Y;

        if (s_homed == 0u)
        {
            Reply("ERR,NOZERO\n");
            return;
        }
        if ((cx < LimXLo()) || (cx > LimXHi()) ||
            (cy < LimYLo()) || (cy > LimYHi()))
        {
            Reply("ERR\n");
            return;
        }

        JogStop();
        GoAbsCnt(cx, cy);
        Reply("DONE\n");
        return;
    }

    /* GH: 回零点(绝对位置 0) */
    if ((strcmp(line, "GH") == 0) || (strcmp(line, "gh") == 0))
    {
        if (s_homed == 0u)
        {
            Reply("ERR,NOZERO\n");
            return;
        }
        JogStop();
        GoAbsCnt(0, 0);
        Reply("DONE\n");
        return;
    }

    /* 运动类: 自动模式下一律拒绝 */
    if (s_auto != 0u)
    {
        Reply("ERR\n");
        return;
    }

    /* ===== 舵机: 纯脉宽桥 =====
     *   SP<ch>,<us>   设某一路脉宽(us); ch=1..3, us=0 表示关掉这一路脉冲
     *   SQ            查询三路当前实际脉宽
     *   SO            三路全部关脉冲
     *
     * 角度/速度/停止点/死区 的换算全在相机端(servo_remote App)里,
     * 这里只认"微秒", 所以以后调舵机参数不用再烧 STM32。
     * 注意: ST 是电机急停, 在本分支之前就已经处理掉了, 不会冲突 */
    /* IT: I2C 自检 —— 读 PCA9685 的 MODE1(0x00).
     * 正常应答: I2C,20 (唤醒+自动递增). 没应答说明 没接板/线错/没供电/地址不是0x40 */
    if ((strcmp(line, "IT") == 0) || (strcmp(line, "it") == 0))
    {
        uint8_t v = 0u;
        char    buf[10];
        uint8_t hi;
        uint8_t lo;

        if (Pca_Read(0x00u, &v) == 0u)
        {
            Reply("I2C,ERR\n");
            return;
        }

        hi = (uint8_t)((v >> 4) & 0x0Fu);
        lo = (uint8_t)(v & 0x0Fu);

        buf[0] = 'I'; buf[1] = '2'; buf[2] = 'C'; buf[3] = ',';
        buf[4] = (char)((hi < 10u) ? ('0' + hi) : ('A' + (hi - 10u)));
        buf[5] = (char)((lo < 10u) ? ('0' + lo) : ('A' + (lo - 10u)));
        buf[6] = '\n'; buf[7] = 0;
        Reply(buf);
        return;
    }

    /* PK,<千分比>: 脉宽比例校准. 默认 1067 (实测板子周期 18.75ms)
     *   调法: 发 SP1,1500, 若舵机仍慢慢转, 就往大/小调这个数, 直到完全停住 */
    /* 原固件这里用 strcmp(line,"PK"), 带参数的 "PK,1067" 永远对不上 -> 回 ERR; 改成前缀匹配 */
    if (((line[0] == 'P') || (line[0] == 'p')) && ((line[1] == 'K') || (line[1] == 'k')))
    {
        int32_t v;
        p = line + 2;
        while (*p == ',') { p++; }
        v = ParseInt(&p);
        if ((v < 500) || (v > 2000)) { Reply("ERR\n"); return; }
        s_pca_scale = (uint32_t)v;
        Pca_SetUs(0u, s_sv_cur[0]);
        Pca_SetUs(1u, s_sv_cur[1]);
        Pca_SetUs(2u, s_sv_cur[2]);
        Reply("OK\n");
        return;
    }

    /* PG: 回读板子状态 -> PCA,<MODE1 十六进制>,<预分频>,<比例> */
    if ((strcmp(line, "PG") == 0) || (strcmp(line, "pg") == 0))
    {
        uint8_t m1 = 0u;
        uint8_t ps = 0u;
        char    buf[24];
        uint8_t hi;
        uint8_t lo;
        uint8_t i2 = 0u;
        uint8_t k3;
        char    d3[5];

        if (Pca_Read(0x00u, &m1) == 0u) { Reply("PCA,ERR\n"); return; }
        Pca_Read(0xFEu, &ps);

        buf[i2++] = 'P'; buf[i2++] = 'C'; buf[i2++] = 'A'; buf[i2++] = ',';
        hi = (uint8_t)((m1 >> 4) & 0x0Fu);
        lo = (uint8_t)(m1 & 0x0Fu);
        buf[i2++] = (char)((hi < 10u) ? ('0' + hi) : ('A' + (hi - 10u)));
        buf[i2++] = (char)((lo < 10u) ? ('0' + lo) : ('A' + (lo - 10u)));
        buf[i2++] = ',';

        k3 = 0u;
        if (ps == 0u) { d3[k3++] = '0'; }
        while (ps > 0u) { d3[k3++] = (char)('0' + (ps % 10u)); ps = (uint8_t)(ps / 10u); }
        while (k3 > 0u) { buf[i2++] = d3[--k3]; }
        buf[i2++] = ',';

        k3 = 0u;
        {
            uint32_t sc = s_pca_scale;
            if (sc == 0u) { d3[k3++] = '0'; }
            while (sc > 0u) { d3[k3++] = (char)('0' + (sc % 10u)); sc /= 10u; }
            while (k3 > 0u) { buf[i2++] = d3[--k3]; }
        }
        buf[i2++] = '\n';
        buf[i2]   = 0;
        Reply(buf);
        return;
    }

    if ((line[0] == 'S') || (line[0] == 's'))
    {
        if ((line[1] == 'P') || (line[1] == 'p'))
        {
            uint8_t ch;
            int32_t us;

            if ((line[2] < '1') || (line[2] > '3')) { Reply("ERR\n"); return; }
            ch = (uint8_t)(line[2] - '1');

            p = line + 3;
            while (*p == ',') { p++; }
            us = ParseInt(&p);

            if (us < 0) { us = 0; }
            if ((us > 0) && (us < (int32_t)SV_MIN_US)) { us = (int32_t)SV_MIN_US; }
            if (us > (int32_t)SV_MAX_US) { us = (int32_t)SV_MAX_US; }

            Sv_Set(ch, (uint16_t)us);
            Reply("OK\n");
            return;
        }
        if ((line[1] == 'Q') || (line[1] == 'q'))
        {
            ReplySv();
            return;
        }
        if ((line[1] == 'O') || (line[1] == 'o'))
        {
            Sv_Set(0u, 0u);
            Sv_Set(1u, 0u);
            Sv_Set(2u, 0u);
            Reply("OK\n");
            return;
        }
        Reply("ERR\n");
        return;
    }


    /* 连动: JGX+ / JGX- / JGY+ / JGY- 开始(分段走, 每段 JOG_CHUNK_10); JGS 松手
     * 松手不刹车: 当前这段走完就停, 位置按实际发出的计数记账 */
    if (((line[0] == 'J') || (line[0] == 'j')) &&
        ((line[1] == 'G') || (line[1] == 'g')))
    {
        uint8_t  ax;
        int8_t   sgn;
        int32_t  c10;

        if ((line[2] == 'S') || (line[2] == 's'))
        {
            f1_jog_release(&s_jog);
            Reply("OK\n");
            return;
        }

        if ((line[2] == 'X') || (line[2] == 'x'))      { ax = 0u; c10 = CNT_PER_MM10_X; }
        else if ((line[2] == 'Y') || (line[2] == 'y')) { ax = 1u; c10 = CNT_PER_MM10_Y; }
        else                                           { Reply("ERR\n"); return; }

        if      (line[3] == '+') { sgn = 1; }
        else if (line[3] == '-') { sgn = -1; }
        else                     { Reply("ERR\n"); return; }

        /* 同方向还按着: 不重启(App 按住时会续发) */
        if ((s_jog.active != 0u) && (s_jog.axis == ax) && (s_jog.dir == sgn))
        {
            Reply("OK\n");
            return;
        }

        JogStop();

        if (!f1_jog_start(&s_jog, ax, sgn,
                          (ax == 0u) ? s_x_cnt : s_y_cnt,
                          (ax == 0u) ? LimXLo() : LimYLo(),
                          (ax == 0u) ? LimXHi() : LimYHi(),
                          JOG_CHUNK_10 * c10))
        {
            Reply("ERR\n");
            return;
        }

        JogTick();                 /* 立即发第一段 */
        Reply("OK\n");
        return;
    }
    if ((line[0] == 'J') || (line[0] == 'j'))
    {
        int32_t d;
        int32_t cx;
        int32_t cy;
        int32_t nx;
        int32_t ny;

        p = line + 2;
        d = ParseInt(&p);

        if ((line[1] == 'X') || (line[1] == 'x'))
        {
            cx = d * CNT_PER_MM10_X;
            nx = s_x_cnt + cx;
        if ((nx < LimXLo()) || (nx > LimXHi())) { Reply("ERR\n"); return; }
            JogStop();
            XY_MoveCnt(cx, 0);
            s_x_cnt = nx;
        }
        else if ((line[1] == 'Y') || (line[1] == 'y'))
        {
            cy = d * CNT_PER_MM10_Y;
            ny = s_y_cnt + cy;
        if ((ny < LimYLo()) || (ny > LimYHi())) { Reply("ERR\n"); return; }
            JogStop();
            XY_MoveCnt(0, cy);
            s_y_cnt = ny;
        }
        else
        {
            Reply("ERR\n");
            return;
        }
        Reply("DONE\n");
        return;
    }

    /* TP,<rpm>,<accel>: 设转盘巡航速度/加减速档 (运行时可调, 不保存)
     * TG,<fin_cnt>,<fin_rpm>: 设两段式的"最后一段距离"和"慢速" (fin_cnt=0 表示不分段) */
    if (((line[0] == 'T') || (line[0] == 't')) &&
        ((line[1] == 'P') || (line[1] == 'p')))
    {
        int32_t a;
        int32_t b;

        p = line + 2;
        while (*p == ',') { p++; }
        a = ParseInt(&p);
        while (*p == ',') { p++; }
        b = ParseInt(&p);

        if ((a < 1) || (a > 200) || (b < 1) || (b > 255)) { Reply("ERR\n"); return; }

        s_tt_rpm = (uint32_t)a;
        s_tt_acc = (uint32_t)b;
        Reply("OK\n");
        return;
    }

    if (((line[0] == 'T') || (line[0] == 't')) &&
        ((line[1] == 'G') || (line[1] == 'g')))
    {
        int32_t a;
        int32_t b;

        p = line + 2;
        while (*p == ',') { p++; }
        a = ParseInt(&p);
        while (*p == ',') { p++; }
        b = ParseInt(&p);

        if ((a < 0) || (a > 8000) || (b < 1) || (b > 100)) { Reply("ERR\n"); return; }

        s_tt_fin_cnt = a;
        s_tt_fin_rpm = (uint32_t)b;
        Reply("OK\n");
        return;
    }

    if ((line[0] == 'R') || (line[0] == 'r'))
    {
        int32_t d;

        p = line + 2;
        d = ParseInt(&p);
        if ((d != 1) && (d != -1)) { Reply("ERR\n"); return; }

        TT_MoveSlots(d);
        Reply("DONE\n");
        return;
    }

    if ((line[0] == 'T') || (line[0] == 't'))
    {
        int32_t slot;

        p = line + 2;
        slot = ParseInt(&p);
        if ((slot < 0) || (slot > 5)) { Reply("ERR\n"); return; }

        TT_GotoSlot(slot);
        Reply("DONE\n");
        return;
    }

    Reply("ERR\n");
}

/* ============================== 8. main ============================== */

int main(void)
{
    char        line[64];
    uint8_t     len = 0u;
    uint8_t     bad = 0u;          /* 本行超长或含 NUL: 一定不是合法指令 */
    int16_t     c;
    uint32_t    last_cmd;
    uint8_t     i;
    F1QuietGate gate;

    Tick_Init();
    Led_Init();
    Uart_InitAll();
    Servo_Init();
#if (TURNTABLE_PULSE == 1)
    TT_Init();
#endif
    f1_jog_init(&s_jog);
    f1_gate_init(&gate);

    /* 上电不给驱动器发任何帧!
     * 原因(实测): 帧发早了会被驱动器的自检丢掉 -> 停在"刹车"; 发晚了(等 600ms 后连发)
     * 反而会让它跳到"异常". 所以干脆不碰: 它自己怎么初始化就怎么显示,
     * 第一条运动指令(0xF3/0xF2)会自动解刹并使能 —— 这是已验证的行为. */

    /* 开机闪 3 下 */
    for (i = 0u; i < 3u; i++)
    {
        Led_On();  DelayMs(120u);
        Led_Off(); DelayMs(120u);
    }

    /* 2026-11-29 改: 上电不再发 READY, 串口保持静默.
     * USART1 同时是 MaixCAM 的 U-Boot/内核控制台: STM32 先上电时, 任何回包都可能打断 U-Boot 自动启动.
     * 收到第一条合法指令(如心跳 "?")才开始回包; 3 秒没有合法指令就重新静默(MaixCAM 可能重启了).
     * 静默期间的非法行(开机日志)直接丢弃, 既不执行也不回 ERR. */

    last_cmd = s_ms;

    while (1)
    {
        c = Rx_Get();

        if (c >= 0)
        {
            if ((c == '\n') || (c == '\r'))
            {
                if ((len > 0u) || (bad != 0u))
                {
                    line[len] = 0;
                    if (bad != 0u)
                    {
                        if (gate.quiet == 0u) { Reply("ERR\n"); }
                    }
                    else if (f1_gate_line(&gate, line, s_ms) == F1_LINE_HANDLE)
                    {
                        if ((s_link_lost != 0u) && (s_estop == 0u))
                        {
                            ReleaseBrakes();   /* 断联停机发过 0xFC，恢复时必须解除 */
                        }
                        Handle(line);
                        last_cmd = s_ms;
                        s_link_lost = 0u;
                    }
                    len = 0u;
                    bad = 0u;
                }
            }
            else if (c == 0)
            {
                bad = 1u;
            }
            else if (len < (uint8_t)(sizeof(line) - 1u))
            {
                line[len++] = (char)c;
            }
            else
            {
                bad = 1u;
            }
            continue;
        }

        /* 手动模式下 3 秒没有指令 -> 停机保护(沿用原固件; 连动先走完当前段再停) */
        if (f1_link_should_stop(s_auto, s_estop, s_link_lost, s_ms, last_cmd))
        {
            JogStop();
            StopAll();
            s_link_lost = 1u;      /* 只停机, 不锁死: 下一条指令自动恢复 */
        }

        f1_gate_tick(&gate, s_ms);
        JogTick();                 /* 连动: 上一段走完就记账并发下一段 */

        DelayMs(1u);
    }
}
