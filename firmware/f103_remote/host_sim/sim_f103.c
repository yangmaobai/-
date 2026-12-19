/*
 * 主机仿真：在电脑上把加固版 f103_remote 的整个主循环跑起来（不是只测纯逻辑）。
 *   - 一个线程跑固件 main()，一个线程模拟 TIM4 的 1 ms 中断（加速 20 倍），
 *     测试线程往 USART1 中断里灌字节（模拟 MaixCAM），并记录 USART1/2/3 发出的每个字节。
 *   - USART2/3 上的字节按 PD42S1 帧（C5 地址 功能码 数据 校验 5C）解析，用来核对发给驱动器的计数。
 *
 * 编译运行（Linux）：
 *   gcc -std=gnu11 -O1 -pthread -Wall -Wextra -Werror -Ifirmware/f103_remote/host_sim -Ifirmware/f103_remote \
 *       -Dmain=fw_main firmware/f103_remote/host_sim/sim_f103.c firmware/f103_remote/f103_logic.c -o /tmp/sim && /tmp/sim
 */
#include "../f103_remote_main.c"

#undef main
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

GPIO_TypeDef  sim_gpio[3];
USART_TypeDef sim_usart[3];
TIM_TypeDef   sim_tim[2];

static pthread_mutex_t g_irq = PTHREAD_MUTEX_INITIALIZER;   /* 中断之间互斥 */
static pthread_mutex_t g_log = PTHREAD_MUTEX_INITIALIZER;
static volatile int g_tim4_it = 0;
static volatile int g_tim4_on = 0;
static volatile int g_rx_byte = -1;

#define LOG_MAX 200000
static uint8_t  g_tx[3][LOG_MAX];
static uint32_t g_tx_ms[3][LOG_MAX];
static volatile int g_tx_n[3];

static int fail = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fail++; } } while (0)

/* ---------------- 假外设 ---------------- */
void RCC_APB2PeriphClockCmd(uint32_t p, FunctionalState s) { (void)p; (void)s; }
void RCC_APB1PeriphClockCmd(uint32_t p, FunctionalState s) { (void)p; (void)s; }
void GPIO_Init(GPIO_TypeDef *g, GPIO_InitTypeDef *i) { (void)g; (void)i; }
void GPIO_SetBits(GPIO_TypeDef *g, uint16_t pin) { (void)g; (void)pin; }
void GPIO_ResetBits(GPIO_TypeDef *g, uint16_t pin) { (void)g; (void)pin; }
void GPIO_WriteBit(GPIO_TypeDef *g, uint16_t pin, BitAction v) { (void)g; (void)pin; (void)v; }
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *g, uint16_t pin) { (void)g; (void)pin; return 0u; }  /* I2C 一律应答 */
void NVIC_Init(NVIC_InitTypeDef *n) { (void)n; }
void TIM_TimeBaseInit(TIM_TypeDef *t, TIM_TimeBaseInitTypeDef *i) { (void)t; (void)i; }
void TIM_ClearFlag(TIM_TypeDef *t, uint16_t f) { (void)t; (void)f; }
void TIM_ITConfig(TIM_TypeDef *t, uint16_t it, FunctionalState s) { (void)it; if (t == TIM4) { g_tim4_it = (s == ENABLE); } }
void TIM_Cmd(TIM_TypeDef *t, FunctionalState s) { if (t == TIM4) { g_tim4_on = (s == ENABLE); } }
ITStatus TIM_GetITStatus(TIM_TypeDef *t, uint16_t it) { (void)t; (void)it; return SET; }
void TIM_ClearITPendingBit(TIM_TypeDef *t, uint16_t it) { (void)t; (void)it; }
FlagStatus TIM_GetFlagStatus(TIM_TypeDef *t, uint16_t f) { (void)t; (void)f; return SET; }
void TIM_SetCounter(TIM_TypeDef *t, uint16_t c) { (void)t; (void)c; }
void TIM_OC1Init(TIM_TypeDef *t, TIM_OCInitTypeDef *o) { (void)t; (void)o; }
void TIM_OC1PreloadConfig(TIM_TypeDef *t, uint16_t p) { (void)t; (void)p; }
void TIM_ARRPreloadConfig(TIM_TypeDef *t, FunctionalState s) { (void)t; (void)s; }
void USART_Init(USART_TypeDef *u, USART_InitTypeDef *i) { (void)u; (void)i; }
void USART_ITConfig(USART_TypeDef *u, uint16_t it, FunctionalState s) { (void)u; (void)it; (void)s; }
void USART_Cmd(USART_TypeDef *u, FunctionalState s) { (void)u; (void)s; }
FlagStatus USART_GetFlagStatus(USART_TypeDef *u, uint16_t f) { (void)u; (void)f; return SET; }
void USART_SendData(USART_TypeDef *u, uint16_t d)
{
    int k = (int)(u - sim_usart);
    pthread_mutex_lock(&g_log);
    if (g_tx_n[k] < LOG_MAX) { g_tx[k][g_tx_n[k]] = (uint8_t)d; g_tx_ms[k][g_tx_n[k]] = s_ms; g_tx_n[k]++; }
    pthread_mutex_unlock(&g_log);
}
ITStatus USART_GetITStatus(USART_TypeDef *u, uint16_t it) { (void)it; return (u == USART1 && g_rx_byte >= 0) ? SET : RESET; }
uint16_t USART_ReceiveData(USART_TypeDef *u) { (void)u; return (uint16_t)g_rx_byte; }
void USART_ClearITPendingBit(USART_TypeDef *u, uint16_t it) { (void)u; (void)it; g_rx_byte = -1; }

/* ---------------- 线程 ---------------- */
static void sleep_us(long us) { struct timespec ts = { 0, us * 1000L }; nanosleep(&ts, NULL); }

static void *fw_thread(void *arg) { (void)arg; fw_main(); return NULL; }

static void *tick_thread(void *arg)
{
    (void)arg;
    for (;;)
    {
        sleep_us(50);                     /* 50 us 真实时间 = 1 ms 固件时间 */
        if (g_tim4_on && g_tim4_it)
        {
            pthread_mutex_lock(&g_irq);
            TIM4_IRQHandler();
            pthread_mutex_unlock(&g_irq);
        }
    }
    return NULL;
}

static void wait_ms(uint32_t n)
{
    uint32_t t0 = s_ms;
    while ((uint32_t)(s_ms - t0) < n) { sleep_us(20); }
}

static void send_line(const char *s)
{
    for (;; s++)
    {
        int c = (*s != '\0') ? (unsigned char)*s : '\n';
        pthread_mutex_lock(&g_irq);
        g_rx_byte = c;
        USART1_IRQHandler();
        pthread_mutex_unlock(&g_irq);
        sleep_us(10);
        if (*s == '\0') { break; }
    }
}

/* USART1 从第 from 个字节开始的输出，拼成字符串 */
static void tx1_text(int from, char *out, size_t cap)
{
    int n = g_tx_n[0], i;
    size_t k = 0u;
    for (i = from; (i < n) && (k + 1u < cap); i++) { out[k++] = (char)g_tx[0][i]; }
    out[k] = '\0';
}

/* 等 USART1 出现 want（从 from 开始），返回出现时刻；超时返回 0xFFFFFFFF */
static uint32_t wait_reply(int from, const char *want, uint32_t timeout_ms)
{
    uint32_t t0 = s_ms;
    char buf[4096];
    while ((uint32_t)(s_ms - t0) < timeout_ms)
    {
        char *p;
        tx1_text(from, buf, sizeof buf);
        p = strstr(buf, want);
        if (p != NULL) { return g_tx_ms[0][from + (int)(p - buf) + (int)strlen(want) - 1]; }
        sleep_us(50);
    }
    return 0xFFFFFFFFu;
}

/* 解析 USART2/3 上从 from 开始的 PD42S1 帧：统计给 addr 的 F3 相对移动计数之和，以及 func 帧个数 */
typedef struct { int64_t f3_sum; int f3_n; int fc_n; int fb_n; uint32_t first_f3_ms; } Frames;
static Frames frames(int k, int from, uint8_t addr)
{
    Frames r; int i; int n = g_tx_n[k];
    memset(&r, 0, sizeof r);
    for (i = from; i + 4 < n; )
    {
        uint8_t *b = &g_tx[k][i];
        int len;
        if (b[0] != 0xC5u) { i++; continue; }
        len = (b[2] == 0xF3u || b[2] == 0xF2u) ? 13 : 5;
        if (i + len > n) { break; }
        if (b[1] == addr)
        {
            if (b[2] == 0xF3u)
            {
                int32_t c = (int32_t)(((uint32_t)b[7] << 24) | ((uint32_t)b[8] << 16) | ((uint32_t)b[9] << 8) | b[10]);
                if (r.f3_n == 0) { r.first_f3_ms = g_tx_ms[k][i]; }
                r.f3_sum += (b[3] != 0u) ? -c : c;
                r.f3_n++;
            }
            if (b[2] == 0xFCu) { r.fc_n++; }
            if (b[2] == 0xFBu) { r.fb_n++; }
        }
        i += len;
    }
    return r;
}

int main(void)
{
    pthread_t a, b;
    char      buf[4096];
    int       m;
    uint32_t  t, t_sent;

    pthread_create(&b, NULL, tick_thread, NULL);
    pthread_create(&a, NULL, fw_thread, NULL);

    /* ---- 1. 上电静默：开机日志不回包，也不发驱动器帧 ---- */
    wait_ms(1000);
    send_line("U-Boot 2020.04 (Nov 29 2026 - 10:00:00 +0800)");
    send_line("Hit any key to stop autoboot:  0");
    send_line("ERR");
    send_line("[    0.000000] Booting Linux on physical CPU 0x0");
    wait_ms(1200);
    CHECK(g_tx_n[0] == 0);                 /* USART1 一个字节都没发（原固件会发 READY 和 4 个 ERR） */
    CHECK(g_tx_n[1] == 0 && g_tx_n[2] == 0);
    printf("1) boot quiet: USART1 bytes=%d\n", g_tx_n[0]);

    /* ---- 2. 第一条合法指令解除静默 ---- */
    m = g_tx_n[0];
    send_line("?");
    CHECK(wait_reply(m, "READY\n", 200) != 0xFFFFFFFFu);
    m = g_tx_n[0];
    send_line("hello");
    CHECK(wait_reply(m, "ERR\n", 200) != 0xFFFFFFFFu);  /* 解除后非法行照常回 ERR */
    send_line("MD");
    send_line("LM1");
    wait_ms(50);

    /* ---- 2b. 未对零锁定：ZH 之前 GX/GH 回 ERR,NOZERO 且不发驱动器帧；ZH 后 ZQ,1 ---- */
    {
        int n2 = g_tx_n[1], n3 = g_tx_n[2];
        m = g_tx_n[0];
        send_line("ZQ");
        CHECK(wait_reply(m, "ZQ,0\n", 200) != 0xFFFFFFFFu);
        m = g_tx_n[0];
        send_line("GX,500,0");
        CHECK(wait_reply(m, "ERR,NOZERO\n", 300) != 0xFFFFFFFFu);
        m = g_tx_n[0];
        send_line("GH");
        CHECK(wait_reply(m, "ERR,NOZERO\n", 300) != 0xFFFFFFFFu);
        CHECK(g_tx_n[1] == n2 && g_tx_n[2] == n3);
        m = g_tx_n[0];
        send_line("ZH");
        CHECK(wait_reply(m, "OK\n", 300) != 0xFFFFFFFFu);
        m = g_tx_n[0];
        send_line("ZQ");
        CHECK(wait_reply(m, "ZQ,1\n", 200) != 0xFFFFFFFFu);
        printf("2b) GX/GH refused before ZH, allowed after\n");
    }

    /* ---- 3. GX：DONE 不早于 加减速模型时间 + 250 ms ---- */
    m = g_tx_n[0];
    {
        int n2 = g_tx_n[1];
        t_sent = s_ms;
        send_line("GX,500,0");                         /* X 走 50 mm */
        t = wait_reply(m, "DONE\n", 5000);
        CHECK(t != 0xFFFFFFFFu);
        {
            Frames f = frames(1, n2, ADDR_X);
            uint32_t model = f1_move_ms(500 * CNT_PER_MM10_X, XY_RPM, XY_ACCEL, 1000u, COUNTS_PER_REV);
            uint32_t old   = MoveMs(500 * CNT_PER_MM10_X, XY_RPM);
            CHECK(f.f3_n == 1 && f.f3_sum == 500 * CNT_PER_MM10_X);
            CHECK((t - f.first_f3_ms) >= model + WAIT_MARGIN_MS);
            printf("3) GX 50mm: DONE %u ms after frame (model %u + margin %u; old firmware waited %u)\n",
                   (unsigned)(t - f.first_f3_ms), (unsigned)model, (unsigned)WAIT_MARGIN_MS,
                   (unsigned)(old + WAIT_MARGIN_MS));
        }
        (void)t_sent;
    }

    /* ---- 4. 连续点动：位置 = 实际发出的计数 ---- */
    {
        int n2 = g_tx_n[1];
        int32_t x0 = s_x_cnt;
        Frames f;
        int32_t px;
        send_line("JGX+");
        for (int k = 0; k < 6; k++) { wait_ms(250); send_line("JGX+"); send_line("?"); }   /* 按住 1.5 s，App 会续发 */
        send_line("JGS");
        wait_ms(1500);                                 /* 当前段走完 */
        f = frames(1, n2, ADDR_X);
        m = g_tx_n[0];
        send_line("PS");
        CHECK(wait_reply(m, "\n", 200) != 0xFFFFFFFFu);
        tx1_text(m, buf, sizeof buf);
        px = 0;
        sscanf(buf, "POS,%d", &px);
        CHECK(f.fc_n == 0);                            /* 松手没有刹车 */
        CHECK(f.f3_n >= 2);
        CHECK(s_x_cnt == x0 + (int32_t)f.f3_sum);      /* 记账 = 起点 + 发出的计数 */
        CHECK(px == s_x_cnt / CNT_PER_MM10_X);
        printf("4) JG: %d segments, sent %lld counts, POS x=%d (0.1mm)\n", f.f3_n, (long long)f.f3_sum, px);
    }

    /* ---- 5. 点动中途发 GX：先等当前段走完再走 GX，最终位置精确 ---- */
    {
        m = g_tx_n[0];
        send_line("JGX-");
        wait_ms(100);
        send_line("GX,0,0");
        CHECK(wait_reply(m, "DONE\n", 8000) != 0xFFFFFFFFu);
        CHECK(s_x_cnt == 0 && !f1_jog_busy(&s_jog));
        printf("5) JG then GX,0,0: x=%d\n", (int)s_x_cnt);
    }

    /* ---- 6. 心跳超时：MD 模式 3 s 无指令 -> 驱动器收到停止帧 ---- */
    {
        int n2 = g_tx_n[1], n3 = g_tx_n[2];
        wait_ms(3500);
        CHECK(frames(1, n2, ADDR_X).fc_n == 1);
        CHECK(frames(2, n3, ADDR_Y).fc_n == 1);
        CHECK(s_link_lost == 1u);
        printf("6) link timeout: stop frames sent\n");
    }

    /* ---- 7. 3 s 无合法指令后重新静默（MaixCAM 重启），再次开机日志不回包 ---- */
    {
        m = g_tx_n[0];
        send_line("U-Boot 2020.04");
        send_line("Starting kernel ...");
        wait_ms(300);
        CHECK(g_tx_n[0] == m);
        CHECK(s_link_lost == 1u);              /* 开机日志不算合法指令，不解除刹车 */
        {
            int n2 = g_tx_n[1], n3 = g_tx_n[2];
            send_line("PS");
            CHECK(wait_reply(m, "POS,", 200) != 0xFFFFFFFFu);
            /* 断联停机发过 0xFC；恢复通信的第一条指令必须先给驱动器发 0xFB 解除刹车，
             * 否则之后的移动驱动器不执行、记账照样累加（2026-11-30） */
            CHECK(frames(1, n2, ADDR_X).fb_n == 1);
            CHECK(frames(2, n3, ADDR_Y).fb_n == 1);
            CHECK(s_link_lost == 0u);
            n2 = g_tx_n[1];
            send_line("?");
            wait_ms(50);
            CHECK(frames(1, n2, ADDR_X).fb_n == 0);   /* 只在恢复时发一次 */
        }
        printf("7) re-quiet after reboot: ok, brakes released on resume\n");
    }

    /* ---- 8. 急停打断点动：刹车，位置按时间估算 ---- */
    {
        int n2;
        send_line("MD");
        n2 = g_tx_n[1];
        send_line("JGX+");
        wait_ms(150);
        m = g_tx_n[0];
        send_line("ST");
        CHECK(wait_reply(m, "OK\n", 500) != 0xFFFFFFFFu);
        {
            Frames f = frames(1, n2, ADDR_X);
            CHECK(f.fc_n >= 1);
            CHECK(s_x_cnt > 0 && s_x_cnt < (int32_t)f.f3_sum);
            printf("8) ST during JG: braked, estimated x=%d of %lld sent\n", (int)s_x_cnt, (long long)f.f3_sum);
        }
        send_line("EN");
    }

    /* ---- 9. PK 带参数可用（原固件回 ERR）；WK 可调可查 ---- */
    {
        m = g_tx_n[0];
        send_line("PK,1067");
        CHECK(wait_reply(m, "OK\n", 300) != 0xFFFFFFFFu);
        m = g_tx_n[0];
        send_line("WK,1500");
        send_line("WK?");
        CHECK(wait_reply(m, "WK,1500\n", 300) != 0xFFFFFFFFu);
        send_line("WK,1000");
    }

    if (fail != 0) { printf("sim_f103: %d failure(s)\n", fail); return 1; }
    printf("sim_f103: all scenarios passed\n");
    return 0;
}
