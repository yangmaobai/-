/* 主机测试：gcc -std=c11 -Wall -Wextra -Werror -pedantic -Ifirmware/f103_remote \
 *            firmware/f103_remote/f103_logic.c firmware/f103_remote/test_f103_logic.c -o /tmp/t && /tmp/t */
#include "f103_logic.h"

#include <stdio.h>
#include <stdlib.h>

static int g_fail = 0;

#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); g_fail++; } } while (0)

#define CPR 51200u
#define CNT_PER_MM10 140   /* 与固件 CNT_PER_MM10_X 相同：51200 / 36.5 / 10 ≈ 140 */

/* ---------- 1. 语法与静默门 ---------- */

static void test_valid_commands(void)
{
    static const char *const ok[] = {
        "?", "PS", "ps", "MD", "AT", "EN", "ST", "ZH", "ZQ", "zq", "GH", "SQ", "SO", "IT", "PG",
        "LM0", "LM1", "LM", "LM?", "JGS", "JGX+", "jgx-", "JGY+", "JGY-",
        "JX+10", "JX-10", "JY5", "GX,1250,830", "gx,-5,+20", "SL,0,1930,-500,900",
        "SP1,1500", "SP3,0", "PK,1067", "WK,1000", "WK?", "TP,15,100", "TG,1000,3",
        "RT+1", "RT-1", "TS3", "TS0", "PS\r", "GX,0,0  ", NULL
    };
    static const char *const bad[] = {
        "", " ", "U-Boot 2020.04 (Nov 29 2026)", "Starting kernel ...",
        "[    0.000000] Booting Linux on physical CPU 0x0", "Hit any key to stop autoboot:  0",
        "STOP", "PSX", "GX,100", "GX,1,2,3", "GX 100 200", "GX,,100,200", "SP4,1500", "SP1,-5",
        "SP1", "SL,0,1,2", "JX", "JX+", "JXa", "TS", "TS-1", "RT", "JGZ+", "LM2",
        "PK", "ZQ1", "TP,1", "\x01\x02", "PS\xc0", "GX,123456789,1", "login:", "root@maixcam:~#", NULL
    };
    unsigned i;

    for (i = 0u; ok[i] != NULL; i++)
    {
        if (!f1_cmd_valid(ok[i])) { printf("should be valid: \"%s\"\n", ok[i]); g_fail++; }
    }
    for (i = 0u; bad[i] != NULL; i++)
    {
        if (f1_cmd_valid(bad[i])) { printf("should be invalid: \"%s\"\n", bad[i]); g_fail++; }
    }
}

static void test_gate_quiet_until_valid(void)
{
    F1QuietGate g;

    f1_gate_init(&g);
    CHECK(g.quiet == 1u);
    /* 开机日志：全部丢弃，不回包 */
    CHECK(f1_gate_line(&g, "U-Boot 2020.04", 10u) == F1_LINE_DROP);
    CHECK(f1_gate_line(&g, "Hit any key to stop autoboot:  0", 20u) == F1_LINE_DROP);
    CHECK(f1_gate_line(&g, "ERR", 30u) == F1_LINE_DROP);
    CHECK(g.quiet == 1u);
    /* 第一条合法指令解除静默 */
    CHECK(f1_gate_line(&g, "?", 5000u) == F1_LINE_HANDLE);
    CHECK(g.quiet == 0u);
    /* 正常通信期间非法行照常处理（回 ERR） */
    CHECK(f1_gate_line(&g, "XYZ", 5100u) == F1_LINE_HANDLE);
    f1_gate_tick(&g, 5000u + F1_QUIET_REARM_MS);      /* 恰好 3 秒：还没超时 */
    CHECK(g.quiet == 0u);
    f1_gate_tick(&g, 5001u + F1_QUIET_REARM_MS);      /* 超过 3 秒：重新静默（MaixCAM 可能重启了） */
    CHECK(g.quiet == 1u);
    CHECK(f1_gate_line(&g, "[    1.234] kernel", 9000u) == F1_LINE_DROP);
    CHECK(f1_gate_line(&g, "PS", 9100u) == F1_LINE_HANDLE);
    CHECK(g.quiet == 0u);
}

static void test_gate_wraparound(void)
{
    F1QuietGate g;

    f1_gate_init(&g);
    CHECK(f1_gate_line(&g, "?", 0xFFFFFF00u) == F1_LINE_HANDLE);
    f1_gate_tick(&g, 0x00000100u);                    /* 计时器回绕，只过了 512 ms */
    CHECK(g.quiet == 0u);
}

/* ---------- 2. 运动耗时 ---------- */

static void test_move_ms(void)
{
    /* scale = 0：与原固件 MoveMs 相同，只算匀速 */
    CHECK(f1_move_ms(51200, 120u, 180u, 0u, CPR) == 500u);
    CHECK(f1_move_ms(-51200, 120u, 180u, 0u, CPR) == 500u);
    CHECK(f1_move_ms(0, 120u, 180u, 1000u, CPR) == 0u);

    /* 斜坡：(256-180) x 50us x 120 = 456 ms */
    CHECK(f1_ramp_ms(120u, 180u, 1000u) == 456u);
    CHECK(f1_ramp_ms(120u, 180u, 500u) == 228u);
    CHECK(f1_ramp_ms(120u, 0u, 1000u) == 0u);

    /* 长距离：梯形 = 匀速 + 斜坡。193 mm 全行程 */
    {
        int32_t  d = 1930 * CNT_PER_MM10;
        uint32_t cruise = f1_move_ms(d, 120u, 180u, 0u, CPR);
        CHECK(cruise == 2639u);
        CHECK(f1_move_ms(d, 120u, 180u, 1000u, CPR) == cruise + 456u);
    }

    /* 短距离：三角形 = 2 sqrt(匀速 x 斜坡)。1 mm：匀速 13.7 ms -> 2 sqrt(13.67 x 456) ≈ 158 ms */
    {
        uint32_t t = f1_move_ms(10 * CNT_PER_MM10, 120u, 180u, 1000u, CPR);
        CHECK((t >= 157u) && (t <= 159u));
    }

    /* 单调：距离越长时间越长；任何距离都不短于只算匀速 */
    {
        uint32_t prev = 0u;
        int32_t  d;
        for (d = 1; d < 400000; d += 997)
        {
            uint32_t t  = f1_move_ms(d, 120u, 180u, 1000u, CPR);
            uint32_t t0 = f1_move_ms(d, 120u, 180u, 0u, CPR);
            if (t < prev) { printf("non-monotonic at %ld\n", (long)d); g_fail++; break; }
            if (t < t0)   { printf("shorter than cruise at %ld\n", (long)d); g_fail++; break; }
            prev = t;
        }
    }

    /* 梯形与三角形在交界处连续（d = vmax x 斜坡） */
    {
        int32_t  edge = (int32_t)((uint64_t)CPR * 120u * 456u / 60000u);   /* 46694 */
        uint32_t a = f1_move_ms(edge - 1, 120u, 180u, 1000u, CPR);
        uint32_t b = f1_move_ms(edge + 1, 120u, 180u, 1000u, CPR);
        CHECK((b >= a) && ((b - a) <= 2u));
    }
}

/* ---------- 3. 连续点动 ---------- */

/* 模拟主循环：返回结束时间。release_at = 松手时刻；sent_sum 统计发给驱动器的计数 */
static uint32_t run_jog(F1Jog *j, uint32_t release_at, int64_t *sent_sum, uint32_t seg_wait)
{
    uint32_t now = 0u;

    *sent_sum = 0;
    while (f1_jog_busy(j) && (now < 100000u))
    {
        int32_t d;
        if (now == release_at) { f1_jog_release(j); }
        d = f1_jog_poll(j, now);
        if (d != 0)
        {
            *sent_sum += d;
            f1_jog_sent(j, d, now, seg_wait);
        }
        now++;
    }
    return now;
}

static void test_jog_counts_sent_steps(void)
{
    F1Jog   j;
    int64_t sent;
    int32_t chunk = 50 * CNT_PER_MM10;     /* 5 mm */

    f1_jog_init(&j);
    CHECK(f1_jog_start(&j, 0u, 1, 1000, 0, 1930 * CNT_PER_MM10, chunk));
    (void)run_jog(&j, 1000u, &sent, 400u);  /* 按住 1 s，每段 400 ms -> 发了 3 段 */
    CHECK(j.segments == 3u);
    CHECK(sent == 3 * chunk);
    CHECK(j.pos == 1000 + (int32_t)sent);   /* 位置 = 起点 + 实际发出的计数 */
    CHECK(!f1_jog_busy(&j));
}

static void test_jog_release_finishes_segment(void)
{
    F1Jog   j;
    int32_t chunk = 7000;

    f1_jog_init(&j);
    CHECK(f1_jog_start(&j, 1u, -1, 0, -500 * CNT_PER_MM10, 900 * CNT_PER_MM10, chunk));
    CHECK(f1_jog_poll(&j, 0u) == -chunk);
    f1_jog_sent(&j, -chunk, 0u, 300u);
    f1_jog_release(&j);
    CHECK(f1_jog_busy(&j));                 /* 松手了但这一段还在走 */
    CHECK(f1_jog_remaining_ms(&j, 100u) == 200u);
    CHECK(f1_jog_poll(&j, 299u) == 0);
    CHECK(j.pos == 0);
    CHECK(f1_jog_poll(&j, 300u) == 0);      /* 走完：记账，不再发 */
    CHECK(j.pos == -chunk);
    CHECK(!f1_jog_busy(&j));
}

static void test_jog_stops_at_soft_limit(void)
{
    F1Jog   j;
    int64_t sent;
    int32_t hi = 1930 * CNT_PER_MM10;

    f1_jog_init(&j);
    CHECK(f1_jog_start(&j, 0u, 1, hi - 10000, 0, hi, 7000));
    (void)run_jog(&j, 0xFFFFFFFFu, &sent, 50u);   /* 一直按着 */
    CHECK(j.pos == hi);                           /* 最后一段截短，正好停在限位 */
    CHECK(sent == 10000);
    CHECK(j.segments == 2u);

    CHECK(!f1_jog_start(&j, 0u, 1, hi, 0, hi, 7000));   /* 已在限位：拒绝 */
    CHECK(f1_jog_start(&j, 0u, -1, hi, 0, hi, 7000));   /* 反方向可以 */
}

static void test_jog_abort_estimates_partial(void)
{
    F1Jog j;

    f1_jog_init(&j);
    CHECK(f1_jog_start(&j, 0u, 1, 0, 0, 1000000, 8000));
    f1_jog_sent(&j, f1_jog_poll(&j, 0u), 0u, 400u);
    CHECK(f1_jog_abort(&j, 100u) == 2000);  /* 急停在 1/4 处 */
    CHECK(!f1_jog_busy(&j));

    CHECK(f1_jog_start(&j, 0u, -1, 5000, 0, 1000000, 8000));
    f1_jog_sent(&j, f1_jog_poll(&j, 0u), 0u, 400u);
    CHECK(f1_jog_abort(&j, 1000u) == 0);    /* 已超时：算整段走完，5000 - 5000 */
}

/* ---------- 4. 心跳 ---------- */

static void test_link_timeout(void)
{
    CHECK(!f1_link_should_stop(0u, 0u, 0u, 3000u, 0u));
    CHECK(f1_link_should_stop(0u, 0u, 0u, 3001u, 0u));
    CHECK(!f1_link_should_stop(1u, 0u, 0u, 9000u, 0u));   /* 自动模式不停 */
    CHECK(!f1_link_should_stop(0u, 1u, 0u, 9000u, 0u));   /* 已急停 */
    CHECK(!f1_link_should_stop(0u, 0u, 1u, 9000u, 0u));   /* 已停过一次 */
    CHECK(!f1_link_should_stop(0u, 0u, 0u, 100u, 0xFFFFFF00u));  /* 回绕 */
}

int main(void)
{
    test_valid_commands();
    test_gate_quiet_until_valid();
    test_gate_wraparound();
    test_move_ms();
    test_jog_counts_sent_steps();
    test_jog_release_finishes_segment();
    test_jog_stops_at_soft_limit();
    test_jog_abort_estimates_partial();
    test_link_timeout();

    if (g_fail != 0)
    {
        printf("f103_logic: %d failure(s)\n", g_fail);
        return EXIT_FAILURE;
    }
    printf("f103_logic: all tests passed\n");
    return EXIT_SUCCESS;
}
