/* f103_logic.c — 与硬件无关的逻辑，说明见 f103_logic.h */
#include "f103_logic.h"

#include <stddef.h>

/* ======================= 1. 指令语法与静默门 ======================= */

#define F1_LINE_MAX 63u

static char up(char c)
{
    return ((c >= 'a') && (c <= 'z')) ? (char)(c - 'a' + 'A') : c;
}

static int is_digit(char c)
{
    return (c >= '0') && (c <= '9');
}

/* 读一个整数：[+-]?数字{1,7}，signed=0 时不允许符号 */
static int eat_int(const char **pp, int allow_sign)
{
    const char *s = *pp;
    unsigned n = 0u;

    if ((*s == '+') || (*s == '-'))
    {
        if (!allow_sign) { return 0; }
        s++;
    }
    while (is_digit(*s))
    {
        s++;
        n++;
        if (n > 7u) { return 0; }
    }
    if (n == 0u) { return 0; }
    *pp = s;
    return 1;
}

/* 读 ",整数" 重复 count 次，然后必须到行尾 */
static int args_then_end(const char *s, unsigned count, int allow_sign)
{
    unsigned i;

    for (i = 0u; i < count; i++)
    {
        if (*s != ',') { return 0; }
        s++;
        if (!eat_int(&s, allow_sign)) { return 0; }
    }
    return *s == '\0';
}

static int str_eq(const char *a, const char *b)
{
    while ((*a != '\0') && (*a == *b)) { a++; b++; }
    return *a == *b;
}

int f1_cmd_valid(const char *line)
{
    char     b[F1_LINE_MAX + 1u];
    size_t   n = 0u;
    const char *s;
    static const char *const kExact[] = {
        "?", "PS", "MD", "AT", "EN", "ST", "ZH", "GH", "ZQ", "SQ", "SO", "IT", "PG",
        "LM", "LM0", "LM1", "LM?", "JGS", "JGX+", "JGX-", "JGY+", "JGY-",
        "TSTP", "TCLR", "QPID", "PSAVE", "TMODE,0", "TMODE,1", "TMODE,2", "TMODE?", "TB?", NULL
    };
    unsigned k;

    if (line == NULL) { return 0; }

    while ((line[n] != '\0') && (n < F1_LINE_MAX))
    {
        char c = line[n];
        if (((unsigned char)c < 0x20u) && (c != '\r')) { return 0; }   /* 控制字符 */
        if ((unsigned char)c > 0x7Eu) { return 0; }                    /* 非 ASCII */
        b[n] = up(c);
        n++;
    }
    if (line[n] != '\0') { return 0; }                                 /* 太长 */
    while ((n > 0u) && ((b[n - 1u] == ' ') || (b[n - 1u] == '\r'))) { n--; }
    b[n] = '\0';
    if (n == 0u) { return 0; }

    for (k = 0u; kExact[k] != NULL; k++)
    {
        if (str_eq(b, kExact[k])) { return 1; }
    }

    s = b + 2;
    if ((b[0] == 'J') && ((b[1] == 'X') || (b[1] == 'Y')))           /* JX+10 / JY-5 */
    {
        return eat_int(&s, 1) && (*s == '\0');
    }
    if ((b[0] == 'G') && (b[1] == 'X')) { return args_then_end(s, 2u, 1); }   /* GX,x,y */
    if ((b[0] == 'S') && (b[1] == 'L')) { return args_then_end(s, 4u, 1); }   /* SL,a,b,c,d */
    if ((b[0] == 'S') && (b[1] == 'P') && (b[2] >= '1') && (b[2] <= '3'))    /* SP1,1500 */
    {
        return args_then_end(b + 3, 1u, 0);
    }
    if ((b[0] == 'P') && (b[1] == 'K')) { return args_then_end(s, 1u, 0); }   /* PK,1067 */
    if ((b[0] == 'W') && (b[1] == 'K'))                                       /* WK,1000 / WK? */
    {
        return str_eq(s, "?") || args_then_end(s, 1u, 0);
    }
    if ((b[0] == 'T') && (b[1] == 'P') && (b[2] == 'I') && (b[3] == 'D'))     /* TPID,p,i,d */
    {
        return args_then_end(b + 4, 3u, 0);
    }
    if ((b[0] == 'Q') && (b[1] == 'R') && (b[2] == 'I'))                      /* QRI,code */
    {
        return args_then_end(b + 3, 1u, 0);
    }
    if ((b[0] == 'T') && (b[1] == 'B')) { return args_then_end(s, 2u, 0); }   /* TB,en,ms */
    if ((b[0] == 'T') && ((b[1] == 'P') || (b[1] == 'G'))) { return args_then_end(s, 2u, 0); }
    if ((b[0] == 'R') && (b[1] == 'T')) { return eat_int(&s, 1) && (*s == '\0'); }  /* RT+1 */
    if ((b[0] == 'T') && (b[1] == 'S')) { return eat_int(&s, 0) && (*s == '\0'); }  /* TS3 */

    return 0;
}

void f1_gate_init(F1QuietGate *g)
{
    g->quiet = 1u;
    g->last_valid_ms = 0u;
}

int f1_gate_line(F1QuietGate *g, const char *line, uint32_t now_ms)
{
    if (f1_cmd_valid(line))
    {
        g->quiet = 0u;
        g->last_valid_ms = now_ms;
        return F1_LINE_HANDLE;
    }
    return (g->quiet != 0u) ? F1_LINE_DROP : F1_LINE_HANDLE;
}

void f1_gate_tick(F1QuietGate *g, uint32_t now_ms)
{
    if ((g->quiet == 0u) && ((uint32_t)(now_ms - g->last_valid_ms) > F1_QUIET_REARM_MS))
    {
        g->quiet = 1u;
    }
}

/* ========================= 2. 运动耗时模型 ========================= */

static uint32_t isqrt_ceil(uint64_t v)
{
    uint64_t r = 0u;
    uint64_t bit = (uint64_t)1u << 62;

    while (bit > v) { bit >>= 2; }
    while (bit != 0u)
    {
        if (v >= r + bit)
        {
            v -= r + bit;
            r = (r >> 1) + bit;
        }
        else
        {
            r >>= 1;
        }
        bit >>= 2;
    }
    if (v != 0u) { r++; }          /* 有余数 -> 向上取整 */
    return (uint32_t)r;
}

uint32_t f1_ramp_ms(uint32_t rpm, uint8_t accel, uint32_t scale_permille)
{
    uint64_t us;

    if (accel == 0u) { return 0u; }
    us = (uint64_t)rpm * (uint64_t)(256u - accel) * 50u;              /* 斜坡微秒数 */
    return (uint32_t)((us * scale_permille + 999999u) / 1000000u);     /* -> ms，乘比例，向上取整 */
}

uint32_t f1_move_ms(int32_t counts, uint32_t rpm, uint8_t accel,
                    uint32_t scale_permille, uint32_t counts_per_rev)
{
    uint64_t d;
    uint64_t den;
    uint64_t cruise_num;
    uint32_t cruise;
    uint32_t ramp;

    d = (uint64_t)((counts < 0) ? -(int64_t)counts : (int64_t)counts);
    if (d == 0u) { return 0u; }
    if (rpm == 0u) { rpm = 1u; }
    if (counts_per_rev == 0u) { counts_per_rev = 1u; }

    den        = (uint64_t)counts_per_rev * rpm;
    cruise_num = d * 60000u;                                           /* 匀速时间 = cruise_num / den ms */
    cruise     = (uint32_t)((cruise_num + den - 1u) / den);
    ramp       = f1_ramp_ms(rpm, accel, scale_permille);

    if (cruise >= ramp)
    {
        return cruise + ramp;                                          /* 梯形：能到全速 */
    }
    /* 三角形：T = 2 sqrt(匀速时间 x 斜坡时间) */
    return 2u * isqrt_ceil((cruise_num * ramp + den - 1u) / den);
}

/* =========================== 3. 连续点动 =========================== */

void f1_jog_init(F1Jog *j)
{
    j->active   = 0u;
    j->axis     = 0u;
    j->dir      = 1;
    j->pos      = 0;
    j->lo       = 0;
    j->hi       = 0;
    j->chunk    = 1;
    j->inflight = 0;
    j->t_sent   = 0u;
    j->wait_ms  = 0u;
    j->segments = 0u;
}

static int32_t room(const F1Jog *j)
{
    int32_t r = (j->dir > 0) ? (j->hi - j->pos) : (j->pos - j->lo);
    return (r > 0) ? r : 0;
}

int f1_jog_start(F1Jog *j, uint8_t axis, int8_t dir, int32_t pos,
                 int32_t lo, int32_t hi, int32_t chunk)
{
    j->axis     = axis;
    j->dir      = (dir < 0) ? -1 : 1;
    j->pos      = pos;
    j->lo       = lo;
    j->hi       = hi;
    j->chunk    = (chunk > 0) ? chunk : 1;
    j->inflight = 0;
    j->segments = 0u;
    j->active   = (room(j) > 0) ? 1u : 0u;
    return j->active;
}

int32_t f1_jog_poll(F1Jog *j, uint32_t now_ms)
{
    int32_t n;

    if (j->inflight != 0)
    {
        if ((uint32_t)(now_ms - j->t_sent) < j->wait_ms) { return 0; }
        j->pos += j->inflight;                 /* 这一段已经走完：按发出的计数记账 */
        j->inflight = 0;
    }
    if (j->active == 0u) { return 0; }

    n = room(j);
    if (n > j->chunk) { n = j->chunk; }
    if (n <= 0)
    {
        j->active = 0u;                        /* 到软限位：自动结束 */
        return 0;
    }
    return (j->dir > 0) ? n : -n;
}

void f1_jog_sent(F1Jog *j, int32_t delta, uint32_t now_ms, uint32_t wait_ms)
{
    j->inflight = delta;
    j->t_sent   = now_ms;
    j->wait_ms  = wait_ms;
    j->segments++;
}

void f1_jog_release(F1Jog *j)
{
    j->active = 0u;
}

int f1_jog_busy(const F1Jog *j)
{
    return (j->active != 0u) || (j->inflight != 0);
}

uint32_t f1_jog_remaining_ms(const F1Jog *j, uint32_t now_ms)
{
    uint32_t el;

    if (j->inflight == 0) { return 0u; }
    el = (uint32_t)(now_ms - j->t_sent);
    return (el >= j->wait_ms) ? 0u : (j->wait_ms - el);
}

int32_t f1_jog_abort(F1Jog *j, uint32_t now_ms)
{
    if (j->inflight != 0)
    {
        uint32_t el = (uint32_t)(now_ms - j->t_sent);
        if ((j->wait_ms == 0u) || (el >= j->wait_ms))
        {
            j->pos += j->inflight;
        }
        else
        {
            j->pos += (int32_t)(((int64_t)j->inflight * (int64_t)el) / (int64_t)j->wait_ms);
        }
        j->inflight = 0;
    }
    j->active = 0u;
    return j->pos;
}

/* =========================== 4. 心跳超时 =========================== */

int f1_link_should_stop(uint8_t auto_mode, uint8_t estop, uint8_t link_lost,
                        uint32_t now_ms, uint32_t last_cmd_ms)
{
    return (auto_mode == 0u) && (estop == 0u) && (link_lost == 0u) &&
           ((uint32_t)(now_ms - last_cmd_ms) > F1_LINK_TIMEOUT_MS);
}
