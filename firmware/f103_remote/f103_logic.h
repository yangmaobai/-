/*
 * f103_logic.h — f103_remote 固件里与硬件无关的逻辑（可在电脑上用 gcc 测试）。
 *
 *   1. 串口静默门：上电后不回任何字节，直到收到第一条语法合法的指令；
 *      之后若 F1_QUIET_REARM_MS 内没有合法指令，重新进入静默。
 *   2. 运动耗时模型：匀速时间 + 加减速斜坡（梯形/三角形速度曲线）。
 *   3. 连续点动（JG）：分段相对移动，位置 = 已经走完的分段之和。
 *   4. 心跳超时判定（MD 模式 3 秒无指令停机，沿用原固件）。
 *
 * 本文件不包含任何 STM32 头文件。
 */
#ifndef F103_LOGIC_H
#define F103_LOGIC_H

#include <stdint.h>

/* ---------------- 1. 指令语法与静默门 ---------------- */

#define F1_QUIET_REARM_MS  3000u   /* 这么久没有合法指令 -> 重新静默 */

/* 整行语法检查（不分大小写，末尾空格/\r 忽略）。只认 f103_remote 指令表里的格式，
 * MaixCAM 的 U-Boot/内核开机日志不会被认成指令。返回 1 = 合法。 */
int f1_cmd_valid(const char *line);

typedef struct
{
    uint8_t  quiet;          /* 1 = 静默中（不回包，也不执行非法行） */
    uint32_t last_valid_ms;  /* 最后一条合法指令的时刻 */
} F1QuietGate;

void f1_gate_init(F1QuietGate *g);

/* 收到一整行。返回值：
 *   F1_LINE_HANDLE  = 正常处理（执行并回包）
 *   F1_LINE_DROP    = 静默中收到非法行：丢弃，不回包 */
#define F1_LINE_DROP    0
#define F1_LINE_HANDLE  1
int f1_gate_line(F1QuietGate *g, const char *line, uint32_t now_ms);

/* 主循环空闲时调用：超时没有合法指令就重新静默 */
void f1_gate_tick(F1QuietGate *g, uint32_t now_ms);

/* ---------------- 2. 运动耗时模型 ---------------- */

/* 斜坡时间（ms）：从 0 加速到 rpm 要多久。
 * 假设驱动器每 (256 - accel) x 50 us 提速 1 RPM（accel = 0 表示不加减速），
 * 再乘运行时比例 scale_permille / 1000。这一假设未经 PD42S1 资料证实，
 * 所以比例可用 WK 指令现场调（见烧录说明里的实测方法）。 */
uint32_t f1_ramp_ms(uint32_t rpm, uint8_t accel, uint32_t scale_permille);

/* 走 counts 个位置单位要多久（ms，不含余量）。
 * 距离够长：匀速时间 + 一个斜坡时间（梯形）；距离短到达不到全速：2 x sqrt(匀速时间 x 斜坡时间)（三角形）。
 * scale_permille = 0 时与原固件一样，只算匀速时间。 */
uint32_t f1_move_ms(int32_t counts, uint32_t rpm, uint8_t accel,
                    uint32_t scale_permille, uint32_t counts_per_rev);

/* ---------------- 3. 连续点动 ---------------- */

typedef struct
{
    uint8_t  active;     /* 1 = 用户还按着（继续发下一段） */
    uint8_t  axis;       /* 0 = X, 1 = Y */
    int8_t   dir;        /* +1 / -1 */
    int32_t  pos;        /* 该轴已确认的位置（计数）= 起点 + 已走完分段之和 */
    int32_t  lo;         /* 软限位（计数） */
    int32_t  hi;
    int32_t  chunk;      /* 每段长度（计数，正数） */
    int32_t  inflight;   /* 正在走的分段（带符号计数），0 = 没有 */
    uint32_t t_sent;     /* 本段发出时刻 */
    uint32_t wait_ms;    /* 本段要等多久才算走完（模型时间 + 余量） */
    uint32_t segments;   /* 本次连动一共发了几段（调试用） */
} F1Jog;

void f1_jog_init(F1Jog *j);

/* 开始一次连动；pos 是该轴当前记账位置。离限位没有空间时返回 0（应回 ERR）。 */
int f1_jog_start(F1Jog *j, uint8_t axis, int8_t dir, int32_t pos,
                 int32_t lo, int32_t hi, int32_t chunk);

/* 主循环里调用。走完的分段计入 pos；如果还按着且有空间，返回下一段要发的带符号计数
 * （调用方发出后必须马上调 f1_jog_sent），否则返回 0。 */
int32_t f1_jog_poll(F1Jog *j, uint32_t now_ms);

void f1_jog_sent(F1Jog *j, int32_t delta, uint32_t now_ms, uint32_t wait_ms);

/* 松手：不再发新分段，正在走的那段照常走完（位置仍然准确）。 */
void f1_jog_release(F1Jog *j);

/* 1 = 还有分段在走或还按着 */
int f1_jog_busy(const F1Jog *j);

/* 正在走的那段还要等多少 ms（没有则 0） */
uint32_t f1_jog_remaining_ms(const F1Jog *j, uint32_t now_ms);

/* 急停刹车：分段被打断，按已过时间占比估算这一段走了多少（误差不超过一段）。
 * 返回估算后的位置。 */
int32_t f1_jog_abort(F1Jog *j, uint32_t now_ms);

/* ---------------- 4. 心跳超时 ---------------- */

#define F1_LINK_TIMEOUT_MS 3000u

/* 1 = 该停机了（手动模式、未急停、尚未因断链停过、超过 3 秒没有指令） */
int f1_link_should_stop(uint8_t auto_mode, uint8_t estop, uint8_t link_lost,
                        uint32_t now_ms, uint32_t last_cmd_ms);

#endif /* F103_LOGIC_H */
