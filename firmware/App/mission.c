/**
 * @file mission.c
 * @brief Mission 分段表驱动状态机实现
 *
 * 设计要点：
 * - 阻塞式编排：motion 原语本身阻塞，逐段执行并在段边界检查中止标志；
 *   进行中的动作由其内部超时/判停保护（直行 30s / 转弯 15s）。
 *   Mission_Abort() 同时调用 Motion_ResetSequence()（置 s_need_zero 使原语立刻 break
 *   停车）与置 s_abort_req（任务在段边界回 IDLE）。SEG_DELAY 为静止段，分片轮询控制台，
 *   dwell 中收到中止立即跳过后续段。
 * - RAM 表 s_path：Mission_Init 从 const 默认表载入；IDLE 期 VOFA+ p=/v= 改段值，
 *   m=1 发车不重载（调参保留）；m=2 直接跑 const 返程表（援场专用）；
 *   m=3 载入两批表 s_def_full_b2。
 * - SEG_SCAN_READ 读 qr_scanner 锁存码并打印。
 * - 逐段打印 "SEG <idx> t=<type> p1=.. p2=.."，便于串口跟踪执行进度。
 */
#include "mission.h"
#include "chassis.h"    /* acc 档位按段型派发 */

#include <math.h>       /* isfinite 逐轮有限性校验 */
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "motion.h"
#include "hwt101.h"          /* 停稳门证据：HWT_IsValid()（IMU 数据链可信性） */
#include "odometry.h"        /* 停稳门证据源（Odom_GetWheelDistance/Odom_Update） */
#include "chassis_still.h"   /* 轮侧停稳判定（纯函数） */
#include "qr_scanner.h"
#include "time_ms.h"         /* 停稳门时基（与 Motion 的 tick 同源） */
#include "vofa_console.h"
#include "dbg_print.h"

#define MISSION_ROUND_GAP_MS   3000u   /* 轮次间隔（比赛单轮制时改为一轮后停机等判定） */

/* ---- 单批表 s_def_full（25 段，mode 1）----
   几何与控制约束：
   - 扫掠包络：车体 280×280，外接圆 R=√(140²+140²)=197.99mm（底盘本体口径）。
     原地转中心合法窗口（原点左上，单位 mm）：上臂 y∈[292,480] / 中心 y∈[1070,1330] /
     下臂 y∈[1920,2038] / 左臂 x∈[362,480] / 右臂 x∈[1920,2188]。
     名义中心 x=1200 时扫掠 x∈[1002,1398]，对十字车道 [1000,1400] 每侧余量 2.01mm。
   - TURN 符号：+ = 逆时针（左转，与 HWT yaw 同向）；表内场地朝向 psi 定义为
     0=东 90=南 180=西 270=北（增大=右转），故表值 = −Δpsi。
   - 时间红线：任意 SEG_DELAY < 15000ms（15s 无动作判负）；终点 dwell 固定 10000ms。
   - 段值语义：SEG_LATERAL 命令值需扣滑行残量；SEG_MOVE 表值为期望位移本体（沿程滑行
     由 Motion_Move 在投影判停里补偿），速度取全局 sv=。
   - 路径形态：主体为前进/倒退直行 + 90° 原地转，进出启停区采用两段 SEG_MOVE 斜切
     （seg0 出区、seg24 回区），零纯横移、零弧线。扫码模块位于车头左侧，各工位朝向须使
     扫码侧对准目标（二维码板面南、原料转盘面东、粗加工面西、暂存面北）。
   - 发车摆放：车头朝南，中心 x=2250、y≈150（整车全含于 300×300 启停区1 [2100,2400]，
     允许中心带 [2240,2260]）。seg0 斜切先将车拉至航线锚点 x=2130，保证首个原地转
     扫掠东缘 2130+197.99=2328 < 2400 不越界；终点回到启停区1 (2135,150)，车头朝北。
   - 二维码板位于起步段侧边，QrPollTask 并行侧扫锁存，不单独进表。
   - 表内 3000ms SEG_DELAY 为臂作业占位。 */
static const MissionSeg_t s_def_full[] = {
    { SEG_MOVE,      150.0f, -120.0f }, /* 0:  出区斜切：面南前进 150 + 西移 120，(2250,150)→(2130,300)；车尾离后边线单调增大防压线；速度=全局 sv */
    { SEG_STRAIGHT,   871.0f, 520.0f }, /* 1:  南下东条 (2130,300)→(2130,1200)；斜切已前送 150 ⇒ 1050−150；途经二维码板连续侧扫 */
    { SEG_SCAN_READ,    0.0f,   0.0f }, /* 2:  读锁存任务码（读的是 seg0 途中连续侧扫，别挪位置） */
    { SEG_TURN,       -90.0f,   0.0f }, /* 3:  东窗转点 →面西（psi 90→180，右转 ⇒ 表值 −90） */
    { SEG_STRAIGHT,   930.0f, 520.0f }, /* 4:  西行水平道 (2130,1200)→(1200,1200) 十字口 */
    { SEG_TURN,       -90.0f,   0.0f }, /* 5:  十字口 →面北（180→270） */
    { SEG_STRAIGHT,   774.0f, 520.0f }, /* 6:  北行垂直道 (1200,1200)→(1200,397) = B 原料作业点 */
    { SEG_TURN,       -90.0f,   0.0f }, /* 7:  B →面东（270→360/0）扫码侧对着转盘 */
    { SEG_DELAY,     3000.0f,   0.0f }, /* 8:  原料区取 3 上载台（臂占位，TODO 按件拆） */
    { SEG_TURN,       -90.0f,   0.0f }, /* 9:  B →面南（0→90） */
    { SEG_STRAIGHT,  1600.0f, 520.0f }, /* 10:  南行垂直道 (1200,397)→(1200,1997) = D 粗加工作业点 */
    { SEG_TURN,       -90.0f,   0.0f }, /* 11: D →面西（90→180）扫码侧对着粗加工条 */
    { SEG_DELAY,     3000.0f,   0.0f }, /* 12: 粗加工 放3+取3（臂占位） */
    { SEG_TURN,       -90.0f,   0.0f }, /* 13: D →面北（180→270） */
    { SEG_STRAIGHT,   797.0f, 520.0f }, /* 14: 北行回十字口 (1200,1997)→(1200,1200) */
    { SEG_TURN,        90.0f,   0.0f }, /* 15: 十字口 →面西（270→180，左转 ⇒ 表值 +90） */
    { SEG_STRAIGHT,   800.0f, 520.0f }, /* 16: 西行水平道 (1200,1200)→(400,1200) = F 暂存作业点 */
    { SEG_TURN,       -90.0f,   0.0f }, /* 17: F →面北（180→270）扫码侧对着暂存条 */
    { SEG_DELAY,     3000.0f,   0.0f }, /* 18: 暂存区平面放 3（臂占位） */
    { SEG_TURN,       -90.0f,   0.0f }, /* 19: F →面东（270→360/0） */
    { SEG_STRAIGHT,  1730.0f, 520.0f }, /* 20: 东行水平道 (400,1200)→(2130,1200) 回东窗 */
    { SEG_TURN,        90.0f,   0.0f }, /* 21: 东窗 →面北（0→270，左转） */
    { SEG_STRAIGHT,   860.0f, 250.0f }, /* 23: 北行 (2130,1200)→(2130,375) */
    { SEG_MOVE,      150.0f, -190.0f }, /* 24: 回区斜切：面北前进 150 + 东移 190；速度=全局 sv */
    { SEG_DELAY,    10000.0f,   0.0f }, /* 25: 终点停 10s（<15s 判负阈值；保持不动） */
};

/* ---- 两批版完整路径（41 段，mode 3）----
   与单批表同构：进出启停区为两段斜切（seg0/seg40 与单批表同值），其余为直行 + 90° 原地转；
   朝向锁定、TURN 符号、发车摆放与 dwell 占位规则均同单批表头注释。
   流程对齐初赛第 3~8 步（合计 24 次抓/放，表内 6 个作业站暂以 3000ms SEG_DELAY 占位）：
     B 原料① 取3 → D 粗加工① 放3+取3 → F 暂存① 平面放3
     → B 原料② 取3 → D 粗加工② 放3+取3 → F 暂存② 同色码垛放3 → 回启停区1。
   尾段与单批表逐行同值。 */
static const MissionSeg_t s_def_full_b2[] = {
    { SEG_MOVE,      150.0f, -120.0f }, /* 0:  出区斜切：面南前进 150 + 西移 120，(2250,150)→(2130,300)；速度=全局 sv */
    { SEG_STRAIGHT,   871.0f, 520.0f }, /* 1:  南下东条 (2130,300)→(2130,1200)；斜切已前送 150；QR 连续侧扫 */
    { SEG_SCAN_READ,    0.0f,   0.0f }, /* 2:  读锁存任务码 */
    { SEG_TURN,       -90.0f,   0.0f }, /* 3:  东窗 →面西 */
    { SEG_STRAIGHT,   930.0f, 520.0f }, /* 4:  西行 →十字口 */
    { SEG_TURN,       -90.0f,   0.0f }, /* 5:  十字口 →面北 */
    { SEG_STRAIGHT,   774.0f, 520.0f }, /* 6:  北行 →B(1200,397) */
    { SEG_TURN,       -90.0f,   0.0f }, /* 7:  B →面东 */
    { SEG_DELAY,     3000.0f,   0.0f }, /* 8:  原料① 取3上载台（臂占位） */
    { SEG_TURN,       -90.0f,   0.0f }, /* 9:  B →面南 */
    { SEG_STRAIGHT,  1600.0f, 520.0f }, /* 10:  南行 →D(1200,1997) */
    { SEG_TURN,       -90.0f,   0.0f }, /* 11: D →面西 */
    { SEG_DELAY,     3000.0f,   0.0f }, /* 12: 粗加工① 放3+取3（臂占位） */
    { SEG_TURN,       -90.0f,   0.0f }, /* 13: D →面北 */
    { SEG_STRAIGHT,   797.0f, 520.0f }, /* 14: 北行 →十字口 */
    { SEG_TURN,        90.0f,   0.0f }, /* 15: 十字口 →面西 */
    { SEG_STRAIGHT,   800.0f, 520.0f }, /* 16: 西行 →F(400,1200) */
    { SEG_TURN,       -90.0f,   0.0f }, /* 17: F →面北 */
    { SEG_DELAY,     3000.0f,   0.0f }, /* 18: 暂存① 平面放3（臂占位） */
    { SEG_TURN,       -90.0f,   0.0f }, /* 19: F →面东 */
    { SEG_STRAIGHT,   800.0f, 520.0f }, /* 20: 东行 →十字口 */
    { SEG_TURN,        90.0f,   0.0f }, /* 21: 十字口 →面北 */
    { SEG_STRAIGHT,   774.0f, 520.0f }, /* 22: 北行 →B */
    { SEG_TURN,       -90.0f,   0.0f }, /* 23: B →面东（作业朝向） */
    { SEG_DELAY,     3000.0f,   0.0f }, /* 24: 原料② 取3上载台（臂占位） */
    { SEG_TURN,       -90.0f,   0.0f }, /* 25: B →面南 */
    { SEG_STRAIGHT,  1600.0f, 520.0f }, /* 26: 南行 →D（官方第 6 步：第二批同样过粗加工） */
    { SEG_TURN,       -90.0f,   0.0f }, /* 27: D →面西（作业朝向） */
    { SEG_DELAY,     3000.0f,   0.0f }, /* 28: 粗加工② 放3+取3（臂占位） */
    { SEG_TURN,       -90.0f,   0.0f }, /* 29: D →面北 */
    { SEG_STRAIGHT,   797.0f, 520.0f }, /* 30: 北行 →十字口 */
    { SEG_TURN,        90.0f,   0.0f }, /* 31: 十字口 →面西 */
    { SEG_STRAIGHT,   800.0f, 520.0f }, /* 32: 西行 →F */
    { SEG_TURN,       -90.0f,   0.0f }, /* 33: F →面北（作业朝向） */
    { SEG_DELAY,     3000.0f,   0.0f }, /* 34: 暂存② 同色码垛放3（臂占位） */
    { SEG_TURN,       -90.0f,   0.0f }, /* 35: F →面东 */
    { SEG_STRAIGHT,  1730.0f, 520.0f }, /* 36: 东行 →东窗（与单批 seg20 同值） */
    { SEG_TURN,        90.0f,   0.0f }, /* 37: 东窗 →面北 */
    { SEG_STRAIGHT,   860.0f, 250.0f }, /* 39: 北行 →(2130,375)（与单批表 seg23 同值） */
    { SEG_MOVE,      150.0f, -190.0f }, /* 40: 回区斜切（与单批表 seg24 同值） */
    { SEG_DELAY,    10000.0f,   0.0f }, /* 41: 终点停 10s（<15s 判负阈值；保持不动） */
};

/* mode2 返程（援场）：掉头 180° → 直行回右区 → 回正 */
static const MissionSeg_t s_def_return[] = {
    { SEG_TURN,     180.0f,   0.0f },
    { SEG_STRAIGHT, 2000.0f, 150.0f },
    { SEG_TURN,   -180.0f,   0.0f },
};

/* RAM 工作表（p=/v= 标定对象） */
static MissionSeg_t s_path[MISSION_SEG_MAX];
static uint8_t s_seg_count = 0;

static volatile MissionState_t s_state = MISSION_IDLE;
static volatile uint8_t s_start_req = 0;
static volatile uint8_t s_mode_req = MISSION_MODE_FULL;
static volatile uint8_t s_abort_req = 0;
static uint8_t s_round = 0;

static const char *const s_state_name[] = {
    "IDLE", "RUN_PATH", "DONE", "ABORT",
};

static void mission_set_state(MissionState_t st)
{
    s_state = st;
    Dbg_Printf("MS %d %s\r\n", (int)st, s_state_name[st]);
}

/* 从 const 默认表载入 RAM 工作表 */
static void mission_load_path(const MissionSeg_t *def, uint8_t n)
{
    if (n > MISSION_SEG_MAX) { n = MISSION_SEG_MAX; }
    for (uint8_t i = 0; i < n; i++) { s_path[i] = def[i]; }
    s_seg_count = n;
}

void Mission_Init(void)
{
    s_state = MISSION_IDLE;
    s_start_req = 0;
    s_mode_req = MISSION_MODE_FULL;
    s_abort_req = 0;
    s_round = 0;
    mission_load_path(s_def_full, (uint8_t)(sizeof(s_def_full) / sizeof(s_def_full[0])));
}

void Mission_RequestStart(uint8_t mode)
{
    /* 合法模式白名单：其余值一律退回 mode 1（跑 RAM 表）。
       mode 3 会重载 RAM 表，覆盖上一轮的 p=/v= 标定。 */
    s_mode_req = (mode == MISSION_MODE_RETURN || mode == MISSION_MODE_FULL_B2)
                     ? mode : MISSION_MODE_FULL;
    s_start_req = 1;
}
/* 中止：立即打断当前动作并在段边界复位回 IDLE。
   - Motion_ResetSequence() 置 s_need_zero，使进行中的运动原语立刻 break 停车；
   - 同时置 s_abort_req，使任务在段边界复位回 IDLE（避免仅打断原语后以错位航向跑下一段）。
   副作用：s_need_zero 会让下一次段首准备步重做航向零位。
   注意：仅由控制台 m=0 调用；SafetyTask 仅在心跳停涨时靠 IWDG 复位，不调用本函数，
   复位后由 X42TestTaskEntry 开头的 Chassis_Stop() 停车；Jetson 链路失联不触发本函数。 */
void Mission_Abort(void)
{
    Motion_ResetSequence();
    s_abort_req = 1;
}
MissionState_t Mission_GetState(void) { return s_state; }

/* ---- 分段表现场标定接口（VOFA+ 控制台调用） ---- */

uint8_t Mission_GetSegCount(void) { return s_seg_count; }

/* 非有限数守卫：拦截 NaN/inf 写入 RAM 表，防止 NaN 穿透限幅或触发无界归一化循环。
   手写 (v==v) && |v|<1e30 作为有限性检查（合法段值量级约 1e4）。 */
static uint8_t seg_val_finite(float v)
{
    return ((v == v) && (v < 1.0e30f) && (v > -1.0e30f)) ? 1u : 0u;
}

uint8_t Mission_SetSegP1(uint8_t idx, float v)
{
    if (idx >= s_seg_count) { return 0; }
    if (seg_val_finite(v) == 0u) { return 0; }   /* NAK：NaN/inf 不进表 */
    s_path[idx].p1 = v;
    return 1;
}

uint8_t Mission_SetSegP2(uint8_t idx, float v)
{
    if (idx >= s_seg_count) { return 0; }
    if (seg_val_finite(v) == 0u) { return 0; }   /* NAK：NaN/inf 不进表 */
    s_path[idx].p2 = v;
    return 1;
}

/* 段类型短名（索引 = MissionSegType_t），供 pl 回显：
   SEG_ARC 的 p2 为半径 mm，SEG_MOVE 的 p2 为侧移 mm（非速度）。 */
static const char *const s_seg_name[] = { "ST", "TURN", "LAT", "DLY", "SCAN", "ARC", "MOVE", "MTRN" };

void Mission_PrintPath(void)
{
    Dbg_Printf("[MP] path %u segs\r\n", (unsigned)s_seg_count);
    for (uint8_t i = 0; i < s_seg_count; i++) {
        const int t = (int)s_path[i].type;
        const char *nm = ((t >= 0) && (t <= 7)) ? s_seg_name[t] : "?";
        Dbg_Printf("[MP] %u t=%d(%s) p1=%.1f p2=%.1f%s\r\n",
                   (unsigned)i, t, nm,
                   (double)s_path[i].p1, (double)s_path[i].p2,
                   (t == 5) ? " /* p2=rho mm; v=min(av,kw*rho) */" :
                   (t == 6) ? " /* p2=lat mm; v=sv */" :
                   (t == 7) ? " /* p2=dyaw deg; v=sv */" : "");
    }
}

/* ---- SEG_SCAN_READ：读 qr_scanner 锁存码（QrPollTask 行进中已解析锁存） ---- */
static void mission_scan_read(void)
{
    TaskCode_t tc;
    if (QR_GetCode(&tc) != 0u) {
        Dbg_Printf("[MS] CODE %s st=%d warn=0x%02X c=%u%u%u|%u%u%u p=%u%u%u|%u%u%u\r\n",
                   tc.raw, (int)tc.status, tc.warn_mask,
                   tc.color[0][0], tc.color[0][1], tc.color[0][2],
                   tc.color[1][0], tc.color[1][1], tc.color[1][2],
                   tc.pos[0][0], tc.pos[0][1], tc.pos[0][2],
                   tc.pos[1][0], tc.pos[1][1], tc.pos[1][2]);
    } else {
        Dbg_Printf("[MS] CODE NONE (last st=%d drop=%u)\r\n",
                   (int)QR_GetStatus(), (unsigned)QR_GetDropCount());
    }
}

/* X42 速度斜坡档位按段型派发：[纯轴, 横移, 混轴]。
   纯轴使用高档位（200）以缩短驱动器内部斜坡减速尾巴；
   横移与混轴保持低档位（10），避免麦轮辊子对瞬态加减速敏感导致打滑。 */
static const uint8_t s_acc_ramp_by_type[3] = { 200u, 10u, 10u };   /* [纯轴, 横移, 混轴] */

static uint8_t mission_acc_kind(uint8_t type)
{
    switch (type) {
    case SEG_LATERAL:                        return 1u;   /* 横移 */
    case SEG_MOVE:
    case SEG_MTURN:
    case SEG_ARC:                            return 2u;   /* 混轴（双轴合成/边转边走） */
    default:                                 return 0u;   /* STRAIGHT / TURN / DELAY / SCAN 等 */
    }
}

/* 高速候选配置（默认关闭，接口与单位口径见 mission.h）：
   集中管理段起始 acc 派发与巡航速度覆盖；关闭时按 s_acc_ramp_by_type 派发，
   启用时（enabled != 0）同时强制启用轮侧停稳门。 */
static MissionSpeedCandidate_t s_speed_cand = {
    0u,                                  /* enabled = 0（默认关闭） */
    { 150u, 10u, 10u },                  /* acc_ramp 初始档位 [纯轴, 横移, 混轴] */
    0.0f,                                /* cruise_mm_s = 0（不用巡航候选） */
    { 0u, 0u, 0u },                      /* cruise_seg_mask = 全 0（不点名任何段） */
};

void Mission_SpeedCandidateInit(MissionSpeedCandidate_t *cfg)
{
    if (cfg == NULL) { return; }
    cfg->enabled   = 0u;
    cfg->acc_ramp[0] = 200u;   /* 纯轴档位，与 s_acc_ramp_by_type 同值 */
    cfg->acc_ramp[1] = 10u;    /* 横移保持默认档（辊轴滑移敏感） */
    cfg->acc_ramp[2] = 10u;    /* 混轴保持默认档 */
    cfg->cruise_mm_s = 0.0f;
    for (uint8_t i = 0u; i < MISSION_CRUISE_SEG_WORDS; i++) { cfg->cruise_seg_mask[i] = 0u; }
}

/* 候选配置整体合法性校验（任一不合则整体拒收，不做部分应用）：
   · enabled 仅允许 0/1；
   · acc_ramp 1..255（拒收 0=直接启动）；
   · cruise 必须有限、≥0 且 ≤ MISSION_CRUISE_MAX_MM_S（0 表示不覆盖段速度）。 */
static uint8_t mission_candidate_valid(const MissionSpeedCandidate_t *cfg)
{
    if (cfg == NULL) { return 0u; }
    if (cfg->enabled > 1u) { return 0u; }
    for (uint8_t i = 0u; i < MISSION_ACC_CANDIDATE_KINDS; i++) {
        if (cfg->acc_ramp[i] == 0u) { return 0u; }
    }
    if (!(cfg->cruise_mm_s >= 0.0f)) { return 0u; }   /* NaN 也走这条（比较恒假） */
    if (cfg->cruise_mm_s > MISSION_CRUISE_MAX_MM_S) { return 0u; }
    return 1u;
}

/* 段速度候选位图是否非零（只用于诊断行回显；不参与任何控制判断） */
static uint8_t mission_candidate_mask_nonzero(void)
{
    for (uint8_t i = 0u; i < MISSION_CRUISE_SEG_WORDS; i++) {
        if (s_speed_cand.cruise_seg_mask[i] != 0u) { return 1u; }
    }
    return 0u;
}

uint8_t Mission_SetSpeedCandidate(const MissionSpeedCandidate_t *cfg)
{
    if (mission_candidate_valid(cfg) == 0u) {
        Dbg_Printf("CAND reject (invalid cfg)\r\n");
        return 0u;
    }
    s_speed_cand = *cfg;
    /* 诊断回显：gate=forced 标明候选启用时停稳门强制生效。 */
    Dbg_Printf("CAND e=%u gate=forced a=%u/%u/%u v=%u m=%u\r\n",
               (unsigned)s_speed_cand.enabled,
               (unsigned)s_speed_cand.acc_ramp[0], (unsigned)s_speed_cand.acc_ramp[1],
               (unsigned)s_speed_cand.acc_ramp[2], (unsigned)s_speed_cand.cruise_mm_s,
               (unsigned)mission_candidate_mask_nonzero());
    return 1u;
}

uint8_t Mission_GetSpeedCandidate(MissionSpeedCandidate_t *out)
{
    if (out == NULL) { return 0u; }
    *out = s_speed_cand;
    return 1u;
}

uint8_t Mission_CandidateOwnsAcc(void) { return s_speed_cand.enabled; }

uint8_t Mission_SegAcc(uint8_t seg_type, uint8_t *acc_out)
{
    if (acc_out == NULL) { return 0u; }
    if (s_speed_cand.enabled == 0u) { return 0u; }   /* 未接管：调用方保留默认表值 */
    *acc_out = s_speed_cand.acc_ramp[mission_acc_kind(seg_type)];
    return 1u;
}

float Mission_SegSpeed(uint8_t idx, uint8_t seg_type, float table_mm_s)
{
    if (s_speed_cand.enabled == 0u) { return table_mm_s; }
    if (seg_type != (uint8_t)SEG_STRAIGHT) { return table_mm_s; }
    if (!(s_speed_cand.cruise_mm_s > 0.0f)) { return table_mm_s; }
    if (idx >= (MISSION_CRUISE_SEG_WORDS * 16u)) { return table_mm_s; }
    if ((s_speed_cand.cruise_seg_mask[idx >> 4] &
         (uint16_t)(1u << (idx & 15u))) == 0u) {
        return table_mm_s;   /* 未点名的段一律走表值（接近段/扫码窗/停车区不改速） */
    }
    return s_speed_cand.cruise_mm_s;
}

/* 轮侧停稳门（候选 enabled 时强制生效，策略见 mission.h）：
   · 参考拍须四轮本次读回全成功（ok_mask==0x0F），参考时刻取读毕时刻 cap.done_ms，
     观察窗推进到 ≥CHASSIS_STILL_WINDOW_MS；评估拍同样要求全成功且逐轮 age 按本次采样时刻计算。
   · 拒绝即 fail-closed：分型打印 + 显式故障停车（Chassis_Stop 带重试）+ 路径中止；
     不放宽门限、不重试读回、不把零速 TX 当物理停稳。 */

#define MISSION_STILL_ALL_WHEELS  0x0Fu   /* 四轮本次读回全成功（停稳证据的最小前提） */

uint8_t Mission_SegAxisClass(uint8_t seg_type)
{
    switch (seg_type) {
    case SEG_LATERAL: return MISSION_AXIS_LAT;    /* 纯横轴：换向风险形态本体 */
    case SEG_MOVE:    return MISSION_AXIS_LAT;    /* 斜行含横向分量；p2=0 也保守归本类 */
    case SEG_STRAIGHT:
    case SEG_TURN:
    case SEG_ARC:
    case SEG_MTURN:   return MISSION_AXIS_LONG;   /* 无纯横向分量（混轴以纵轴为主） */
    default:          return MISSION_AXIS_NONE;   /* DELAY / SCAN_READ 等非运动段 */
    }
}

uint8_t Mission_StillGateNeeded(uint8_t seg_type, uint8_t prev_class)
{
    const uint8_t cur = Mission_SegAxisClass(seg_type);
    if (cur == MISSION_AXIS_NONE) { return 0u; }          /* 非运动段：没有运动要放行 */
    if (prev_class == MISSION_AXIS_NONE) { return 1u; }   /* 入口：首运动段必须给证据 */
    return (cur != prev_class) ? 1u : 0u;                 /* 轴类切换（跨非运动段保持） */
}

/* 现读映射（合同要求：op_result 必须评估时从 Motion_GetOpState() 现读，不得缓存历史 OK） */
static uint8_t mission_still_op_result(void)
{
    switch (Motion_GetOpState()) {
    case MOTION_OP_OK:   return (uint8_t)CHASSIS_STILL_OP_OK;
    case MOTION_OP_NONE: return (uint8_t)CHASSIS_STILL_OP_NONE;
    default:             return (uint8_t)CHASSIS_STILL_OP_FAIL;   /* 含 IN_FLIGHT */
    }
}

/* 一拍带成功位图的四轮采集（包装 odometry 的 Odom_Capture，接口语义见 odometry.h）。
   返回 ok_mask；0x0F = 四轮本次全部读回成功。 */
static uint8_t mission_still_sample(OdomCapture_t *cap)
{
    return Odom_Capture(cap);
}

/* 观察窗：从参考拍的**真实采样完成时刻**推进到 ≥ WINDOW_MS（分片轮询中止，20ms 与
   SEG_DELAY 同口径）。无符号差 ⇒ 单次 tick 回绕安全。
   返回 1 = 窗满；0 = 窗内收到中止（s_abort_req）。 */
static uint8_t mission_still_window(uint32_t ref_done_ms)
{
    for (;;) {
        if (s_abort_req != 0u) { return 0u; }
        if ((uint32_t)(BSP_Time_GetMs() - ref_done_ms) >= CHASSIS_STILL_WINDOW_MS) { return 1u; }
        osDelay(20u);
    }
}

/* 诊断用：把"窗内最大轮端位移"打成整数量（0.01mm 单位）。非有限值（读回被污染成
   NaN/Inf 的形态）打印 0——不把 NaN 塞进整数转换（那是 UB）。 */
static unsigned mission_still_delta_print(float worst_mm)
{
    if (worst_mm > 0.0f && worst_mm < 1000.0f) { return (unsigned)(worst_mm * 100.0f); }
    return 0u;
}

/* 单拍采集时序与新鲜度自洽校验：
   · 每轮样本时刻不得晚于本拍读毕时刻（有向比较，单次回绕安全）；
   · 每轮样本龄（done_ms − sample_ms）≤ CHASSIS_STILL_FRESH_MS。
   读取成功位图由调用方预先核对（MISSION_STILL_ALL_WHEELS）。 */
static uint8_t mission_capture_timing_ok(const OdomCapture_t *cap)
{
    for (uint8_t i = 0u; i < 4u; i++) {
        if ((int32_t)(cap->sample_ms[i] - cap->done_ms) > 0) { return 0u; }
        if ((uint32_t)(cap->done_ms - cap->sample_ms[i]) > CHASSIS_STILL_FRESH_MS) { return 0u; }
    }
    return 1u;
}

/* 入口类停稳核验（本路径尚未执行运动段且无完成事务可绑）：
   使用轮侧窗口证据（四轮两拍读回全成功 + IMU 有效 + 窗内每轮 |Δ| ≤ DELTA_MM），
   不宣称 CHASSIS_STILL_WHEEL_STOPPED，日志独立输出 `STILLGATE entry ...`。
   约束：
   - 代次绑定：参考采样前绑定 Motion_GetOpGeneration()，评估读后重验取消/代次/状态；
   - 有限性：逐轮先核 isfinite 再进 max 归约，配合否定式比较防 NaN 绕过；
   - 时序与新鲜度：评估读后重验 IMU，并逐轮核对观察窗 ≥ WINDOW_MS、样本龄 ≤ FRESH_MS
     以及评估样本不早于参考拍读毕时刻。 */
static uint8_t mission_still_entry_observe(void)
{
    OdomCapture_t ref, now;
    float worst = 0.0f;
    /* 代次绑定必须在参考采样之前 */
    const uint32_t bound = Motion_GetOpGeneration();

    if (HWT_IsValid() == 0u) {
        Dbg_Printf("STILLGATE imu\r\n");             /* 数据链不可信：入口类同样拒 */
        return 0u;
    }
    if (mission_still_sample(&ref) != MISSION_STILL_ALL_WHEELS) {
        Dbg_Printf("STILLGATE refread m=%u\r\n", (unsigned)ref.ok_mask);
        return 0u;
    }
    if (mission_capture_timing_ok(&ref) == 0u) {     /* 参考拍自身时序 */
        Dbg_Printf("STILLGATE entry timing\r\n");
        return 0u;
    }
    if (mission_still_window(ref.done_ms) == 0u) {
        Dbg_Printf("STILLGATE abort\r\n");           /* 窗内收到中止：不给许可 */
        return 0u;
    }
    if (mission_still_sample(&now) != MISSION_STILL_ALL_WHEELS) {
        Dbg_Printf("STILLGATE evalread m=%u\r\n", (unsigned)now.ok_mask);
        return 0u;
    }
    /* 评估读之后逐项现读重验：取消 / 代次 / 状态 / IMU。
       复位或新命令会推进代次或改状态，此处拒掉以避免被本段起步消费复位标志。 */
    if (s_abort_req != 0u) {
        Dbg_Printf("STILLGATE abort\r\n");
        return 0u;
    }
    if (Motion_GetOpGeneration() != bound || Motion_GetOpState() != MOTION_OP_NONE) {
        Dbg_Printf("STILLGATE entry intent\r\n");
        return 0u;
    }
    if (HWT_IsValid() == 0u) {                       /* 评估端 IMU 重验 */
        Dbg_Printf("STILLGATE imu\r\n");
        return 0u;
    }
    if (mission_capture_timing_ok(&now) == 0u) {     /* 评估拍自身时序/新鲜度 */
        Dbg_Printf("STILLGATE entry timing\r\n");
        return 0u;
    }
    for (uint8_t i = 0u; i < 4u; i++) {
        /* 先核有限性再进归约：防止 NaN/Inf 绕过最大值比较 */
        if (!isfinite(ref.pos_mm[i]) || !isfinite(now.pos_mm[i])) {
            Dbg_Printf("STILLGATE entry nan\r\n");
            return 0u;
        }
        /* 每轮各自的观察窗与顺序：从该轮参考样本到评估样本 ≥ WINDOW_MS，
           且评估样本不得早于参考拍读毕时刻。 */
        if ((uint32_t)(now.sample_ms[i] - ref.sample_ms[i]) < CHASSIS_STILL_WINDOW_MS ||
            (int32_t)(now.sample_ms[i] - ref.done_ms) < 0) {
            Dbg_Printf("STILLGATE entry timing\r\n");
            return 0u;
        }
    }
    for (uint8_t i = 0u; i < 4u; i++) {
        const float d = now.pos_mm[i] - ref.pos_mm[i];
        const float a = (d < 0.0f) ? -d : d;
        if (a > worst) { worst = a; }
    }
    /* 否定式比较兜底：NaN/Inf 差值同样判拒。 */
    if (!(worst <= CHASSIS_STILL_DELTA_MM)) {
        Dbg_Printf("STILLGATE entry fail d=%u\r\n", mission_still_delta_print(worst));
        return 0u;
    }
    Dbg_Printf("STILLGATE entry ok w=%u\r\n",
               (unsigned)(now.done_ms - ref.done_ms));
    return 1u;
}

/* 绑定类停稳核验（有完成事务可绑）：
   走 ChassisStill 合同全判据，仅 CHASSIS_STILL_WHEEL_STOPPED 放行。
   两拍均须当拍真实读回，参考时刻取读回完成之后。 */
static uint8_t mission_still_op_gate(void)
{
    ChassisStillEvidence_t ev;
    OdomCapture_t ref, now;
    const uint32_t bound = Motion_GetOpGeneration();

    if (bound == 0u || Motion_GetOpState() == MOTION_OP_NONE) {
        Dbg_Printf("STILLGATE none (no op)\r\n");    /* 无完成事务可背书 ⇒ 不给许可 */
        return 0u;
    }
    if (mission_still_sample(&ref) != MISSION_STILL_ALL_WHEELS) {
        Dbg_Printf("STILLGATE refread m=%u\r\n", (unsigned)ref.ok_mask);
        return 0u;   /* 参考拍未读齐：缓存旧轮位不算样本 */
    }
    ev.ref_valid = 1u;
    ev.ref_ms = ref.done_ms;   /* 读回**完成之后**的真实采样时刻（不是读之前） */
    if (mission_still_window(ref.done_ms) == 0u) {
        Dbg_Printf("STILLGATE abort\r\n");
        return 0u;
    }
    if (mission_still_sample(&now) != MISSION_STILL_ALL_WHEELS) {
        Dbg_Printf("STILLGATE evalread m=%u\r\n", (unsigned)now.ok_mask);
        return 0u;   /* 评估拍须为当拍真实成功读回 */
    }
    ev.now_ms = now.done_ms;
    for (uint8_t i = 0u; i < 4u; i++) {
        ev.wheel_pos_ref_mm[i] = ref.pos_mm[i];
        ev.wheel_pos_now_mm[i] = now.pos_mm[i];
        ev.wheel_age_ms[i] = now.done_ms - now.sample_ms[i];   /* 本次评估拍的真实采样时刻 */
    }
    ev.bound_generation = bound;
    ev.generation = Motion_GetOpGeneration();   /* 窗内被复位/新命令顶替 ⇒ 合同拒 */
    ev.in_flight = (uint8_t)((Motion_GetOpState() == MOTION_OP_IN_FLIGHT) ? 1u : 0u);
    ev.op_result = mission_still_op_result();
    ev.imu_valid = HWT_IsValid();
    ev.op_done_ms = Motion_GetOpDoneMs();
    ev.hold_ms = 0u;            /* 拒绝路径不回填 ⇒ 打印前先有定值 */
    {
        const ChassisStillState_t st = ChassisStill_Evaluate(&ev);
        Dbg_Printf("STILLGATE st=%d h=%u\r\n", (int)st, (unsigned)ev.hold_ms);
        return (st == CHASSIS_STILL_WHEEL_STOPPED) ? 1u : 0u;
    }
}

/* 受理类选择（见 mission.h）：
   · 有绑定 ⇒ 绑定类（全判据）；
   · 无绑定且属于路径入口（entry_allowed）⇒ 入口类（轮侧窗口证据）；
   · 无绑定但本路径内已有运动段 ⇒ 拒（旧许可被复位/新命令顶替，不降级放行）。 */
static uint8_t mission_still_gate_run(uint8_t entry_allowed)
{
    if (Motion_GetOpGeneration() != 0u && Motion_GetOpState() != MOTION_OP_NONE) {
        return mission_still_op_gate();
    }
    if (entry_allowed != 0u) { return mission_still_entry_observe(); }
    Dbg_Printf("STILLGATE none (no op)\r\n");
    return 0u;
}

/* 门拒绝时的显式故障停车：按 Chassis_Stop 带重试再停一次底盘，
   并打印 rc/f 供核对；随后由路径执行器中止本轮。 */
static void mission_still_fail_stop(void)
{
    const MotorBusStatus_t st = Chassis_Stop();
    Dbg_Printf("STILLGATE halt rc=%u f=%u\r\n",
               (unsigned)st, (unsigned)Chassis_GetStopFaultCount());
}

/* ---- 分段表执行器：返回 1=全表跑完，0=中止或动作超时 ---- */
static uint8_t mission_run_path(const MissionSeg_t *path, uint8_t n)
{
    /* 本路径最近一次已执行运动段的轴类（MISSION_AXIS_NONE 表示尚未执行运动段）。
       仅由运动段更新，非运动段（DELAY/SCAN_READ）既不重置也不作为停稳证据。 */
    uint8_t prev_axis = MISSION_AXIS_NONE;
    for (uint8_t i = 0; i < n; i++) {
        if (s_abort_req != 0u) { return 0; }   /* 段边界查中止 */
        const MissionSeg_t *seg = &path[i];
        Dbg_Printf("SEG %u t=%d p1=%.1f p2=%.1f\r\n",
                   (unsigned)i, (int)seg->type, (double)seg->p1, (double)seg->p2);
        const uint8_t axis = Mission_SegAxisClass((uint8_t)seg->type);
        /* 高速候选启用时，运动段前强制执行轮侧停稳门（策略见 mission.h）。 */
        if ((s_speed_cand.enabled != 0u) && (axis != MISSION_AXIS_NONE) &&
            (Mission_StillGateNeeded((uint8_t)seg->type, prev_axis) != 0u)) {
            if (mission_still_gate_run((prev_axis == MISSION_AXIS_NONE) ? 1u : 0u) == 0u) {
                Dbg_Printf("STILLGATE block seg=%u\r\n", (unsigned)i);
                mission_still_fail_stop();     /* 拒绝 = 显式停车 + 中止，不是静默 return */
                return 0;
            }
        }
        /* 段起始派发 acc 档：候选关闭时按 s_acc_ramp_by_type，启用时由候选配置接管。 */
        uint8_t acc_seg = s_acc_ramp_by_type[mission_acc_kind(seg->type)];
        (void)Mission_SegAcc(seg->type, &acc_seg);
        (void)Chassis_SetAccelRamp(acc_seg);
        switch (seg->type) {
        case SEG_STRAIGHT:
            /* 速度候选（默认关）：只有被显式点名的直行段才用候选巡航，其余走表值 */
            if (Motion_Straight(seg->p1, Mission_SegSpeed(i, seg->type, seg->p2)) != MOTION_OK) { return 0; }
            break;
        case SEG_TURN:
            if (Motion_Turn(seg->p1) != MOTION_OK) { return 0; }
            break;
        case SEG_LATERAL:
            if (Motion_Lateral(seg->p1, seg->p2) != MOTION_OK) { return 0; }
            break;
        case SEG_MOVE:
            /* 斜行：p1=前进mm、p2=侧移mm，沿程速度取全局 sv=。
               两轴皆 0 为空操作；非法或超时则中止整条路径。 */
            if (Motion_Move(seg->p1, seg->p2, Motion_GetMoveV()) != MOTION_OK) { return 0; }
            break;
        case SEG_MTURN:
            /* 直行旋转：p1=前进mm（负=倒退）、p2=转角deg（+逆时针），速度取全局 sv=；
               旋转日程全段线性铺开（s = prog/stop_at），到判停点转完。
               超时、读成功率守卫或物理进展不足均中止整条路径。 */
            if (Motion_MoveTurn(seg->p1, seg->p2, Motion_GetMoveV()) != MOTION_OK) { return 0; }
            break;
        case SEG_DELAY:
            /* 分片轮询控制台：静止段期间每 20ms 检查中止请求，
               收到中止立即 return，跳过后续段。 */
            {
                /* float→uint32 对负值为 UB（ARM 实际饱和为 0）；显式钳位防 p1<0 误配 */
                uint32_t remain = (seg->p1 > 0.0f) ? (uint32_t)seg->p1 : 0u;
                while (remain > 0u) {
                    VofaConsole_Process();
                    if (s_abort_req != 0u) { return 0; }
                    uint32_t slice = (remain > 20u) ? 20u : remain;
                    osDelay(slice);
                    remain -= slice;
                }
            }
            break;
        case SEG_SCAN_READ:
            mission_scan_read();
            break;
        default:
            Dbg_Printf("[MS] bad seg type %d, abort\r\n", (int)seg->type);
            return 0;
        }
        if (axis != MISSION_AXIS_NONE) {
            prev_axis = axis;   /* 只有运动段更新"最近运动段轴类"（非运动段既不清零也不作证据） */
        }
    }
    return (s_abort_req == 0u) ? 1u : 0u;
}

void Mission_Task(void)
{
    Mission_Init();

    for (;;)
    {
        /* IDLE：等启动，期间保持控制台命令响应（p=/v= 段参标定在此窗口生效） */
        mission_set_state(MISSION_IDLE);
        while (s_start_req == 0u) {
            VofaConsole_Process();
            osDelay(20);
        }
        s_start_req = 0;
        s_abort_req = 0;        /* IDLE 期间收到的 m=0 视为无效，清掉再发车 */
        s_round++;
        QR_ClearCode();         /* 防陈旧码：本轮只认发车后侧扫锁存的码 */

        /* m=3：把两批 const 表载入 RAM（仅显式触发，默认不激活）；
           载入后 s_path 即该表，重跑改发 m=1（不重载）以保留标定。 */
        if (s_mode_req == MISSION_MODE_FULL_B2) {
            mission_load_path(s_def_full_b2,
                              (uint8_t)(sizeof(s_def_full_b2) / sizeof(s_def_full_b2[0])));
        }

        mission_set_state(MISSION_RUN_PATH);
        uint8_t ok;
        if (s_mode_req == MISSION_MODE_RETURN) {
            ok = mission_run_path(s_def_return,
                                  (uint8_t)(sizeof(s_def_return) / sizeof(s_def_return[0])));
        } else {
            ok = mission_run_path(s_path, s_seg_count);
        }

        if (ok != 0u) {
            mission_set_state(MISSION_ROUND_DONE);
            Dbg_Printf("MS round %d done\r\n", (int)s_round);
        } else {
            mission_set_state(MISSION_ABORTED);
            Dbg_Printf("MS abort: reset to idle\r\n");
        }
        QR_ClearCode();         /* 轮次结束清锁存 */

        osDelay(MISSION_ROUND_GAP_MS);
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
   Mission05：单件全流程状态机与固定转移表。

   门控（GC1_MISSION05，默认未定义 = 0）：未启用时预处理后不含本段。
   启用需同时定义 GC1_MISSION05=1、GC1_WITH_RUN_QR=1、GC1_WITH_SINGLE_ITEM=1。

   转移表：
     WAIT→PRECHECK→STARTUP              新任务 START / 完整 profile / 控制许可
     TO_RAW / WAIT_TASK                 带新 run 的 QR 受理窗 + 规定扫码接近路线；
                                        路线完成且完整码锁定才进 RAW_WORK
     RESCAN                             未得码先真实停车；本 run 仅一次低速补扫
                                        （rescan_count 0..1，事件/重入不刷新）；
                                        新 QR 接收 generation；回真实 rejoin 点续接
     RAW_WORK                           color[0][0]→盘1 唯一 SiJob（动态分支）；
                                        LOCAL_CLEAR 实际完成 + 一次账户提交
     RAISE_OUT→TRANSFER                 实际 TOP/空爪后并行路线+工具准备；
                                        两路均完成且到站停稳
     FIELD_WORK→RAISE_IN→RETURN→
     FINALIZE→DONE                      DONE 只读发布，不由"路线走完"直接进入
     任意故障→STOPPING→FAULT_HOLD       撤所有子用途并持续停止；
                                        Init/NewRun 不能清除旧未决

   纪律：路线只经 mission_shared→Motion_Route*（绝不在 Tick 调阻塞 Motion_*）；
   QR 状态不直接触发电机；作业只经 SiRuntime_Submit/GetSnapshot/Cancel（Tick 由其
   owner 推进，本层不重复推进）；所有 profile/路线 id 来自 Mission05Config_t，
   无效配置直接拒绝。 */
#if defined(GC1_MISSION05) && GC1_MISSION05

#include <string.h>
#include "mission_shared.h"
#include "si_runtime.h"
#include "si_job_config.h"
#include "jetson_follow_codec.h"   /* 0x34 MISSION05_STATE 线上结构 */
#include "si_link.h"               /* 0x34 TX 槽（独立于取消/跟随槽） */

#if !GC1_WITH_RUN_QR
#error "Mission05 requires GC1_WITH_RUN_QR=1 (run-bound QR receiver)"
#endif
#if !defined(GC1_WITH_SINGLE_ITEM) || !GC1_WITH_SINGLE_ITEM
#error "Mission05 requires GC1_WITH_SINGLE_ITEM=1 (shared 04 job core)"
#endif

/* RESCAN 相内部步（对外仍只呈现契约相 MISSION05_RESCAN） */
#define M05_STEP_NONE          0u
#define M05_STEP_RESCAN_APPROACH 1u
#define M05_STEP_RESCAN_REJOIN   2u

typedef struct {
    /* 配置槽（Init 拷贝；运行/未决期间 Init 被忽略） */
    Mission05Config_t cfg;

    /* 固定请求/取消槽（Submit/Cancel 只拷贝，Tick 消费） */
    Mission05Request_t req_slot;
    volatile uint8_t start_pending;
    Dbg05Key_t cancel_slot;
    volatile uint8_t cancel_pending;

    /* 运行身份与状态 */
    uint8_t ready;               /* 首次 Init 后 GetSnapshot 才可用 */
    uint8_t run_live;            /* 1 = 运行/停止/保持中（Init 不可清） */
    Mission05Phase_t phase;
    uint8_t step;                /* RESCAN 内部步 */
    uint64_t controller_epoch;
    Dbg05Key_t run;
    uint16_t source_session;
    uint8_t source;
    uint32_t generation;         /* 已受理 run 计数（从 1 起） */
    Dbg05Receipt_t receipt;
    Dbg05Error_t error;

    /* 预算 */
    uint32_t t_start;
    uint32_t remaining_ms;
    uint8_t budget_valid;

    /* 目标（完整码锁定后填写；锁定前全 0） */
    Dbg05Target_t target;
    TaskCode_t code;
    uint8_t task_bound;
    uint8_t task_code_conflict;
    uint8_t start_consumed;
    uint8_t rescan_count;        /* 0..1；事件/重入不刷新 */
    uint8_t top_valid;

    /* 子用途（路线/工具经唯一共用件；扫码窗每窗独立锁实例） */
    MissionSharedScan_t scan[2]; /* [0]=首扫窗 [1]=补扫窗 */
    MissionSharedRouteUse_t route;
    MissionSharedToolUse_t tool;
    uint16_t route_id;           /* 最近一次路线 id（快照回读） */

    /* 作业（SiRuntime：Submit/GetSnapshot/Cancel，Tick 由其 owner 推进） */
    SiWorkKey_t job_work;
    uint8_t job_submitted;
    uint8_t job_cancel_requested;
    uint8_t job_have;
    uint8_t job_release_confirmed;
    SiJobSnapshot_t job_last;
    Dbg05Key_t station_work;

    /* 停止服务 */
    uint8_t stop_pending;
    uint8_t tool_hold_pending;

    /* 0x34 广播：相位迁移出帧（enter/fault/终局/WAIT 全零相）。
     * 广播序号不放本结构——Init memset 会清零，而记录链账本按 RFC1982 串号
     * 要求 snapshot_generation 严格前进（跨 Init/跨 run 不得重启）。 */
    uint8_t bcast_valid;         /* Init 后首拍必发（含 WAIT 全零相） */
    uint8_t bcast_phase;         /* 上次已受理广播的契约相（落后 = pending） */
} M05_t;

static M05_t s_m05;
static uint32_t s_m05_bcast_seq;   /* 0x34 snapshot_generation：跨 Init 持续 */

/* ---- 小工具 ---- */
static MissionSharedRunId_t m05_run_id(void)
{
    MissionSharedRunId_t id;
    id.controller_epoch = s_m05.controller_epoch;
    id.run = s_m05.run;
    id.config_version = s_m05.cfg.config_version;
    id.machine_id = s_m05.cfg.machine_id;
    return id;
}

static uint8_t m05_budget_expired(uint32_t now_ms)
{
    return (uint8_t)(s_m05.budget_valid != 0u &&
                     (uint32_t)(now_ms - s_m05.t_start) >= s_m05.cfg.total_budget_ms);
}

static uint32_t m05_run_deadline(void)
{
    return s_m05.t_start + s_m05.cfg.total_budget_ms;
}

/* 路线受理包装：成功返回 0；失败 *err_out 给因（供故障锁定）。
   ⚠ 每条路线一个**新**用途实例（用途终态后不复活）：先清槽再受理。 */
static uint8_t m05_route_start(uint16_t route_id, Dbg05Error_t *err_out)
{
    MissionSharedRunId_t id = m05_run_id();
    Dbg05Error_t err = DBG05_E_NONE;
    memset(&s_m05.route, 0, sizeof(s_m05.route));
    {
        Dbg05Receipt_t rc = MissionShared_RouteBegin(&s_m05.route, &id, route_id,
                                                     m05_run_deadline(), &err);
        if (rc == DBG05_RUNNING || rc == DBG05_QUEUED) { return 0u; }
    }
    if (err_out != NULL) {
        *err_out = (err != DBG05_E_NONE) ? err : DBG05_E_MOTION;
    }
    return 1u;
}

/* 工具用途受理包装：每个任务段一个新用途实例（用途终态后不复活，
 * 新段清槽重新受理）。只给只读用途请求；work/command/完整 profile
 * 由 MissionShared 从同一注册表补全，本层不猜数值。成功返回 0。 */
static uint8_t m05_tool_start(uint16_t profile_id, uint8_t step, Dbg05Error_t *err_out)
{
    MissionSharedToolRequest_t req;
    Dbg05Error_t err = DBG05_E_NONE;
    memset(&req, 0, sizeof(req));
    req.valid = true;
    req.controller_epoch = s_m05.controller_epoch;
    req.run = s_m05.run;
    req.config_version = s_m05.cfg.config_version;
    req.machine_id = s_m05.cfg.machine_id;
    req.jetson_session = s_m05.source_session;
    req.profile_id = profile_id;
    req.step = step;
    req.phase = (uint8_t)s_m05.phase;          /* 调用时当前真实相位，不由profile猜 */
    req.deadline_ms = m05_run_deadline();      /* 本 run 原 deadline，不续 */
    memset(&s_m05.tool, 0, sizeof(s_m05.tool));
    if (MissionShared_ToolBegin(&s_m05.tool, &req, &err) == DBG05_RUNNING) {
        return 0u;
    }
    if (err_out != NULL) {
        *err_out = (err != DBG05_E_NONE) ? err : DBG05_E_TOOL;
    }
    return 1u;
}

static Dbg05Error_t m05_map_si_status(SiStatus_t st)
{
    switch (st) {
    case SI_REJ_ARG:         return DBG05_E_ARGUMENT;
    case SI_REJ_NO_CAL:      return DBG05_E_CONFIG;
    case SI_REJ_DUPLICATE:   return DBG05_E_CONFLICT;
    case SI_REJ_BUS_BUSY:    return DBG05_E_BUSY;
    case SI_REJ_TASK_CODE:   return DBG05_E_TASK_CODE;
    case SI_REJ_CANCELLED:   return DBG05_E_CANCELED;
    default:                 return DBG05_E_CONTEXT;
    }
}

/* ---- 故障：撤所有子用途并持续停止（首错锁定；重复进入安全） ---- */
static void m05_fault(Dbg05Error_t err)
{
    if (s_m05.error == DBG05_E_NONE) { s_m05.error = err; }
    MissionShared_ScanEndWindow(&s_m05.scan[0]);
    MissionShared_ScanEndWindow(&s_m05.scan[1]);
    MissionShared_PairCancel(&s_m05.route, &s_m05.tool);
    if (s_m05.job_submitted != 0u && s_m05.job_cancel_requested == 0u) {
        (void)SiRuntime_Cancel(&s_m05.job_work);      /* 持料保持由 SiRuntime 保证（不松爪） */
        s_m05.job_cancel_requested = 1u;
    }
    s_m05.stop_pending = 1u;
    s_m05.receipt = DBG05_FAILED;
    if (s_m05.phase != MISSION05_STOPPING && s_m05.phase != MISSION05_FAULT_HOLD) {
        s_m05.phase = MISSION05_STOPPING;
    }
}

/* ---- 完整码锁定 → 目标（batch0/item0 契约；field_slot 来自码 pos，不来自颜色）---- */
static void m05_bind_code(const MissionSharedScan_t *scan)
{
    const TaskCode_t *c = MissionShared_ScanCode(scan);
    if (c == NULL) { m05_fault(DBG05_E_TASK_CODE); return; }
    s_m05.code = *c;
    s_m05.task_bound = 1u;
    if (scan->conflict) { s_m05.task_code_conflict = 1u; }   /* 只通知；锁定码不可变 */
    s_m05.target.batch_index = 0u;
    s_m05.target.item_index = 0u;
    s_m05.target.material_class = c->color[0][0];
    s_m05.target.vehicle_slot = 1u;                  /* 首件 → 车载台 1 号位（契约） */
    s_m05.target.field_slot = c->pos[0][0];
}

/* ---- 作业受理（计划表与完整码一致性现核，不改码不猜计划）---- */
static void m05_job_begin(uint16_t profile_id, uint32_t sub, uint8_t dynamic_raw,
                          uint32_t chassis_generation)
{
    SiWorkKey_t work;
    Dbg05Key_t derived;
    if (!MissionShared_DeriveWorkKey(&s_m05.run, sub, &derived)) {
        m05_fault(DBG05_E_RANGE); return;
    }
    work.epoch = derived.epoch;
    work.operation_id = derived.operation_id;
    SiJobSpec_t spec;
    if (!SiJobConfig_Select(profile_id, &work, s_m05.source_session,
                            chassis_generation, &spec)) {
        m05_fault(DBG05_E_CONFIG);                   /* profile 未注册 = 拒绝 */
        return;
    }
    if (dynamic_raw != 0u) {
        if (spec.kind != SI_JOB_RAW_DYNAMIC ||
            spec.target_class != s_m05.target.material_class || spec.target_class == 0u ||
            spec.target_index == 0u ||
            spec.dest.cls != SI_STATION_VEHICLE ||
            spec.dest.index != s_m05.target.vehicle_slot) {
            m05_fault(DBG05_E_TASK_CODE);
            return;
        }
    } else {
        if (spec.kind != SI_JOB_VEHICLE_TO_FIELD_TARGET ||
            spec.target_class != s_m05.target.material_class || spec.target_class == 0u ||
            spec.source.cls != SI_STATION_VEHICLE ||
            spec.source.index != s_m05.target.vehicle_slot ||
            spec.dest.cls != SI_STATION_FIELD_TARGET ||
            spec.dest.index != s_m05.target.field_slot) {
            m05_fault(DBG05_E_TASK_CODE);
            return;
        }
    }
    {
        const SiWorkKey_t parent = {s_m05.run.epoch, s_m05.run.operation_id};
        SiStatus_t st = SiRuntime_SubmitMissionWork(&spec, s_m05.controller_epoch, &parent);
        if (st != SI_OK) { m05_fault(m05_map_si_status(st)); return; }
    }
    s_m05.job_work = work;
    s_m05.job_submitted = 1u;
    s_m05.job_cancel_requested = 0u;
    s_m05.job_have = 0u;
    s_m05.station_work.epoch = work.epoch;
    s_m05.station_work.operation_id = work.operation_id;
}

/* ---- 作业推进（只读快照对账；返回 1=完成，0=运行中，-1=已故障）----
   require_release：FIELD 作业额外现核离爪确证（责任了结）。 */
static int m05_job_poll(uint8_t require_release)
{
    SiJobSnapshot_t snap;
    if (SiRuntime_GetSnapshot(&snap) &&
        snap.work_key.epoch == s_m05.job_work.epoch &&
        snap.work_key.operation_id == s_m05.job_work.operation_id) {
        s_m05.job_last = snap;
        s_m05.job_have = 1u;
    }
    if (s_m05.job_have == 0u) { return 0; }          /* owner 尚无快照：等待 */
    if (s_m05.job_last.terminal == SI_TERM_FAULT_HOLD) {
        s_m05.tool_hold_pending = 1u;                /* 负载保持，不松爪 */
        m05_fault(DBG05_E_CONTEXT);
        return -1;
    }
    if (s_m05.job_last.terminal == SI_TERM_FAILED) { m05_fault(DBG05_E_EVIDENCE); return -1; }
    if (s_m05.job_last.terminal == SI_TERM_CANCELLED) { m05_fault(DBG05_E_CANCELED); return -1; }
    if (s_m05.job_last.terminal == SI_TERM_SEAM_MISSING) { m05_fault(DBG05_E_CONTEXT); return -1; }
    if (s_m05.job_last.phase == SI_PH_DONE && s_m05.job_last.terminal == SI_TERM_DONE &&
        s_m05.job_last.local_clear_valid) {
        if (require_release != 0u) {
            if (!s_m05.job_last.release_confirmed) { m05_fault(DBG05_E_EVIDENCE); return -1; }
            s_m05.job_release_confirmed = 1u;
        }
        return 1;
    }
    return 0;
}

/* ---- PRECHECK：新任务 START / 完整 profile / 控制许可（全查完才放行）---- */
static Dbg05Error_t m05_precheck_error(void)
{
    const Mission05Config_t *c = &s_m05.cfg;
    uint16_t route_ids[5];
    uint8_t i;
    SiJobSpec_t spec;
    SiWorkKey_t probe;

    if (!c->valid || c->machine_id == 0u) { return DBG05_E_CONFIG; }
    route_ids[0] = c->to_raw_route_id;          route_ids[1] = c->to_field_route_id;
    route_ids[2] = c->return_route_id;          route_ids[3] = c->rescan_route_id;
    route_ids[4] = c->rescan_rejoin_route_id;
    for (i = 0u; i < 5u; i++) {
        if (route_ids[i] == 0u) { return DBG05_E_CONFIG; }
        if (!MissionShared_RoutePlanFind(route_ids[i], NULL)) { return DBG05_E_CONFIG; }
    }
    if (c->raw_follow_profile_id == 0u || c->raw_job_profile_id == 0u ||
        c->field_job_profile_id == 0u || c->transfer_out_profile_id == 0u ||
        c->return_in_profile_id == 0u) { return DBG05_E_CONFIG; }
    if (c->raw_plan.pre_pick_align_profile_id == 0u ||
        c->raw_plan.post_pick_fine_profile_id == 0u ||
        c->raw_plan.total_align_budget_ms == 0u) { return DBG05_E_CONFIG; }
    if (c->field_plan.pre_pick_align_profile_id == 0u ||
        c->field_plan.post_pick_fine_profile_id == 0u ||
        c->field_plan.total_align_budget_ms == 0u) { return DBG05_E_CONFIG; }
    if (c->total_budget_ms == 0u || c->task_code_budget_ms == 0u) { return DBG05_E_CONFIG; }
    if (MissionShared_ToolOps() == NULL) { return DBG05_E_MODE; }   /* 工具 owner 未接线 */
    if (!SiRuntime_Initialized()) { return DBG05_E_MODE; }          /* 作业核心未装配 */
    /* 作业 profile 注册性干跑（真实 work/代次在相内再取；只证"完整 profile"存在） */
    Dbg05Key_t derived;
    if (!MissionShared_DeriveWorkKey(&s_m05.run, MISSION_SHARED_SUB_JOB_RAW, &derived)) {
        return DBG05_E_RANGE;
    }
    probe.epoch = derived.epoch; probe.operation_id = derived.operation_id;
    if (!SiJobConfig_Select(c->raw_job_profile_id, &probe, s_m05.source_session, 1u, &spec)) {
        return DBG05_E_CONFIG;
    }
    if (!MissionShared_DeriveWorkKey(&s_m05.run, MISSION_SHARED_SUB_JOB_FIELD, &derived)) {
        return DBG05_E_RANGE;
    }
    probe.epoch = derived.epoch; probe.operation_id = derived.operation_id;
    if (!SiJobConfig_Select(c->field_job_profile_id, &probe, s_m05.source_session, 1u, &spec)) {
        return DBG05_E_CONFIG;
    }
    return DBG05_E_NONE;
}

static void m05_tick_precheck(uint32_t now_ms)
{
    Dbg05Error_t err = m05_precheck_error();
    if (err != DBG05_E_NONE) {
        /* 未动任何机构：整体拒绝回 WAIT（fail-closed，不做部分放行） */
        s_m05.receipt = DBG05_REJECTED;
        s_m05.error = err;
        s_m05.run_live = 0u;
        s_m05.phase = MISSION05_WAIT;
        return;
    }
    s_m05.start_consumed = 1u;                   /* 新任务 START 已消费 */
    s_m05.budget_valid = 1u;
    s_m05.t_start = now_ms;
    s_m05.remaining_ms = s_m05.cfg.total_budget_ms;
    s_m05.receipt = DBG05_RUNNING;
    s_m05.phase = MISSION05_STARTUP;             /* 等"已展开观察准备完成"事实，不重触发 */
}

/* STARTUP：只等工具 owner 的"已展开观察准备完成"事实（不再次重复第一按展开；
 * 本模块不触发展开、不发任何命令）。 */
static void m05_enter_to_raw(uint32_t now_ms);
static void m05_tick_startup(uint32_t now_ms)
{
    const MissionSharedToolOps_t *ops = MissionShared_ToolOps();
    if (m05_budget_expired(now_ms)) { m05_fault(DBG05_E_TIMEOUT); return; }
    if (ops != NULL && ops->startup_ready()) { m05_enter_to_raw(now_ms); }
}

/* ---- TO_RAW / WAIT_TASK / RESCAN ---- */
static void m05_enter_raw_work(void);

static void m05_enter_to_raw(uint32_t now_ms)
{
    MissionSharedRunId_t id = m05_run_id();
    Dbg05Error_t err = DBG05_E_NONE;

    MissionShared_ScanActivate(&s_m05.scan[0]);
    if (MissionShared_ScanBeginWindow(&s_m05.scan[0], &id, 0u,
                                      s_m05.cfg.task_code_budget_ms, now_ms,
                                      &err) != DBG05_QUEUED) {
        m05_fault(err != DBG05_E_NONE ? err : DBG05_E_TASK_CODE);
        return;
    }
    s_m05.route_id = s_m05.cfg.to_raw_route_id;
    if (m05_route_start(s_m05.cfg.to_raw_route_id, &err) != 0u) {
        m05_fault(err);
        return;
    }
    s_m05.phase = MISSION05_TO_RAW;
}

static void m05_enter_rescan(uint32_t now_ms)
{
    MissionSharedRunId_t id = m05_run_id();
    Dbg05Error_t err = DBG05_E_NONE;

    if (s_m05.rescan_count != 0u) {
        m05_fault(DBG05_E_TASK_CODE);            /* 本 run 只一次补扫：第二次即拒 */
        return;
    }
    s_m05.rescan_count = 1u;                     /* 事件/重入不刷新（只在 0→1 置位） */
    if (s_m05.route.active) {
        /* 未真实停车不许开新窗（正常转移表到不了这里；防御式 fail-closed） */
        MissionShared_RouteCancel(&s_m05.route);
        m05_fault(DBG05_E_MOTION);
        return;
    }
    MissionShared_ScanActivate(&s_m05.scan[1]);  /* 新窗 = 新接收 generation（新锁实例） */
    if (MissionShared_ScanBeginWindow(&s_m05.scan[1], &id, 1u,
                                      s_m05.cfg.task_code_budget_ms, now_ms,
                                      &err) != DBG05_QUEUED) {
        m05_fault(err != DBG05_E_NONE ? err : DBG05_E_TASK_CODE);
        return;
    }
    s_m05.route_id = s_m05.cfg.rescan_route_id;
    s_m05.step = M05_STEP_RESCAN_APPROACH;       /* 低速补扫接近（车已由前一路线真实停稳） */
    if (m05_route_start(s_m05.cfg.rescan_route_id, &err) != 0u) {
        m05_fault(err);
        return;
    }
    s_m05.phase = MISSION05_RESCAN;
}

static void m05_tick_to_raw(uint32_t now_ms)
{
    MissionSharedScanState_t st;
    if (m05_budget_expired(now_ms)) { m05_fault(DBG05_E_TIMEOUT); return; }
    st = MissionShared_ScanPoll(&s_m05.scan[0], now_ms);
    if (st == MISSION_SCAN_BOUND) { m05_bind_code(&s_m05.scan[0]); }
    MissionShared_RoutePoll(&s_m05.route, now_ms);
    if (s_m05.route.failed) { m05_fault(DBG05_E_MOTION); return; }
    if (!s_m05.route.done) { return; }           /* 路线未完成不转移 */
    if (s_m05.task_bound != 0u) { m05_enter_raw_work(); return; }
    if (s_m05.scan[0].state == MISSION_SCAN_DEAD) { m05_enter_rescan(now_ms); return; }
    s_m05.phase = MISSION05_WAIT_TASK;           /* 车已停，原窗继续等码 */
}

static void m05_tick_wait_task(uint32_t now_ms)
{
    MissionSharedScanState_t st;
    if (m05_budget_expired(now_ms)) { m05_fault(DBG05_E_TIMEOUT); return; }
    st = MissionShared_ScanPoll(&s_m05.scan[0], now_ms);
    if (st == MISSION_SCAN_BOUND) {
        m05_bind_code(&s_m05.scan[0]);
        m05_enter_raw_work();
        return;
    }
    if (st == MISSION_SCAN_DEAD) { m05_enter_rescan(now_ms); }
}

static void m05_tick_rescan(uint32_t now_ms)
{
    MissionSharedScanState_t st;
    Dbg05Error_t err;
    if (m05_budget_expired(now_ms)) { m05_fault(DBG05_E_TIMEOUT); return; }
    st = MissionShared_ScanPoll(&s_m05.scan[1], now_ms);
    if (st == MISSION_SCAN_BOUND) { m05_bind_code(&s_m05.scan[1]); }
    MissionShared_RoutePoll(&s_m05.route, now_ms);
    if (s_m05.route.failed) { m05_fault(DBG05_E_MOTION); return; }
    if (!s_m05.route.done) { return; }
    if (s_m05.step == M05_STEP_RESCAN_APPROACH) {
        if (s_m05.task_bound != 0u) {
            /* 回真实 rejoin 点续接（不重走旧相对距离：独立 rejoin 路线） */
            s_m05.route_id = s_m05.cfg.rescan_rejoin_route_id;
            s_m05.step = M05_STEP_RESCAN_REJOIN;
            if (m05_route_start(s_m05.cfg.rescan_rejoin_route_id, &err) != 0u) {
                m05_fault(err);
            }
            return;
        }
        if (s_m05.scan[1].state == MISSION_SCAN_DEAD) {
            m05_fault(DBG05_E_TASK_CODE);        /* 补扫窗也无码：没有第二次 */
        }
        /* 窗未死：停在补扫终点继续等码 */
        return;
    }
    /* REJOIN */
    if (s_m05.task_bound != 0u) { m05_enter_raw_work(); return; }
    if (s_m05.scan[1].state == MISSION_SCAN_DEAD) { m05_fault(DBG05_E_TASK_CODE); }
}

/* ---- RAW_WORK / FIELD_WORK（唯一 SiJob 两笔作业）---- */
static void m05_enter_raw_work(void)
{
    uint32_t gen = s_m05.route.motion_generation;
    if (s_m05.task_bound == 0u) { m05_fault(DBG05_E_TASK_CODE); return; }  /* 码未锁拒进 */
    if (gen == 0u) { m05_fault(DBG05_E_MOTION); return; }  /* 无到达代次=无停稳事实可绑 */
    /* 码已锁定、接近路线已完成：撤扫码受理窗（已锁码保持可读；接收者腾出给
     * 补扫窗/下一 run，异码冲突事实已在 bind 时拷入 task_code_conflict）。 */
    MissionShared_ScanEndWindow(&s_m05.scan[0]);
    MissionShared_ScanEndWindow(&s_m05.scan[1]);
    MissionShared_ScanActivate(NULL);
    m05_job_begin(s_m05.cfg.raw_job_profile_id, MISSION_SHARED_SUB_JOB_RAW, 1u, gen);
    if (s_m05.job_submitted != 0u) {
        s_m05.phase = MISSION05_RAW_WORK;
        s_m05.receipt = DBG05_RUNNING;
    }
}

static void m05_tick_raw_work(uint32_t now_ms)
{
    if (m05_budget_expired(now_ms)) { m05_fault(DBG05_E_TIMEOUT); return; }
    if (m05_job_poll(0u) == 1) {                 /* DONE + LOCAL_CLEAR + 一次账户提交 */
        Dbg05Error_t err = DBG05_E_NONE;
        if (m05_tool_start(s_m05.cfg.transfer_out_profile_id,
                           MISSION_TOOL_STEP_RAISE_OUT, &err) != 0u) {
            m05_fault(err);
            return;
        }
        s_m05.phase = MISSION05_RAISE_OUT;       /* 实际 TOP/空爪（工具 owner 证据） */
    }
}

static void m05_enter_field_work(void)
{
    uint32_t gen = s_m05.route.motion_generation;
    if (gen == 0u) { m05_fault(DBG05_E_MOTION); return; }
    m05_job_begin(s_m05.cfg.field_job_profile_id, MISSION_SHARED_SUB_JOB_FIELD, 0u, gen);
    if (s_m05.job_submitted != 0u) {
        s_m05.phase = MISSION05_FIELD_WORK;
        s_m05.receipt = DBG05_RUNNING;
    }
}

static void m05_tick_field_work(uint32_t now_ms)
{
    if (m05_budget_expired(now_ms)) { m05_fault(DBG05_E_TIMEOUT); return; }
    if (m05_job_poll(1u) == 1) {                 /* 真实释放 + LOCAL_CLEAR + 账户提交 */
        Dbg05Error_t err = DBG05_E_NONE;
        if (m05_tool_start(s_m05.cfg.return_in_profile_id,
                           MISSION_TOOL_STEP_RAISE_IN, &err) != 0u) {
            m05_fault(err);
            return;
        }
        s_m05.phase = MISSION05_RAISE_IN;
    }
}

/* ---- RAISE_OUT→TRANSFER（双分支）→RAISE_IN→RETURN→FINALIZE→DONE ---- */
static void m05_tick_raise_out(uint32_t now_ms)
{
    Dbg05Error_t err;
    if (m05_budget_expired(now_ms)) { m05_fault(DBG05_E_TIMEOUT); return; }
    MissionShared_ToolPoll(&s_m05.tool);
    if (s_m05.tool.failed) { m05_fault(DBG05_E_TOOL); return; }
    if (!s_m05.tool.done) { return; }
    s_m05.top_valid = 1u;
    /* TRANSFER：路线分支 + 工具平面准备分支并行（任一路先完成保持，
     * 另一路继续原 deadline；任一路故障两路一起撤）。工具分支 = θ/tele 在
     * 变化包络内准备（transfer_out_profile，TRANSFER_PREP 步）。 */
    s_m05.route_id = s_m05.cfg.to_field_route_id;
    if (m05_route_start(s_m05.cfg.to_field_route_id, &err) != 0u) {
        m05_fault(err);
        return;
    }
    if (m05_tool_start(s_m05.cfg.transfer_out_profile_id,
                       MISSION_TOOL_STEP_TRANSFER_PREP, &err) != 0u) {
        m05_fault(err);                          /* 路线一并撤（fault 内） */
        return;
    }
    s_m05.phase = MISSION05_TRANSFER;
}

static void m05_tick_transfer(uint32_t now_ms)
{
    Dbg05Error_t err = DBG05_E_NONE;
    MissionSharedPairState_t ps;
    if (m05_budget_expired(now_ms)) { m05_fault(DBG05_E_TIMEOUT); return; }
    ps = MissionShared_PairPoll(&s_m05.route, &s_m05.tool, m05_run_deadline(),
                                now_ms, &err);
    if (ps == MISSION_SHARED_PAIR_FAILED) {
        m05_fault(err != DBG05_E_NONE ? err : DBG05_E_MOTION);   /* 两路一起撤 */
        return;
    }
    if (ps == MISSION_SHARED_PAIR_DONE) {        /* 两路均完成且到站停稳（路线终态含停稳判） */
        m05_enter_field_work();
    }
}

static void m05_tick_raise_in(uint32_t now_ms)
{
    Dbg05Error_t err;
    if (m05_budget_expired(now_ms)) { m05_fault(DBG05_E_TIMEOUT); return; }
    MissionShared_ToolPoll(&s_m05.tool);
    if (s_m05.tool.failed) { m05_fault(DBG05_E_TOOL); return; }
    if (!s_m05.tool.done) { return; }
    s_m05.top_valid = 1u;                        /* 实际 TOP */
    s_m05.route_id = s_m05.cfg.return_route_id;
    if (m05_route_start(s_m05.cfg.return_route_id, &err) != 0u) {
        m05_fault(err);
        return;
    }
    s_m05.phase = MISSION05_RETURN;
}

static void m05_tick_return(uint32_t now_ms)
{
    if (m05_budget_expired(now_ms)) { m05_fault(DBG05_E_TIMEOUT); return; }
    MissionShared_RoutePoll(&s_m05.route, now_ms);
    if (s_m05.route.failed) { m05_fault(DBG05_E_MOTION); return; }
    if (!s_m05.route.done) { return; }
    {
        Dbg05Error_t err = DBG05_E_NONE;
        if (m05_tool_start(s_m05.cfg.return_in_profile_id,
                           MISSION_TOOL_STEP_FINAL, &err) != 0u) {
            m05_fault(err);
            return;
        }
        s_m05.phase = MISSION05_FINALIZE;        /* 工具终态 + 责任了结确认 */
    }
}

static void m05_tick_finalize(uint32_t now_ms)
{
    if (m05_budget_expired(now_ms)) { m05_fault(DBG05_E_TIMEOUT); return; }
    MissionShared_ToolPoll(&s_m05.tool);
    if (s_m05.tool.failed) { m05_fault(DBG05_E_TOOL); return; }
    if (!s_m05.tool.done) { return; }
    /* DONE 的前置全部现核（不由"路线走完"直接进入）：底盘停稳（返程路线终态）
       + 工具终态（本相工具用途完成）+ 爪/盘责任了结（FIELD 作业释放确证）。 */
    if (s_m05.route.done == 0u) { m05_fault(DBG05_E_MOTION); return; }
    if (s_m05.job_release_confirmed == 0u) { m05_fault(DBG05_E_EVIDENCE); return; }
    s_m05.phase = MISSION05_DONE;
    s_m05.receipt = DBG05_DONE;
    s_m05.run_live = 0u;                         /* 只读发布；可受理下一 run */
    MissionShared_ScanActivate(NULL);
}

/* ---- STOPPING → FAULT_HOLD（撤所有子用途并持续停止；无人能在此切片解除）---- */
static void m05_tick_stopping(uint32_t now_ms)
{
    uint8_t job_quiet;
    if (s_m05.route.active) { MissionShared_RoutePoll(&s_m05.route, now_ms); }
    if (s_m05.tool.active) { MissionShared_ToolPoll(&s_m05.tool); }
    if (s_m05.job_submitted != 0u) {             /* 撤单终态捕获：持料保持如实反映 */
        SiJobSnapshot_t snap;
        if (SiRuntime_GetSnapshot(&snap) &&
            snap.work_key.epoch == s_m05.job_work.epoch &&
            snap.work_key.operation_id == s_m05.job_work.operation_id) {
            s_m05.job_last = snap;
            s_m05.job_have = 1u;
            if (snap.terminal == SI_TERM_FAULT_HOLD || snap.load == SI_LOAD_HOLDING) {
                s_m05.tool_hold_pending = 1u;
            }
        }
    }
    job_quiet = (uint8_t)((s_m05.job_submitted == 0u) ||
                          (s_m05.job_have != 0u && s_m05.job_last.terminal != SI_TERM_NONE));
    if (s_m05.route.active == 0u && s_m05.tool.active == 0u && job_quiet != 0u) {
        s_m05.phase = MISSION05_FAULT_HOLD;
    }
}

/* ---- run 受理（Submit 槽消费；只拷贝身份，不动任何机构）---- */
static void m05_accept_request(void)
{
    const Mission05Request_t *r = &s_m05.req_slot;

    memset(&s_m05.route, 0, sizeof(s_m05.route));
    memset(&s_m05.tool, 0, sizeof(s_m05.tool));
    memset(&s_m05.scan[0], 0, sizeof(s_m05.scan[0]));
    memset(&s_m05.scan[1], 0, sizeof(s_m05.scan[1]));
    memset(&s_m05.job_last, 0, sizeof(s_m05.job_last));
    memset(&s_m05.target, 0, sizeof(s_m05.target));
    memset(&s_m05.code, 0, sizeof(s_m05.code));
    s_m05.controller_epoch = r->controller_epoch;
    s_m05.run = r->run;
    s_m05.source_session = r->source_session;
    s_m05.source = r->source;
    s_m05.generation++;
    s_m05.phase = MISSION05_PRECHECK;
    s_m05.step = M05_STEP_NONE;
    s_m05.receipt = DBG05_QUEUED;
    s_m05.error = DBG05_E_NONE;
    s_m05.route_id = 0u;
    s_m05.task_bound = 0u;
    s_m05.task_code_conflict = 0u;
    s_m05.start_consumed = 0u;
    s_m05.rescan_count = 0u;
    s_m05.top_valid = 0u;
    s_m05.job_submitted = 0u;
    s_m05.job_cancel_requested = 0u;
    s_m05.job_have = 0u;
    s_m05.job_release_confirmed = 0u;
    s_m05.stop_pending = 0u;
    s_m05.tool_hold_pending = 0u;
    s_m05.budget_valid = 0u;
    s_m05.remaining_ms = 0u;
    s_m05.run_live = 1u;
    MissionShared_ScanActivate(NULL);
}

/* ---- 0x34 MISSION05_STATE 广播构造与发布 ----
 * 相位迁移出帧：enter/fault/终局都要发，WAIT 全零相也发（记录链父账终结帧依赖）。
 * 字段映射：
 *   身份 = 当前快照 run 三元组（WAIT 相全零如实回显）；
 *   work_id 仅在本 run 已受理作业时回显 station_work.operation_id（未提交作业恒 0，
 *   避免跨 run 残留）；
 *   flags bit0..4 = start_consumed/task_bound/stop_pending/tool_hold_pending/
 *   remaining_budget_valid；
 *   warn_mask = 完整码解析告警位（未锁码 = 0）；task_code_raw = 锁定码原文 16B；
 *   snapshot_generation = 广播自身单调序号（每帧 +1，跨 Init 不清零）。
 * TX 槽满或 codec 编码拒 ⇒ 保留 pending（bcast_phase 落后），下拍以当前真值重试。 */
static bool m05_broadcast_publish(void)
{
    JetMission05State_t st;
    Mission05Snapshot_t snap;
    if (!Mission05_GetSnapshot(&snap)) { return false; }
    memset(&st, 0, sizeof(st));
    st.controller_epoch = snap.controller_epoch;
    st.run_epoch = snap.run.epoch;
    st.run_operation_id = snap.run.operation_id;
    st.phase = (uint16_t)snap.phase;
    st.error = (uint16_t)snap.error;
    st.receipt = (uint8_t)snap.receipt;
    st.flags = (uint8_t)((snap.start_consumed ? 0x01u : 0u) |
                         (snap.task_bound ? 0x02u : 0u) |
                         (snap.stop_pending ? 0x04u : 0u) |
                         (snap.tool_hold_pending ? 0x08u : 0u) |
                         (snap.remaining_budget_valid ? 0x10u : 0u));
    st.material = snap.target.material_class;
    st.vehicle_slot = snap.target.vehicle_slot;
    st.field_slot = snap.target.field_slot;
    st.batch = snap.target.batch_index;
    st.item = snap.target.item_index;
    st.work_id = (s_m05.job_submitted != 0u) ? snap.station_work.operation_id : 0u;
    st.route_id = snap.route_id;
    st.route_segment = snap.route_segment;
    st.remaining_ms = snap.remaining_budget_valid ? snap.remaining_budget_ms : 0u;
    memcpy(st.task_code_raw, s_m05.code.raw, sizeof(st.task_code_raw));
    st.warn_mask = s_m05.code.warn_mask;
    st.rescan_count = snap.rescan_count;
    st.snapshot_generation = ++s_m05_bcast_seq;
    return SiLink_QueueMission05State(&st);   /* false = 槽满/编码拒：pending 重试 */
}

/* ══════════ Mission05 对外五入口 ══════════ */
void Mission05_Init(const Mission05Config_t *cfg)
{
    if (s_m05.run_live != 0u) {
        return;                  /* 运行/STOPPING/FAULT_HOLD：Init 不能清旧未决 */
    }
    memset(&s_m05, 0, sizeof(s_m05));
    s_m05.ready = 1u;            /* 先清后置：ready 不得被 memset 抹掉 */
    if (cfg != NULL) { s_m05.cfg = *cfg; }
    s_m05.phase = MISSION05_WAIT;
    s_m05.receipt = DBG05_NONE;
    s_m05.error = DBG05_E_NONE;
}

Dbg05Receipt_t Mission05_Submit(const Mission05Request_t *req)
{
    if (req == NULL || !s_m05.cfg.valid) { return DBG05_REJECTED; }
    if (req->controller_epoch == 0u || req->run.epoch == 0u || req->run.operation_id == 0u ||
        req->source == 0u || req->source > 3u || req->source_session == 0u ||
        req->start_request_id == 0u) {
        return DBG05_REJECTED;
    }
    if (req->config_version != s_m05.cfg.config_version) { return DBG05_REJECTED; }
    if (s_m05.start_pending != 0u || s_m05.run_live != 0u) {
        uint8_t same = (uint8_t)(s_m05.req_slot.controller_epoch == req->controller_epoch &&
                                 s_m05.req_slot.run.epoch == req->run.epoch &&
                                 s_m05.req_slot.run.operation_id == req->run.operation_id &&
                                 s_m05.req_slot.source_session == req->source_session &&
                                 s_m05.req_slot.source == req->source &&
                                 s_m05.req_slot.start_request_id == req->start_request_id &&
                                 s_m05.req_slot.config_version == req->config_version);
        /* 同一 run 幂等（含 FAULT_HOLD 下重发：不重启）；异 run/异请求 BUSY */
        return same ? DBG05_QUEUED : DBG05_BUSY;
    }
    s_m05.req_slot = *req;       /* 拷贝到固定槽；Tick 消费 */
    s_m05.start_pending = 1u;
    return DBG05_QUEUED;
}

void Mission05_Tick(uint32_t now_ms)
{
    if (s_m05.ready == 0u) { return; }
    if (s_m05.start_pending != 0u && s_m05.run_live == 0u &&
        (s_m05.phase == MISSION05_WAIT || s_m05.phase == MISSION05_DONE)) {
        s_m05.start_pending = 0u;
        m05_accept_request();
    }
    if (s_m05.cancel_pending != 0u) {
        s_m05.cancel_pending = 0u;
        if (s_m05.run_live != 0u && s_m05.phase != MISSION05_DONE) {
            m05_fault(DBG05_E_CANCELED);
        }
    }
    if (s_m05.budget_valid != 0u) {              /* 快照余量读数（到期判在各活动相） */
        uint32_t used = now_ms - s_m05.t_start;
        s_m05.remaining_ms = (used >= s_m05.cfg.total_budget_ms)
                                 ? 0u : s_m05.cfg.total_budget_ms - used;
    }
    switch (s_m05.phase) {
    case MISSION05_PRECHECK:   m05_tick_precheck(now_ms); break;
    case MISSION05_STARTUP:    m05_tick_startup(now_ms); break;
    case MISSION05_TO_RAW:     m05_tick_to_raw(now_ms); break;
    case MISSION05_WAIT_TASK:  m05_tick_wait_task(now_ms); break;
    case MISSION05_RESCAN:     m05_tick_rescan(now_ms); break;
    case MISSION05_RAW_WORK:   m05_tick_raw_work(now_ms); break;
    case MISSION05_RAISE_OUT:  m05_tick_raise_out(now_ms); break;
    case MISSION05_TRANSFER:   m05_tick_transfer(now_ms); break;
    case MISSION05_FIELD_WORK: m05_tick_field_work(now_ms); break;
    case MISSION05_RAISE_IN:   m05_tick_raise_in(now_ms); break;
    case MISSION05_RETURN:     m05_tick_return(now_ms); break;
    case MISSION05_FINALIZE:   m05_tick_finalize(now_ms); break;
    case MISSION05_STOPPING:   m05_tick_stopping(now_ms); break;
    case MISSION05_WAIT:
    case MISSION05_DONE:
    case MISSION05_FAULT_HOLD:
    default:                   break;            /* 终态只读发布/保持 */
    }
    /* 相位迁移（含 Init 后首拍 WAIT 全零相）出 0x34。一拍至多一帧、
     * 发本拍终值（同一拍内连续迁移只发末态）；未受理（槽满）由 bcast_phase
     * 落后持续表达，下拍以当前真值重试。 */
    if (s_m05.bcast_valid == 0u || s_m05.bcast_phase != (uint8_t)s_m05.phase) {
        if (m05_broadcast_publish()) {
            s_m05.bcast_valid = 1u;
            s_m05.bcast_phase = (uint8_t)s_m05.phase;
        }
    }
}

Dbg05Receipt_t Mission05_Cancel(const Dbg05Key_t *run)
{
    uint8_t same;
    if (run == NULL || run->epoch == 0u || run->operation_id == 0u) { return DBG05_REJECTED; }
    if (s_m05.run_live == 0u && s_m05.start_pending == 0u) {
        same = (uint8_t)(s_m05.run.epoch == run->epoch &&
                         s_m05.run.operation_id == run->operation_id);
        if (same != 0u && s_m05.phase == MISSION05_DONE) { return DBG05_DONE; }  /* 幂等 */
        return DBG05_REJECTED;
    }
    if (s_m05.start_pending != 0u) {
        /* 已受理未消费（含 DONE 后的新请求）：run 键在请求槽，不比陈旧旧 run */
        same = (uint8_t)(s_m05.req_slot.run.epoch == run->epoch &&
                         s_m05.req_slot.run.operation_id == run->operation_id);
    } else {
        same = (uint8_t)(s_m05.run.epoch == run->epoch &&
                         s_m05.run.operation_id == run->operation_id);
    }
    if (same == 0u) { return DBG05_REJECTED; }
    if (s_m05.cancel_pending != 0u) { return DBG05_QUEUED; }     /* 幂等 */
    s_m05.cancel_slot = *run;
    s_m05.cancel_pending = 1u;
    return DBG05_QUEUED;
}

bool Mission05_GetSnapshot(Mission05Snapshot_t *out)
{
    if (out == NULL || s_m05.ready == 0u) { return false; }
    memset(out, 0, sizeof(*out));
    out->controller_epoch = s_m05.controller_epoch;
    out->run = s_m05.run;
    out->phase = s_m05.phase;
    out->receipt = s_m05.receipt;
    out->error = s_m05.error;
    out->target = s_m05.target;
    out->transfer.command = s_m05.route.command;
    out->transfer.kind =
        (s_m05.phase >= MISSION05_RAISE_OUT && s_m05.phase <= MISSION05_FIELD_WORK)
            ? DBG05_TRANSFER_TO_STATION
            : ((s_m05.phase >= MISSION05_RAISE_IN && s_m05.phase <= MISSION05_FINALIZE)
                   ? DBG05_TRANSFER_RETURN_IN : DBG05_TRANSFER_NONE);
    out->transfer.motion_command_id = s_m05.route.command.command_id;
    out->transfer.tool_command_id = s_m05.tool.command_id;
    out->transfer.motion_receipt = s_m05.route.done ? DBG05_DONE
                                   : s_m05.route.failed ? DBG05_FAILED
                                   : (s_m05.route.active ? DBG05_RUNNING : DBG05_NONE);
    out->transfer.tool_receipt = s_m05.tool.done ? DBG05_DONE
                                 : s_m05.tool.failed ? DBG05_FAILED
                                 : (s_m05.tool.active ? DBG05_RUNNING : DBG05_NONE);
    out->transfer.top_valid = (s_m05.top_valid != 0u);
    out->transfer.route_done = (s_m05.route.done != 0u);
    out->transfer.tool_ready = (s_m05.tool.done != 0u);
    out->transfer.stop_pending = (s_m05.stop_pending != 0u);
    out->transfer.tool_hold_pending = (s_m05.tool_hold_pending != 0u);
    out->station_work.epoch = s_m05.station_work.epoch;
    out->station_work.operation_id = s_m05.station_work.operation_id;
    out->generation = s_m05.generation;
    out->remaining_budget_ms = s_m05.remaining_ms;
    out->remaining_budget_valid = (s_m05.budget_valid != 0u);
    out->route_id = s_m05.route_id;
    out->route_segment = (uint16_t)s_m05.route.phase;    /* 活动路线的契约相；无路线 = 0 */
    out->task_bound = (s_m05.task_bound != 0u);
    out->rescan_count = s_m05.rescan_count;
    out->task_code_conflict = (s_m05.task_code_conflict != 0u);
    out->start_consumed = (s_m05.start_consumed != 0u);
    out->stop_pending = (s_m05.stop_pending != 0u);
    out->tool_hold_pending = (s_m05.tool_hold_pending != 0u);
    return true;
}

/* 只读访问器：供显示任务获取 RUN_QR 已锁定码；不改 run、不回填旧锁存、不接受任意外部码。 */
bool Mission05_GetTaskCode(TaskCode_t *out)
{
    if (out == NULL || s_m05.task_bound == 0u) { return false; }
    *out = s_m05.code;
    return true;
}

#endif /* GC1_MISSION05 */
