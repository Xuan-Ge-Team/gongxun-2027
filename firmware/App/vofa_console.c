/**
 * @file vofa_console.c
 * @brief VOFA+ 运行时调参控制台实现
 *
 * 接收：单字节 IT + 行缓冲（'\n' 或 '\r' 结束，与 MotorBus/HWT101 同模式）；
 * ISR 仅接收完整文本行到固定队列，解析/动作在已有任务上下文完成。
 * 应答由 Dbg_Printf 整条入队，经 USART6 IT 唯一发送者输出。
 */
#include "vofa_console.h"
#include "vofa_rx.h"

#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "usart.h"      /* huart6（CubeMX 生成） */
#include "hwt101.h"
#include "motion.h"
#include "chassis.h"   /* acc= X42 速度斜坡档位旋钮 */
#include "mission.h"
#include "dbg_print.h"
#include "servo.h"     /* g= 夹爪舵机手动标定命令 */
#include "dm4310.h"    /* e=/d=/q=/w= DM4310 CAN θ回转调试命令 */
#include "x42.h"       /* h=/o= X42 #5/#6 回零调试命令 */
#include "arm.h"       /* n= 位姿表 / a 到位查询 / x 臂急停 */
#include "arm_feedback_source.h" /* [POSE] wait fb= 错误码 */
#include "jetson_link_uart.h"  /* 视觉联调：y= 发 VISION_REQUEST / V|mode| 场景命令 */
#include "reset_diag.h"        /* 命令快照：复位后 [RST]/[OVF] 行能报出最后派发的那条命令 */
#if defined(GC1_NAV) && GC1_NAV
#include "mission_nav_routes.h"
#include "nav_pose_source.h"
#endif

#define CMD_BUF_MAX VOFA_RX_LINE_MAX
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
#include "field_mission.h"
#endif
#if GC1_WITH_SINGLE_ITEM
#include "si_runtime.h"
#include "si_runtime_factory.h"
#endif

static UART_HandleTypeDef *const s_huart = &huart6;
static uint8_t s_rx_byte;
static VofaRx_t s_rx;

/* ISR 只缓存命令，应答打印推迟到任务上下文（VofaConsole_Process）：
   Dbg_Printf 在 ISR 中调用会与任务打印争用 USART6 发送，造成输出交错/卡顿 */

void VofaConsole_Init(void)
{
    VofaRx_Init(&s_rx);
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}

/* 查询：打印当前全部可调参数 */
static void cmd_query(void)
{
    DbgTransportStats_t tx;
    Dbg_GetTransportStats(&tx);
    const uint32_t previous = __get_PRIMASK();
    __disable_irq();
    const uint32_t rx_bad = s_rx.overflow_lines + s_rx.queue_drops + s_rx.invalid_lines + s_rx.uart_errors;
    __set_PRIMASK(previous);
    Dbg_Printf("[DBG] q=%u drop=%u err=%u rx=%u\r\n",
               (unsigned)tx.queued, (unsigned)tx.dropped, (unsigned)tx.errors, (unsigned)rx_bad);
#if defined(GC1_NAV) && GC1_NAV
    Dbg_Printf("[NAV] epoch=%lu valid=%u why=%lu\r\n",
        (unsigned long)NavPoseSource_PoseEpoch(),(unsigned)NavPoseSource_Publishable(),
        (unsigned long)NavPoseSource_Reject());
#endif
    /* 拆两行以满足单行日志长度上限：
       [P] = 控制环参数（s/t/l/k/kt/kl/kc/kw）；
       [P2] = 提速/模式/整形参数（sm/sv/cx/wd/sj/wj）。
       仅在台架构建回显浮点参数，正式镜像可摘除 -u _printf_float。 */
#if GC1_DBG04_MODE == 1
    Dbg_Printf("[P] s=%.4f t=%.1f l=%.2f k=%.4f kt=%.4f kl=%.4f kc=%.4f kw=%.4f\r\n",
               (double)HWT_GetYawScale(),
               (double)Motion_GetTurnDeg(),
               (double)Motion_GetTurnLead(),
               (double)Motion_GetYawKp(),
               (double)Motion_GetTurnKp(),
               (double)Motion_GetLatKp(),
               (double)Motion_GetCoastK(),
               (double)Motion_GetTurnWMax());
    Dbg_Printf("[P2] sm=%u sv=%.0f cx=%d wd=%.3f sj=%.0f wj=%.2f\r\n",
               (unsigned)Motion_GetSettleMs(),
               (double)Motion_GetMoveV(),
               (int)Motion_GetCtMode(),
               (double)Motion_GetOmegaKd(),
               (double)Motion_GetVelJerk(),
               (double)Motion_GetOmegaJerk());
#endif
    /* IMU 两条通道的活性计数（独立第三行，比赛构建保留的只读查询口）：
       判读：y 与 w 应同量级同步增长（两型 1:1 交替，各 ≈205 帧/s）；
             w==0 而 y>0 ⇒ 0x52 解析/偏移异常；两者都不涨而 B 在涨 ⇒ 帧型/波特率不配；
             B==0 ⇒ 没接线/没供电；E>0 且 B 不涨 ⇒ 电气异常。
       注意：HWT_IsValid() 是上电闩锁、不是活性信号（见 hwt101.h），本行才是活性判据。 */
    Dbg_Printf("[IMU] y=%u w=%u B=%u E=%u\r\n",
               (unsigned)HWT_GetFrameCount(),
               (unsigned)HWT_GetOmegaFrameCount(),
               (unsigned)HWT_GetByteCount(),
               (unsigned)HWT_GetErrorCount());
}

/* 分段标定：p=<idx>,<val> 改段 p1 / v=<idx>,<val> 改段 p2（Mission RAM 表）
   idx 限幅 [0, Mission_GetSegCount())，ACK/NAK 回显（仅 IDLE 期有意义，
   跑表中改参下一轮才生效）。
   ⚠ p2 语义按段类型：直行/横移 = 速度 mm/s；SEG_ARC = 半径 mm；SEG_MOVE = 侧移 mm
   （速度走全局 sv=）——本函数不分支，只写值 */
static void cmd_seg_set(const char *cmd, uint8_t is_p1)
{
    const char *args = strchr(cmd, '=');
    if (args == NULL || args[1] == '\0') {
        Dbg_Printf("NAK %s\r\n", cmd);
        return;
    }
    args++;
    char *comma = strchr(args, ',');
    if (comma == NULL) {
        Dbg_Printf("NAK %s (need idx,val)\r\n", cmd);
        return;
    }
    char *end_i = NULL;
    char *end_v = NULL;
    long idx = strtol(args, &end_i, 10);
    float val = strtof(comma + 1, &end_v);
    if (end_i == args || end_i != comma) {           /* idx 必须为逗号前的完整整数 */
        Dbg_Printf("NAK %s (idx?)\r\n", cmd);
        return;
    }
    if (end_v == comma + 1) {                        /* val 不可解析 */
        Dbg_Printf("NAK %s (val?)\r\n", cmd);
        return;
    }
    if (idx < 0 || idx >= (long)Mission_GetSegCount()) {
        Dbg_Printf("NAK idx=%ld (0..%d)\r\n", idx, (int)Mission_GetSegCount() - 1);
        return;
    }
    uint8_t ok = is_p1 ? Mission_SetSegP1((uint8_t)idx, val)
                       : Mission_SetSegP2((uint8_t)idx, val);
    if (ok != 0u) {
        Dbg_Printf("ACK %c seg=%ld val=%.1f\r\n", is_p1 ? 'p' : 'v', idx, (double)val);
    } else {
        Dbg_Printf("NAK %s\r\n", cmd);
    }
}

/* 台架诊断：单次 0x36 读 + 原始应答帧转储（比赛构建剔除）。
   用途：车静止时对四台各读一次，横向比较帧结构与数值。
   输出：`RP a=<地址> st=<状态码> raw=<解析值> n=<帧长> <HEX...>`；
        st: 0=OK 1=TIMEOUT 2=MISMATCH 3=BAD_CRC 等（见 MotorBusStatus_t）。 */
static void cmd_dump_pos(uint8_t addr)
{
    static const char hexd[] = "0123456789ABCDEF";
    uint8_t rb[16];
    char hex[3u * 16u + 1u];
    uint16_t raw = 0;
    const MotorBusStatus_t st = X42_ReadPositionRaw(addr, &raw);
    uint16_t n = MotorBus_GetLastRx(rb, sizeof(rb));
    uint16_t m = (n > 16u) ? 16u : n;
    for (uint16_t i = 0u; i < m; i++) {
        hex[i * 3u + 0u] = hexd[(rb[i] >> 4) & 0x0Fu];
        hex[i * 3u + 1u] = hexd[rb[i] & 0x0Fu];
        hex[i * 3u + 2u] = 32;
    }
    hex[m * 3u] = '\0';
    Dbg_Printf("RP a=%u st=%d raw=%u n=%u %s\r\n",
               (unsigned)addr, (int)st, (unsigned)raw, (unsigned)n, hex);
}

/* 任务上下文执行待处理命令（在控制循环/任务空闲处周期调用，响应 <60ms） */
static void cmd_exec(const char *cmd);
/* 既有控制台的只读坐标登记，不是运动/存零入口；仅同X42 owner执行。 */
static bool confirm_theta_frame(const char *cmd)
{
#if GC1_WITH_SINGLE_ITEM
    if (cmd[0]=='a' && cmd[1]=='f' && cmd[2]=='=') {
        char *end;
        long turns=strtol(cmd+3,&end,10);
        bool ok=end!=cmd+3 && *end=='\0' && turns>=-4 && turns<=4 &&
                Arm03_ConfirmThetaFrame((int32_t)turns);
        Dbg_Printf("[FRAME] theta turns=%ld ok=%u\r\n",turns,(unsigned)ok);
        return true;
    }
#else
    (void)cmd;
#endif
    return false;
}


void VofaConsole_Process(void)
{
    Dbg_Service();
    char local[CMD_BUF_MAX];
    const uint32_t previous = __get_PRIMASK();
    __disable_irq();
    const int have_command = VofaRx_Pop(&s_rx, local, sizeof(local));
    __set_PRIMASK(previous);
    if (have_command != 0)
    {
        if (!VofaRx_ValidateCommand(local)) {
            Dbg_Printf("NAK %s (syntax)\r\n", local);
            return;
        }
        ResetDiag_MarkCmd(local);   /* 快照必须在派发前：卡死就发生在被派发的这条命令里 */
        cmd_exec(local);
    }
}

/* 台架请求身份：BENCH 来源使用本次上电内递增的非零 id 与非零本地会话
 * （session=0 会被 Arm03_Submit 身份门 E_SESSION 拒绝）。 */
#if GC1_DBG03_MODE != 0 || GC1_ARM_POSE_SAMPLING || GC1_DBG04_MODE == 1
static uint32_t s03_bench_id = 0u;
static uint32_t VofaConsole_NextBenchId(void)
{
    s03_bench_id++;
    if (s03_bench_id == 0u) { s03_bench_id = 1u; }
    return s03_bench_id;
}
#define VOFA_BENCH_SESSION 1u   /* 本次上电的本地会话（非桥会话；非零是身份硬合同） */
#endif

/* 解析一行命令（任务上下文，cmd 为 NUL 结尾行） */
static void cmd_exec(const char *cmd)
{
    if (confirm_theta_frame(cmd)) { return; }
#ifdef COMPETITION_BUILD
    /* 比赛构建必须在最前端拦截所有 fm=/sq= 运动/调参/发车注入：
       FieldMission_HandleVofaCmd 和下方 sq= 分支原本位于后面的白名单检查之前，
       不在这里先拦就会让 fm=go/fm=code/fm=step 在比赛中照常执行。 */
    if (strncmp(cmd, "fm=", 3) == 0 || strncmp(cmd, "sq=", 3) == 0 ||
        strncmp(cmd, "j=", 2) == 0 || strncmp(cmd, "aj=", 3) == 0) {
        Dbg_Printf("NAK %s (competition build)\r\n", cmd);
        return;
    }
#endif
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    if (FieldMission_HandleVofaCmd(cmd)) { return; }
#endif
#if GC1_DBG04_MODE == 1 || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
    /* 台架直发单件（只在本组合）：sq=1 起、sq=0 停；x（取消）同样会停。 */
    if (cmd[0] == 's' && cmd[1] == 'q' && cmd[2] == '=') {
        if (cmd[3] == '1' && cmd[4] == '\0') {
            Arm_BenchSeqSetPlaceOnly(0u);   /* 常规放置+取回 */
            Dbg_Printf(Arm_BenchSeqStart() ? "[SEQ] armed\r\n" : "NAK sq=1 (busy or theta range)\r\n");
        } else if (cmd[3] == '3') {
            /* sq=3<n>：n层连续码垛，缺省1=单层放置即停。
             * 车槽取料→环台对环精放→料留环里→空爪回车槽，层2自动抬料高叠放。 */
            uint8_t layers = 1u;
            bool ok = true;
            if (cmd[4] != '\0') {
                char *e = NULL;
                const long n = strtol(cmd + 4, &e, 10);
                if (e == cmd + 4 || *e != '\0' || n < 1 || n > 9) { ok = false; }
                else { layers = (uint8_t)n; }
            }
            if (!ok) { Dbg_Printf("NAK sq=3 (layers 1..9)\r\n"); }
            else { Dbg_Printf(Arm_BenchSeqStartStack(layers) ? "[SEQ] stack armed\r\n"
                                                             : "NAK sq=3 (busy or theta range)\r\n"); }
        } else if (cmd[3] == '2' && cmd[4] == '\0') {
            Dbg_Printf(Arm_BenchSeqStartWorkPick() ? "[SEQ] work-pick armed\r\n"
                                                  : "NAK sq=2 (arm busy)\r\n");
        } else if (cmd[3] == 'Z' && cmd[4] == '\0') {
            /* NAK 带具体分支码（1忙/2升降伸缩未停稳/3θ快照/4已使能/5使能帧） */
            Dbg_Printf(Arm_BenchThetaEnable()
                       ? "[SEQ] theta enable sent; verify THs=1\r\n"
                       : "NAK sq=Z why=%u\r\n", (unsigned)Arm_BenchThetaEnableWhy());
        } else if (cmd[3] == 'D' && cmd[4] == '\0') {
            /* 启动伸缩内回零+外伸停远：夹爪远离车体，全开不碰。 */
            Dbg_Printf(Arm_BenchSeqStartupHome()
                       ? "[SEQ] startup home armed\r\n"
                       : "NAK sq=D (busy or pose unavailable)\r\n");
        } else if (cmd[3] == 'Y') {
            /* sq=Y<slot>,<cdeg>：逐槽θ偏置（黄槽1/绿槽3右偏防磕后槽壁）。 */
            char *end = NULL;
            long slot = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == ',') {
                long cdeg = strtol(end + 1, &end, 10);
                if (*end == '\0' && Arm_BenchSeqSetSlotTrim((uint8_t)slot, (int32_t)cdeg)) {
                    /* setter 自报 ACK */
                } else { Dbg_Printf("NAK sq=Y (slot1..3,cdeg -2000..2000)\r\n"); }
            } else { Dbg_Printf("NAK sq=Y (slot,cdeg)\r\n"); }
        } else if (cmd[3] == 'r' && cmd[4] == '\0') {
            /* 持料回收：视觉放置中止后仍夹着料、相位机已在 IDLE 时使用。 */
            Dbg_Printf(Arm_BenchSeqReturnHome() ? "[SEQ] return-home armed\r\n"
                                               : "NAK sq=r (busy or no theta fb)\r\n");
        } else if (cmd[3] == 'w' && cmd[4] == '\0') {
            /* 环侧起步：臂已在环侧观察位（升降 24000 停稳），跳过回转直接对中+253。 */
            Dbg_Printf(Arm_BenchSeqStartWorkObserve() ? "[SEQ] ring-start armed\r\n"
                                                    : "NAK sq=w (busy/theta fb/lift not at observe)\r\n");
        } else if (cmd[3] == 'v' && cmd[4] == '\0') {
            Dbg_Printf(Arm_BenchSeqStartPlaceSample() ? "[SEQ] place sample armed\r\n"
                                                    : "NAK sq=v (no reference or pose)\r\n");
        } else if (cmd[3] == 'J' && cmd[4] == '\0') {
            Dbg_Printf(Arm_BenchSeqMatSampleArm() ? "[SEQ] mat sample jog armed\r\n"
                                                  : "NAK sq=J (chain busy)\r\n");
        } else if (cmd[3] == '0' && cmd[4] == '\0') {
            Arm_BenchSeqAbort();
            Dbg_Printf("[SEQ] stop requested\r\n");
        } else if (cmd[3] == 't') {
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= -8000 && v <= 8000) {
                Arm_BenchSeqTrimTheta((int32_t)v);
                Dbg_Printf("[SEQ] trim th=%ld\r\n", v);
            } else {
                Dbg_Printf("NAK sq=t (cdeg)\r\n");
            }
        } else if (cmd[3] == 'p') {
            /* 只调整回车放料角；取料角仍由 sq=t 设置，单位为电机侧 cdeg。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= -8000 && v <= 8000 &&
                Arm_BenchSeqSetReturnOffset((int32_t)v)) {
                Dbg_Printf("[SEQ] return offset=%ld cdeg\r\n", v);
            } else {
                Dbg_Printf("NAK sq=p (cdeg or busy)\r\n");
            }
        } else if (cmd[3] == 'H') {
            /* 回槽放料半径的小步验证；命令只设置下轮目标，不立即驱动电机。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= 88 && v <= 263 &&
                Arm_BenchSeqSetHomeTele((int32_t)v)) {
                Dbg_Printf("[SEQ] return tele=%ldp\r\n", v);
            } else {
                Dbg_Printf("NAK sq=H (88..263p or busy)\r\n");
            }
        } else if (cmd[3] == 'x') {
            /* 回转外伸工作位设置（空闲时使用实际到位值，确认后跨件保留到断电）。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && Arm_BenchSeqSetRotTele((int32_t)v)) {
                Dbg_Printf("[SEQ] rot tele confirmed=%ldp\r\n", v);
            } else {
                Dbg_Printf("NAK sq=x (pulse 0..3700, arm idle)\r\n");
            }
        } else if (cmd[3] == 'T') {
            /* sq=T<pulse>：回转前归顶目标覆盖。默认=顶2400；
             * 观察位/接触位/终点泊位不受影响。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= 0 && v <= 132000) {
                Arm_BenchSeqSetSwingLift((int32_t)v);
            } else {
                Dbg_Printf("NAK sq=T (pulse 0..132000)\r\n");
            }
        } else if (cmd[3] == 'O') {
            /* sq=O<pulse>：环侧观察高度覆盖（PRE_APPROACH/WORK_APPROACH/CLEAR/
             * REOBSERVE 及 sq=w/sq=v；默认=24000）。槽侧 OBSERVE 固定不跟随。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= 0 && v <= 132000) {
                Arm_BenchSeqSetRingObserveLift((int32_t)v);
            } else {
                Dbg_Printf("NAK sq=O (pulse 0..132000)\r\n");
            }
        } else if (cmd[3] == 'S') {
            /* sq=S<deg/s>：回转θ速度覆盖（30..150，默认=90；
             * 只改回转段，观察/微调速度不变）。 */
            char *end = NULL;
            const float v = strtof(cmd + 4, &end);
            if (end != cmd + 4 && *end == '\0') {
                Arm_BenchSeqSetSwingSpeed(v);
            } else {
                Dbg_Printf("NAK sq=S (30..150 deg/s)\r\n");
            }
        } else if (cmd[3] == 'B') {
            /* sq=B[色序]：B转盘抓取腿（预降+停稳即抓→复用回槽链）。色 1红2黄4绿。
             * 单色 sq=B2；多色 sq=B214 一次派发整批，放完一色固件内部立即衔接下一色。
             * 缺省红。前提：底盘对位停稳、θ/tele 在工作位、sq=Q 已设；y=5 预览时先 y=4。 */
            uint8_t b_colors[3];
            uint8_t b_n = 0u;
            bool b_ok = true;
            if (cmd[4] == '\0') {
                b_colors[0] = 1u; b_n = 1u;
            } else {
                for (const char *p = cmd + 4; *p != '\0'; p++) {
                    if ((*p != '1' && *p != '2' && *p != '4') || b_n >= 3u) { b_ok = false; break; }
                    b_colors[b_n++] = (uint8_t)(*p - '0');
                }
            }
            if (!b_ok || b_n == 0u) {
                Dbg_Printf("NAK sq=B (color 1/2/4, <=3)\r\n");
            } else if (Arm_BenchSeqBusy()) {
                /* 先拒绝重复启动，不能先改掉正在下探的任务色/车槽再报busy。 */
                Dbg_Printf("NAK sq=B (busy)\r\n");
            } else {
                Dbg_Printf(Arm_BenchSeqStartTtBatch(b_colors, b_n) ? "[SEQ] tt armed\r\n"
                                                                   : "NAK sq=B (busy/theta fb/no sq=Q)\r\n");
            }
        } else if (cmd[3] == 'b' || cmd[3] == 'P' || cmd[3] == 'Q' || cmd[3] == 'W' || cmd[3] == 'G') {
            /* B转盘腿配置（局部变量与既有分支同形以利栈槽复用，cmd_exec 在 X42Task 最坏栈链上）：
             * sq=b<pulse> 观察高度（默认29333）
             * sq=P<pulse> 预降高度（0=不预降；净空确认后才设非零）
             * sq=Q<pulse> 抓取接触高度（1..132000 必填，sq=B 前设置）
             * sq=W<px>    夹持窗 10..80px（扇区=3×；[TT] 日志输出速度/窗计数）
             * sq=G<us>    闭爪力度 900..2500us（默认1980） */
            long lo = 0, hi = 132000;
            char *end = NULL;
            long v;
            if (cmd[3] == 'W') { lo = 10; hi = 80; }
            else if (cmd[3] == 'G') { lo = 900; hi = 2500; }
            v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= lo && v <= hi) {
                if (cmd[3] == 'b')      { Arm_BenchSeqSetTtObserveLift((int32_t)v); }
                else if (cmd[3] == 'P') { Arm_BenchSeqSetTtPredescLift((int32_t)v); }
                else if (cmd[3] == 'Q') { Arm_BenchSeqSetTtGrabLift((int32_t)v); }
                else if (cmd[3] == 'G') { (void)Arm_BenchSeqSetGripGrab((int32_t)v); }
                else                    { (void)Arm_BenchSeqSetTtGripPx((int32_t)v); }
            } else {
                Dbg_Printf("NAK sq=b/P/Q/W/G\r\n");
            }
        } else if (cmd[3] == 'l') {
            /* sq=l<pulse>：单轴升降绝对定位（发 0 即回顶）。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= 0 && v <= 132000) {
                (void)Arm_BenchSeqLiftTo((int32_t)v);
            } else {
                Dbg_Printf("NAK sq=l (pulse 0..132000)\r\n");
            }
        } else if (cmd[3] == 'z') {
            /* sq=z<cdeg>：θ 绝对单发（原路返回/手调），不推进序列。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= -70000 && v <= 70000) {
                Dbg_Printf(Arm_BenchThetaTo((int32_t)v) ? "[SEQ] theta ok\r\n" : "NAK sq=z (busy)\r\n");
            } else {
                Dbg_Printf("NAK sq=z (cdeg -70000..70000)\r\n");
            }
        } else if (cmd[3] == 'R') {
            /* sq=R<cdeg>：θ 相对单发（负=车头侧有向回转，B链RETURN同语义）。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= -72000 && v <= 72000) {
                Dbg_Printf(Arm_BenchThetaRel((int32_t)v) ? "[SEQ] theta rel ok\r\n"
                                                          : "NAK sq=R (busy/fb/range)\r\n");
            } else {
                Dbg_Printf("NAK sq=R (cdeg -72000..72000)\r\n");
            }
        } else if (cmd[3] == 'c') {
            /* sq=c<pulse>：车上/源端接触深度（抓料与回放共用）。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v > 0 && v <= 132000) {
                Arm_BenchSeqSetSrcContact((int32_t)v);
                Dbg_Printf("[SEQ] src contact=%ld\r\n", v);
            } else {
                Dbg_Printf("NAK sq=c (pulse 1..132000)\r\n");
            }
        } else if (cmd[3] == 'o') {
            /* sq=o<us>：夹爪单发（台架松料/夹紧用，不推进序列）。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= 500 && v <= 2500) {
                Arm_BenchGripSetUs((uint16_t)v);
            } else {
                Dbg_Printf("NAK sq=o (us 500..2500)\r\n");
            }
        } else if (cmd[3] == 'g') {
            /* sq=g<us>：车/槽取料夹爪开度。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= 500 && v <= 2500) {
                Arm_BenchSeqSetSlotOpen((uint16_t)v);
                Dbg_Printf("[SEQ] slot open=%ldus\r\n", v);
            } else {
                Dbg_Printf("NAK sq=g (us 500..2500)\r\n");
            }
        } else if (cmd[3] == 'd') {
            /* sq=d<pulse>：工作区放置/取回深度（PLACE/REDESCEND 共用）。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && v >= 0 && v <= 132000) {
                Arm_BenchSeqSetWorkContact((int32_t)v);
            } else {
                Dbg_Printf("NAK sq=d (pulse 0..132000)\r\n");
            }
        } else if (cmd[3] == 'A' || cmd[3] == 'K') {
            /* sq=A<lat_mm/px>,<fwd_mm/px>：整车对环底盘增益（对准时伸缩保持最远外侧、
             * θ 保持扫码侧，由底盘调前后/左右）。
             * dy×lat→横移靠近/远离台面、dx×fwd→前后沿环排。
             * sq=A0,0 = 关闭：PRE_APPROACH 完成后走 PRE_SERVO 路径。
             * sq=K<lat>,<fwd>：B 对位双轴增益（与 A 同构轴配对），
             * 单轴累计预算 40mm；不收预算参数。 */
            char *end = NULL;
            const float glat = strtof(cmd + 4, &end);
            if (end != cmd + 4 && *end == ',' && end[1] != '\0') {
                const float gfwd = strtof(end + 1, &end);
                if (*end == '\0' && cmd[3] == 'K') {
                    Dbg_Printf(Arm_BenchSeqSetTtAlign(glat, gfwd)
                               ? "[SEQ] tt align configured\r\n"
                               : "NAK sq=K (lat,fwd gains, idle)\r\n");
                } else if (*end == '\0' && Arm_BenchSeqSetChassisGain(glat, gfwd)) {
                    Dbg_Printf("[SEQ] chassis gain lat(dy)=%.3f fwd(dx)=%.3f mm/px\r\n",
                               (double)glat, (double)gfwd);
                } else {
                    Dbg_Printf("NAK sq=A (|gain|<=10, finite)\r\n");
                }
            } else {
                Dbg_Printf("NAK sq=A (lat,fwd mm/px)\r\n");
            }
        } else if (cmd[3] == 'M') {
            /* 独立单轴定距标定，不注入假增益，不进入sq=1抓放链。 */
            char *end = NULL;
            const float fwd = strtof(cmd + 4, &end);
            if (end != cmd + 4 && *end == ',' && end[1] != '\0') {
                const char *second = end + 1;
                const float lat = strtof(second, &end);
                if (end != second && *end == '\0' && Arm_BenchChassisStep(fwd, lat)) {
                    Dbg_Printf("[CAL] chassis step done\r\n");
                } else {
                    Dbg_Printf("NAK sq=M (idle, one axis <=40mm, motion OK)\r\n");
                }
            } else {
                Dbg_Printf("NAK sq=M (fwd_mm,lat_mm)\r\n");
            }
        } else if (cmd[3] == 'N') {
            /* sq=N<1..3>：设目标环——底盘对环/ref253/254 对准该环心，塔吊固定、底盘微调。
             * 三色码垛槽N→环N 逐环设；默认2保持台架单件。setter 自报 target ring。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end == cmd + 4 || *end != '\0' || !Arm_BenchSeqSetTargetRing((uint8_t)v)) {
                Dbg_Printf("NAK sq=N (ring 1..3)\r\n");
            }
        } else if (cmd[3] == 'U') {
            /* sq=U<1..3>：取料源槽（槽N→环N）；起步须在该槽上方。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end == cmd + 4 || *end != '\0' || !Arm_BenchSeqSetSourceSlot((uint8_t)v)) {
                Dbg_Printf("NAK sq=U (slot 1..3)\r\n");
            }
        } else if (cmd[3] == 'C') {
            /* sq=C<1|2|4>：设本件任务色（1红2黄4绿），取回对料/254持料精调共用，
             * 不启动B链（颜色独立于环号/槽序）。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end == cmd + 4 || *end != '\0' || (v != 1 && v != 2 && v != 4)) {
                Dbg_Printf("NAK sq=C (color 1/2/4)\r\n");
            } else {
                Arm_BenchSeqSetTtColor((uint8_t)v);
            }
        } else if (cmd[3] == 'L') {
            /* sq=L<cdeg>：工作区精调θ累计安全界（相对观察基准），
             * 0=仅单步钳位；默认3600。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end == cmd + 4 || *end != '\0' || v < 0 || v > 36000) {
                Dbg_Printf("NAK sq=L (0..36000 cdeg)\r\n");
            } else {
                Arm_BenchSeqSetFineThLimit((int32_t)v);
            }
        } else if (cmd[3] == 'I') {
            /* sq=I<px>：环距像素（邻环导航：目标环不可见时按邻环+环距推算目标偏移）。
             * 0=禁用邻环导航；默认200。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end == cmd + 4 || *end != '\0' || v < 0 || v > 2000) {
                Dbg_Printf("NAK sq=I (0..2000 px)\r\n");
            } else {
                Arm_BenchSeqSetRingPitch((int32_t)v);
            }
        } else if (cmd[3] == 'V') {
            /* sq=V<色序>：批量取回全闭环 环1→槽1…环N→槽N，色序跟任务（1红2黄4绿，
             * 如 V214=环1黄→槽1/环2红→槽2/环3绿→槽3）。 */
            uint8_t colors[3];
            uint8_t n = 0u;
            bool ok = (cmd[4] != '\0');
            for (const char *p = cmd + 4; *p != '\0'; ++p) {
                if ((*p != '1' && *p != '2' && *p != '4') || n >= 3u) { ok = false; break; }
                colors[n++] = (uint8_t)(*p - '0');
            }
            if (!ok || !Arm_BenchSeqStartRetrieveBatch(n, colors)) {
                Dbg_Printf("NAK sq=V (color seq 1/2/4, 1..3)\r\n");
            }
        } else if (cmd[3] == 'F') {
            /* sq=F<1..3>：批量三色一次连放 槽1→环1…槽N→环N；起步须在槽1上方。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end == cmd + 4 || *end != '\0' ||
                !Arm_BenchSeqStartPlaceBatch((uint8_t)v)) {
                Dbg_Printf("NAK sq=F (1..3, idle, at slot1)\r\n");
            }
        } else if (cmd[3] == 'e') {
            /* 升降 #5 使能/失能：发完回读 0x3A 状态位，
             * 不只凭发送返回值推定已受理。 */
            char *end = NULL;
            long v = strtol(cmd + 4, &end, 10);
            if (end != cmd + 4 && *end == '\0' && (v == 0 || v == 1)) {
                const uint8_t addr = 5u;      /* #5 升降（arm.c ARM_ADDR_LIFT 同一地址） */
                const MotorBusStatus_t st = X42_Enable(addr, (uint8_t)v);
                uint8_t flag = 0u;
                const MotorBusStatus_t st2 = X42_ReadStatusFlag(addr, &flag);
                Dbg_Printf("[LIFT] en=%ld send=%d readback=%d flag=0x%02X\r\n",
                           v, (int)st, (int)st2, (unsigned)flag);
            } else {
                Dbg_Printf("NAK sq=e (0|1)\r\n");
            }
        } else {
            Dbg_Printf("NAK sq (1/0/t/To/x/d/e0-1/l/p)\r\n");
        }
        return;
    }
#endif
    /* 无参命令 */
    if (cmd[0] == '?') { cmd_query(); return; }
#if defined(GC1_NAV) && GC1_NAV
    if(cmd[0]=='n' && cmd[1]=='a' && (cmd[2]=='=' || cmd[2]==' ')) {
#ifdef COMPETITION_BUILD
        Dbg_Printf("NAK na (competition build)\r\n");
#else
        /* Operator has placed the stopped vehicle at this measured anchor.
         * Scheduling does not claim that the future odometry/IMU sample arrived. */
        unsigned id=(unsigned)strtoul(cmd+3,NULL,10);
        bool accepted=id>0u && id<=65535u && MissionNav_ReanchorAt((uint16_t)id,HAL_GetTick());
        Dbg_Printf("[NAV] anchor=%u accepted=%u epoch=%lu valid=%u\r\n",id,(unsigned)accepted,
            (unsigned long)NavPoseSource_PoseEpoch(),(unsigned)NavPoseSource_Publishable());
#endif
        return;
    }
#endif
#if GC1_WITH_SINGLE_ITEM
    if(cmd[0]=='x' && cmd[1]=='\0') {
        TeleHome_Cancel();
#if GC1_DBG04_MODE == 1
        Arm_BenchSeqAbort();   /* 取消优先：直发序列不再发新目标（已发目标由驱动器自停） */
#endif
        SiJobSnapshot_t work;
        if(SiRuntime_GetSnapshot(&work) && SiWorkKeyValid(&work.work_key)) {
            (void)SiRuntime_Cancel(&work.work_key);
        } else {
            static uint32_t cancel_id;
            if(cancel_id!=UINT32_MAX) {
                Arm03Request_t r={.session=1,.id=++cancel_id,.source=ARM03_BENCH,.op=ARM03_CANCEL};
                (void)Arm03_Submit(&r);
            }
        }
        return;
    }
    if(cmd[0]=='a' && cmd[1]=='\0') {
        Dbg_Printf("[TH] state=%u reason=%s\r\n", (unsigned)TeleHome_State(),
                   TeleHome_Reason() != NULL ? TeleHome_Reason() : "waiting for PA5 release");
        Arm03Snapshot_t s;
        if(Arm03_GetSnapshot(&s)) {
            Dbg_Printf("[SI] arm=%u stop=%u hold=%u\r\n",(unsigned)s.state,
                       (unsigned)s.stop_pending,(unsigned)s.theta_hold_pending);
            Dbg_Printf("[SI] rc=%u err=%u id=%lu gen=%lu\r\n", (unsigned)s.receipt,
                       (unsigned)s.error, (unsigned long)s.request.id, (unsigned long)s.generation);
        }
#if GC1_ARM_POSE_SAMPLING || (GC1_DBG04_MODE == 1)
        Arm03Feedback_t pose;
#if GC1_DBG04_MODE == 1
        int32_t th = 0, lift = 0, tele = 0;
        /* 放置采样必须使用台架运动相同的原始反馈坐标系。 */
        if (Arm_BenchSeqPlaceSampleActive()) {
            if (Arm_BenchSeqSamplePose(&th, &lift, &tele)) {
                Dbg_Printf("[POSE] th_cdeg=%ld lift_p=%ld tele_p=%ld\r\n",
                           (long)th, (long)lift, (long)tele);
            } else {
                /* 等待行携带具体卡点位掩码：
                 * bit0=lift原始读数失效 bit1=tele失效 bit2=DM快照无效 bit3=DM过期。 */
                Dbg_Printf("[POSE] wait why=%u\r\n", (unsigned)Arm_BenchSeqSamplePoseWhy());
            }
        } else
#endif
#if GC1_DBG04_MODE == 1
        if (Arm_BenchSeqRawPose(&th, &lift, &tele)) {
            /* 物料采样不需 sq=v：同原始反馈坐标系只读输出。 */
            Dbg_Printf("[POSE] th_cdeg=%ld lift_p=%ld tele_p=%ld\r\n",
                       (long)th, (long)lift, (long)tele);
        } else
#endif
        if (ArmFeedbackSource_ReadAxes(&pose)) {
            Dbg_Printf("[POSE] th_cdeg=%ld lift_p=%ld tele_p=%ld\r\n",
                       (long)lroundf(pose.theta_deg * 100.0f),
                       (long)pose.lift_pulse, (long)pose.tele_pulse);
        } else {
            Dbg_Printf("[POSE] wait fb=%u\r\n", (unsigned)ArmFeedbackSource_GetError());
        }
#endif
        return;
    }
#if GC1_ARM_POSE_SAMPLING
    /* 同一X42 owner里的采样命令；不打开m=/START/存零/寻底等旧入口。
     * h=/o= 只用于台架 #6 碰撞回零触发与回零标志读取（X42_OriginReturn/
     * X42_ReadHomeFlag，已有函数）；比赛流程由 START 后回零步骤承担，不靠控制台。 */
    if (!((cmd[0]=='a' && cmd[1]=='j' && cmd[2]=='=') || (cmd[0]=='g' && cmd[1]=='=') ||
          (cmd[0]=='h' && cmd[1]=='=') || (cmd[0]=='o' && cmd[1]=='='))) {
        Dbg_Printf("NAK %s (pose sampling: ? / a / aj= / g= / h= / o= / x)\r\n", cmd);
        return;
    }
    Arm03Snapshot_t state;
    if (!Arm03_GetSnapshot(&state) || state.state != ARM03_WAIT ||
        state.stop_pending || state.theta_hold_pending) {
        Dbg_Printf("NAK %s (arm busy; use a or x)\r\n", cmd);
        return;
    }
#else
    /* 台架放行视觉请求、放置采样点动（由 Arm03 限定相位及轴）以及
     * #6 伸缩碰撞回零触发与标志读取（h=/o=）。 */
    if (!(((GC1_DBG04_MODE) == 1) &&
          ((cmd[0] == 'y' && cmd[1] == '=') ||
           (cmd[0] == 'h' && cmd[1] == '=') ||
           (cmd[0] == 'o' && cmd[1] == '=') ||
           (cmd[0] == 'a' && cmd[1] == 'j' && cmd[2] == '=')))) {
#if (GC1_DBG04_MODE) == 1
        Dbg_Printf("NAK %s (single-item: only ? / a / x / y= / aj= / h= / o=)\r\n", cmd);
#else
        Dbg_Printf("NAK %s (single-item: only ? / a / x)\r\n", cmd);
#endif
        return;
    }
#endif
#endif

#if GC1_DBG03_MODE != 0
    /* ---- 控制台白名单 ----
     * GC1_DBG03_MODE != 0 构建只允许：只读查询（? / a 无参）、
     * aj= 单轴请求、at= 机械请求、x 取消；其余命令一律 NAK。
     * 白名单判定必须在通用解析（无参表 / 带值表）之前。 */
    {
        bool allowed;
        if (cmd[0] == 'x' && cmd[1] == '\0') {
            allowed = true;                       /* 取消：安全功能，始终保持可用 */
        } else if (cmd[0] == 'a' && cmd[1] == '\0') {
            allowed = true;                       /* 只读到位查询 */
        } else if (cmd[0] == 'a' && (cmd[1] == 'j' || cmd[1] == 't') &&
                   (cmd[2] == '=' || cmd[2] == ' ')) {
            allowed = true;                       /* aj= / at= 单轴与机械请求 */
        } else {
            allowed = false;
        }
        if (!allowed) {
            Dbg_Printf("NAK %s (DBG-03: only ? / a / aj= / at= / x)\r\n", cmd);
            return;
        }
    }
#endif

#if !GC1_WITH_TOWER_ARM
    /* 底盘专建（GC1_WITH_TOWER_ARM=0）：塔吊未编译进固件，臂命令无实现支撑，
       整类 NAK 并指引构建开关。本块位于无参分发（z/pl/x/a）之前。
       例外：x（臂急停，下方单独处理）、y=（Jetson 链路命令）、
       带参 a?（acc=/al= 调参指令）以及底盘增益 wd=/wj=（w=1 固化零点仍拦）。 */
    if (cmd[0] == 'g' || cmd[0] == 'e' || cmd[0] == 'd' || cmd[0] == 'q' ||
        cmd[0] == 'h' || cmd[0] == 'o' || cmd[0] == 'n' || cmd[0] == 'j' ||
        (cmd[0] == 'w' && cmd[1] != 'd' && cmd[1] != 'j') ||
        (cmd[0] == 'a' && cmd[1] == '\0')) {
        Dbg_Printf("NAK %s (built without tower arm: -DGC1_WITH_TOWER_ARM=ON)\r\n", cmd);
        return;
    }
#endif
#ifdef COMPETITION_BUILD
    /* 比赛构建（COMPETITION_BUILD）：禁用所有运动/执行器/参数注入类文本命令
       （含 m 家族发车与 x 急停），消除赛中遥控风险；仅保留只读查询 ? 与 pl。 */
    if (cmd[0] == 's' || cmd[0] == 't' || cmd[0] == 'l' || cmd[0] == 'z' || cmd[0] == 'r' ||
        cmd[0] == 'k' || cmd[0] == 'v' || cmd[0] == 'g' || cmd[0] == 'c' ||
        cmd[0] == 'e' || cmd[0] == 'd' || cmd[0] == 'q' ||
        cmd[0] == 'h' || cmd[0] == 'o' || cmd[0] == 'n' ||
        cmd[0] == 'a' || cmd[0] == 'w' || cmd[0] == 'j' || cmd[0] == 'y' ||
        cmd[0] == 'm' || cmd[0] == 'x' ||
        (cmd[0] == 'p' && !(cmd[1] == 'l' && cmd[2] == '\0'))) {
        Dbg_Printf("NAK %s (competition build)\r\n", cmd);
        return;
    }
#endif
    if (cmd[0] == 'z') {
        Motion_ResetSequence();   /* 即时打断当前动作（置 s_need_zero → 动作循环 break 停车）+ 下个动作重新零位 */
        HWT_ZeroYaw();
        Dbg_Printf("ACK z=0 (seq reset)\r\n");
        return;
    }
    if (cmd[0] == 'p' && cmd[1] == 'l' && cmd[2] == '\0') {
        Mission_PrintPath();
        return;
    }
    if (cmd[0] == 'x' && cmd[1] == '\0') {   /* 臂急停（#5/#6 停 + θ 伺服保持 + 夹爪保持） */
#if GC1_DBG03_MODE != 0
        /* GC1_DBG03_MODE 下 `x` 走 Arm03 取消入口，不调用 legacy Arm_EStop()，
         * 避免与 legacy 的停车/保持状态机互相污染；取消由 arm03_request_stop()
         * 撤目标、停两台 X42、θ 就地保持、夹爪不动。 */
        {
            Arm03Request_t req;
            memset(&req, 0, sizeof(req));
            req.session = VOFA_BENCH_SESSION;       /* 非零本地会话（session=0 必被拒） */
            req.source  = ARM03_BENCH;
            req.id      = VofaConsole_NextBenchId();
            req.op      = ARM03_CANCEL;
            req.axis    = ARM03_THETA;              /* 非 JOG 必须 0 */
            req.delta   = 0;
            req.target  = 0u;
            Dbg_Printf("ACK x rc=%u\r\n", (unsigned)Arm03_Submit(&req));
        }
        return;
#elif !GC1_WITH_TOWER_ARM
        /* 臂未编译时不发帧，避免向地址 5/6 发帧或对未启动的 hcan1 调 DM_Disable。 */
        Dbg_Printf("NAK x (arm not compiled: -DGC1_WITH_TOWER_ARM=ON)\r\n");
        return;
#else
        Arm_EStop();
        return;
#endif
    }
    if (cmd[0] == 'a' && cmd[1] == '\0') {   /* 臂到位查询（非相位只反映 θ/锁存） */
#if GC1_DBG03_MODE != 0
        /* GC1_DBG03_MODE 下上报 Arm03 快照（状态/收据），不读取未推进的 legacy Arm_AtTarget()。 */
        Arm03Snapshot_t s;
        if (Arm03_GetSnapshot(&s)) {
            Dbg_Printf("FB a=0 st=%u rc=%u\r\n", (unsigned)s.state, (unsigned)s.receipt);
        }
        return;
#else
        Dbg_Printf("FB a=%d\r\n", Arm_AtTarget() ? 1 : 0);
        return;
#endif
    }

#if GC1_DBG03_MODE != 0 || GC1_ARM_POSE_SAMPLING || GC1_DBG04_MODE == 1
    /* 两字段命令 aj= / at=（<idx>,<val>）必须在下方通用单值 `<cmd>=<float>` 解析之前拦截。 */
    if (cmd[0] == 'a' && (cmd[1] == 'j' || cmd[1] == 't')) {
        const char *eq = strchr(cmd, '=');
        if (eq == NULL || eq[1] == '\0') { Dbg_Printf("NAK %s\r\n", cmd); return; }
        const char *comma = strchr(eq + 1, ',');
        if (comma == NULL) { Dbg_Printf("NAK %s (need idx,val)\r\n", cmd); return; }
        char *end_i = NULL;
        char *end_v = NULL;
        long idx = strtol(eq + 1, &end_i, 10);
        long val = strtol(comma + 1, &end_v, 10);
        if (end_i == eq + 1 || end_i != comma || end_v == comma + 1 || *end_v != '\0') {
            Dbg_Printf("NAK %s (idx,val?)\r\n", cmd);
            return;
        }
        /* 只解析有限整数并拒绝额外字段（上方 *end_v!='\0' 已拦截）；
           idx/val 先按有符号范围检查，再窄化成 int32_t。 */
        if (idx < 0 || idx > 3 || val < -2147483647L || val > 2147483647L) {
            Dbg_Printf("NAK %s (range)\r\n", cmd);
            return;
        }
        Arm03Request_t req;
        memset(&req, 0, sizeof(req));
        req.session = VOFA_BENCH_SESSION;       /* 非零本地会话（session=0 必被拒） */
        req.source  = ARM03_BENCH;
        req.id      = VofaConsole_NextBenchId();  /* 本次上电内递增非零 */
        if (cmd[1] == 'j') {
            req.op   = ARM03_JOG;
            req.axis = (Arm03Axis_t)idx;
            req.delta = (int32_t)val;
            req.target = 0u;
        } else {
            /* at=1,<target> RETURN_CLEAR / at=2,<target> ROTATE_RETRACT */
            if (idx < 1 || idx > 2) { Dbg_Printf("NAK %s (at=1|2,target)\r\n", cmd); return; }
            if (val < 0 || val > 2) { Dbg_Printf("NAK %s (target 0..2)\r\n", cmd); return; }
            req.op     = (idx == 1) ? ARM03_RETURN_CLEAR : ARM03_ROTATE_RETRACT;
            req.axis   = (Arm03Axis_t)0;         /* 非 JOG 必须填 0 */
            req.delta  = 0;
            req.target = (uint8_t)val;
        }
        Arm03Receipt_t rc = Arm03_Submit(&req);
        Dbg_Printf("ACK %c=%ld,%ld rc=%u\r\n", cmd[1], idx, val, (unsigned)rc);
        return;
    }
#endif

    /* 带值命令：<cmd><=或空格><float> */
    float v = 0.0f;

    /* 命令名取到 '=' 或空格为止（支持 s / kt 等多字符名） */
    const char *eq = strchr(cmd, '=');
    const char *sp = strchr(cmd, ' ');
    const char *sep = (eq != NULL) ? eq : sp;
    if (sep == NULL || sep == cmd) {
        Dbg_Printf("NAK %s\r\n", cmd);
        return;
    }
    char *vend = NULL;
    v = strtof(sep + 1, &vend);
    if (sep[1] == '\0' || vend == sep + 1) {   /* 缺值或值不可解析 */
        Dbg_Printf("NAK %s\r\n", cmd);
        return;
    }

    switch (cmd[0]) {
    case 's':   /* s= yaw 比例系数（改后即时打断动作 + 重新零位，防追错位目标）
                   sm= 段间停稳等待 ms（仅正常到位路径，超时/堵转/中止固定 300ms）；
                   sv= 斜行（SEG_MOVE）沿程速度 mm/s（不进段表）；
                   sj= v 通道 S 曲线加加速度 mm/s³ */
        if (cmd[1] == 'm') {
            if (v >= 0.0f && v <= 1000.0f) {
                Motion_SetSettleMs((uint32_t)v);
                Dbg_Printf("ACK sm=%u (settle ms; 0=no wait, default 150, legacy 300)\r\n",
                           (unsigned)Motion_GetSettleMs());
            } else { Dbg_Printf("NAK sm=%.1f (0~1000)\r\n", (double)v); }
        } else if (cmd[1] == 'v') {
            /* sv= 斜行/直行旋转段的沿程速度。setter 的 (0,600] 为变量值域，
               实际可用上限受峰值轮速与 MTURN 转率 ≤kw 限制；超限时 Chassis_Inverse
               会削顶，表现为转角欠交付。 */
            if (v > 0.0f && v <= MOTION_MOVE_V_MAX) {
                Motion_SetMoveV(v);
                Dbg_Printf("ACK sv=%.0f (MOVE/MTURN along-path mm/s)\r\n", (double)Motion_GetMoveV());
            } else { Dbg_Printf("NAK sv=%.1f (0~600; see wheel-budget gate)\r\n", (double)v); }
        } else if (cmd[1] == 'j') {
            /* sj= v 通道 S 曲线加加速度 mm/s³（默认 0 = 关闭，TrapSpeed 输出直通）。
               限制软件梯形相位交接处的加速度阶跃；起步物理斜坡由 X42 acc 档控制。
               sj>0 时同步启动帧降为 0.2v；守卫与 motion.c 共用 MOTION_VEL_JERK_MAX。 */
            if (v >= 0.0f && v <= MOTION_VEL_JERK_MAX) {
                Motion_SetVelJerk(v);
                Dbg_Printf("ACK sj=%.0f mm/s3 (v S-curve; 0=off)\r\n",
                           (double)Motion_GetVelJerk());
            } else { Dbg_Printf("NAK sj=%.1f (0~%d)\r\n", (double)v, (int)MOTION_VEL_JERK_MAX); }
        } else if (cmd[1] == '=' || cmd[1] == ' ') {
            if (v > 0.5f && v < 1.5f) {
                Motion_ResetSequence();   /* 即时打断当前动作，防改比例后转弯环追错位目标 */
                HWT_SetYawScale(v);
                HWT_ZeroYaw();
                Dbg_Printf("ACK s=%.4f (zeroed)\r\n", (double)v);
            } else { Dbg_Printf("NAK s=%.4f (0.5~1.5)\r\n", (double)v); }
        } else { Dbg_Printf("NAK %s\r\n", cmd); }
        break;
    case 't':   /* 标定转弯目标角 */
        if (v > -179.0f && v < 179.0f) {
            Motion_SetTurnDeg(v);
            Dbg_Printf("ACK t=%.1f\r\n", (double)v);
        } else { Dbg_Printf("NAK t=%.1f\r\n", (double)v); }
        break;
    case 'l':   /* 停机滞后预扣 */
        if (v > 0.0f && v < MOTION_TURN_LEAD_MAX) {
            Motion_SetTurnLead(v);
            Dbg_Printf("ACK l=%.2f\r\n", (double)v);
        } else { Dbg_Printf("NAK l=%.2f\r\n", (double)v); }
        break;
    case 'k':   /* k = 直行航向环 Kp / kt = 转弯环 Kp / kl = 直行横向位置环 Kp / kw = 转弯角速度上限 */
        if (cmd[1] == 't') {
            if (v > 0.0f && v < MOTION_YAW_KP_MAX) {
                Motion_SetTurnKp(v);
                Dbg_Printf("ACK kt=%.4f\r\n", (double)v);
            } else { Dbg_Printf("NAK kt=%.4f\r\n", (double)v); }
        } else if (cmd[1] == 'l') {
            if (v >= 0.0f && v < MOTION_LAT_KP_MAX) {
                Motion_SetLatKp(v);
                Dbg_Printf("ACK kl=%.4f (0=off)\r\n", (double)v);
            } else { Dbg_Printf("NAK kl=%.4f (0~3)\r\n", (double)v); }
        } else if (cmd[1] == 'c') {
            if (v >= 0.0f && v < MOTION_COAST_K_MAX) {
                Motion_SetCoastK(v);
                Dbg_Printf("ACK kc=%.4f (0=off)\r\n", (double)v);
            } else { Dbg_Printf("NAK kc=%.4f (0~0.5)\r\n", (double)v); }
        } else if (cmd[1] == 'w') {
            if (v >= 0.2f && v <= 1.2f) {
                Motion_SetTurnWMax(v);
                Dbg_Printf("ACK kw=%.4f (w_min=%.4f)\r\n",
                           (double)v, (double)Motion_GetTurnWMin());
            } else { Dbg_Printf("NAK kw=%.4f (0.2~1.2)\r\n", (double)v); }
        } else if (cmd[1] == '=' || cmd[1] == ' ') {
            if (v > 0.0f && v < MOTION_YAW_KP_MAX) {
                Motion_SetYawKp(v);
                Dbg_Printf("ACK k=%.4f\r\n", (double)v);
            } else { Dbg_Printf("NAK k=%.4f\r\n", (double)v); }
        } else {
            Dbg_Printf("NAK %s\r\n", cmd);
        }
        break;
    case 'c':   /* cx = 直行横向闭环输入选择：-1/0/+1（0=车体系 ly；±1=场坐标 cross-track） */
        if (cmd[1] == 'x') {
            if (v == -1.0f || v == 0.0f || v == 1.0f) {
                Motion_SetCtMode((int8_t)v);
                Dbg_Printf("ACK cx=%d (0=ly legacy, +/-1=ct sign)\r\n", (int)v);
            } else { Dbg_Printf("NAK cx=%.1f (-1/0/1)\r\n", (double)v); }
        } else {
            Dbg_Printf("NAK %s\r\n", cmd);
        }
        break;
    case 'p':   /* 段参标定：p=<idx>,<val> 改 p1（距离/角度/延时） */
        cmd_seg_set(cmd, 1u);
        break;
    case 'v':   /* 段参标定：v=<idx>,<val> 改 p2 —— 直行/横移=速度 mm/s；ARC=半径 mm；MOVE=侧移 mm */
        cmd_seg_set(cmd, 0u);
        break;
    case 'r':   /* 台架诊断：r=<1..4> 单次 0x36 读 + 原始帧转储（比赛构建剔除） */
        if (v >= 1.0f && v <= 4.0f) { cmd_dump_pos((uint8_t)v); }
        else { Dbg_Printf("NAK r=%.1f (addr 1..4)\r\n", (double)v); }
        break;
    case 'm':   /* Mission：m=1 跑RAM表 / m=2 仅返程 / m=3 两批表 / m=0 中止 */
        if (v >= 3.5f) {
            Dbg_Printf("NAK m=4 (arc retired 2026-10-06; use m=1/2/3)\r\n");
        } else if (v >= 2.5f) {
            Mission_RequestStart(MISSION_MODE_FULL_B2);
            Dbg_Printf("ACK m=3 (two-batch B2 load+start)\r\n");
        } else if (v >= 1.5f) {
            Mission_RequestStart(MISSION_MODE_RETURN);
            Dbg_Printf("ACK m=2 (return-only)\r\n");
        } else if (v >= 0.5f) {
            Mission_RequestStart(MISSION_MODE_FULL);
            Dbg_Printf("ACK m=1 (start path)\r\n");
        } else {
            Mission_Abort();
            Dbg_Printf("ACK m=0 (abort at state edge)\r\n");
        }
        break;
    case 'a':   /* acc= X42 速度斜坡档位；al= 角域整形角加速度 rad/s²。
                   无参命令 `a`（塔吊到位查询）已在上方按 cmd[1]=='\0' 处理，
                   此处仅分派带值形式 acc=/al=，其余 a? 一律 NAK。 */
        if (cmd[1] == 'l') {
            /* al= 角域梯形整形的规划角加速度 rad/s²（默认 0 = 关闭，纯 P 控制）。
               上界 MOTION_TURN_ALPHA_MAX = 0.6 rad/s² 为规划安全上限；
               α>0 时堵转武装切到“调度角 vs 实际角”进展差；仅作用于 SEG_TURN。 */
            if (v >= 0.0f && v <= MOTION_TURN_ALPHA_MAX) {
                Motion_SetTurnAlpha(v);
                Dbg_Printf("ACK al=%.3f rad/s2 (turn shaping; 0=off)\r\n",
                           (double)Motion_GetTurnAlpha());
            } else { Dbg_Printf("NAK al=%.3f (0~0.6 rad/s2)\r\n", (double)v); }
        } else if (cmd[1] == 'c' && cmd[2] == 'c') {
            /* acc= X42 内部速度斜坡档位（0~255 为协议字节范围；0=直接启动）。
               修改档位会清 chassis.c 的逐轮去重缓存，下一拍四轮均会重发。 */
            if (v >= 0.0f && v <= 255.0f) {
                Chassis_SetAccelRamp((uint8_t)(v + 0.5f));
                Dbg_Printf("ACK acc=%u (X42 ramp; default 150; bench-only)\r\n",
                           (unsigned)Chassis_GetAccelRamp());
            } else { Dbg_Printf("NAK acc=%.1f (0~255)\r\n", (double)v); }
        } else {
            Dbg_Printf("NAK %s\r\n", cmd);
        }
        break;
    case 'g': {  /* g=<us> 夹爪舵机脉宽（比赛构建上方 NAK） */
#if GC1_ARM_POSE_SAMPLING
        if (v < 900.0f || v > 1800.0f) { Dbg_Printf("NAK g (calibrated range 900..1800)\r\n"); break; }
#endif
        if (v >= 500.0f && v <= 2500.0f) {
            if (Servo_EnableUs((uint16_t)v)) {
                Dbg_Printf("ACK g=%u\r\n", (unsigned)(uint16_t)v);
            } else { Dbg_Printf("NAK g (PWM start failed)\r\n"); }
        } else {
            Dbg_Printf("NAK g=%.1f (500~2500)\r\n", (double)v);
        }
        break;
    }
    case 'e':   /* e=1 使能 / e=0 失能 DM4310（比赛构建上方 NAK） */
        if (v > 0.5f) { DM_Enable(); Dbg_Printf("ACK e=1\r\n"); }
        else { DM_Disable(); Dbg_Printf("ACK e=0\r\n"); }
        break;
    case 'd':   /* d=<deg> θ位置指令，速度固定 30deg/s */
        DM_SetPosDeg(v, 30.0f);
        Dbg_Printf("ACK d=%.1f\r\n", (double)v);
        break;
    case 'q': { /* q=1 读一次θ反馈（值忽略） */
        float fb = 0.0f;
        if (DM_PollPosDeg(&fb)) { Dbg_Printf("FB q=%.2f\r\n", (double)fb); }
        else { Dbg_Printf("FB q none\r\n"); }
        break;
    }
    case 'h':   /* h=<addr> 触发碰撞回零（o_mode=2；比赛构建 NAK） */
        if (X42_OriginReturn((uint8_t)v, 2) == MOTOR_BUS_OK) {
            Dbg_Printf("ACK h=%u (origin return)\r\n", (unsigned)(uint8_t)v);
        } else {
            Dbg_Printf("NAK h=%u (busy?)\r\n", (unsigned)(uint8_t)v);
        }
        break;
    case 'o': { /* o=<addr> 读一次回零标志 */
        uint8_t fl = 0xFFu;
        MotorBusStatus_t st = X42_ReadHomeFlag((uint8_t)v, &fl);
        Dbg_Printf("FB o=%u st=%d flag=%u\r\n", (unsigned)(uint8_t)v, (int)st, (unsigned)fl);
        break;
    }
    case 'n':   /* Named poses require explicit calibration metadata. */
        if (v >= 0.0f && v < (float)ARM_POSE_COUNT) {
            ArmStatus_t st = Arm_GotoPose((ArmPoseId_t)(uint8_t)v);
            if (st == ARM_BUSY || st == ARM_OK) {
                Dbg_Printf("ACK n=%u (pose)\r\n", (unsigned)(uint8_t)v);
            } else {
                Dbg_Printf("NAK n=%u st=%d\r\n", (unsigned)(uint8_t)v, (int)st);
            }
        } else {
            Dbg_Printf("NAK n=%.1f (0..%d)\r\n", (double)v, (int)ARM_POSE_COUNT - 1);
        }
        break;
    case 'w':   /* wd= 角速度阻尼增益（秒，底盘增益）
                   wj= ω 通道 S 曲线加加速度 rad/s³（底盘增益，需 al>0）
                   w=1  固化 θ 当前位置为 DM4310 零点（破坏性！人工对正后才可用）
                   注意：cmd[1]=='d'/'j' 须优先分派且不要求 cmd[2]=='='（兼容空格形式），
                   w=1 仅允许 "w="/"w " 两种形态，防止其它 w? 命令误触 DM_SaveZero。 */
        if (cmd[1] == 'd') {
            /* 守卫与 motion.c 的 setter 共用 MOTION_OMEGA_KD_MAX，保持两处上下限一致。 */
            if (v >= 0.0f && v <= MOTION_OMEGA_KD_MAX) {
                Motion_SetOmegaKd(v);
                Dbg_Printf("ACK wd=%.3f s (omega damp; 0=off=sealed P-only)\r\n",
                           (double)Motion_GetOmegaKd());
            } else { Dbg_Printf("NAK wd=%.3f (0~%.2f s)\r\n", (double)v,
                                (double)MOTION_OMEGA_KD_MAX); }
        } else if (cmd[1] == 'j') {
            /* ω 通道 S 曲线加加速度（wj=），与 motion.c 共用 MOTION_OMEGA_JERK_MAX。
               wj 依赖 al>0（α=0 时 Motion_WShape 直通），因此 α==0 且 j>0 时额外打 WARN 提示。
               WARN 行使用 ASCII 字符。 */
            if (v >= 0.0f && v <= MOTION_OMEGA_JERK_MAX) {
                Motion_SetOmegaJerk(v);
                Dbg_Printf("ACK wj=%.3f rad/s3 (omega S-curve; 0=off)\r\n",
                           (double)Motion_GetOmegaJerk());
                if ((Motion_GetOmegaJerk() > 0.0f) && (Motion_GetTurnAlpha() <= 0.0f)) {
                    Dbg_Printf("WARN wj>0 but al=0 => BYPASSED (set al= first)\r\n");
                }
            } else { Dbg_Printf("NAK wj=%.3f (0~%.2f rad/s3)\r\n", (double)v,
                                (double)MOTION_OMEGA_JERK_MAX); }
        } else if (cmd[1] != '=' && cmd[1] != ' ') {
            /* 通用提示行不带上界数字以控制单行长度；各分支 NAK 已给出各自上界。 */
            Dbg_Printf("NAK %s (use w=1 / wd= / wj=)\r\n", cmd);
        } else if (v > 0.5f) {
            DM_SaveZero();
            Dbg_Printf("ACK w=1 (theta zero saved)\r\n");
        } else {
            Dbg_Printf("NAK w=%.1f (w=1 only)\r\n", (double)v);
        }
        break;
    case 'j': { /* j=<addr>,<pulse>：#5/#6 从回零零位绝对点动（raF=1，500rpm/acc5，与 arm.c 定位一致）
                   仅 addr 5/6（防误动底盘轮）；位姿标定：h= 回零 → j= 试走 → 到位值即表值 */
        const char *ja = strchr(cmd, '=');
        char *jcomma = (ja != NULL) ? strchr(ja + 1, ',') : NULL;
        char *end_a = NULL;
        char *end_p = NULL;
        long addr = 0;
        float pulse = 0.0f;
        if (jcomma != NULL) {
            addr = strtol(ja + 1, &end_a, 10);
            pulse = strtof(jcomma + 1, &end_p);
        }
        if (jcomma == NULL || end_a != jcomma || end_p == jcomma + 1 ||
            (addr != 5 && addr != 6) || pulse < -1000000.0f || pulse > 1000000.0f) {
            Dbg_Printf("NAK %s (j=<5|6>,<pulse>)\r\n", cmd);
            break;
        }
        int32_t jp = (int32_t)pulse;
        MotorBusStatus_t jst = X42_SetPosition((uint8_t)addr, (jp < 0) ? 1u : 0u,
                                               500u, 5u, (uint32_t)((jp < 0) ? -jp : jp), 1, 0);
        if (jst == MOTOR_BUS_OK) {
            Dbg_Printf("ACK j=%ld,%ld (abs)\r\n", addr, (long)jp);
        } else {
            Dbg_Printf("NAK j (busy?)\r\n");
        }
        break;
    }
    case 'y':   /* 视觉联调（比赛构建上方 NAK）：
                    y=1 发一帧 VISION_REQUEST（物料·任意色·BODY·profile=1·deadline=500ms）
                    y=2/3/4 = 场景命令 V|mode|mat / ring / idle
                    y=5     = 场景命令 V|mode|turntable（配合 y=1 点名色，时机决策在 MCU，视觉只报事实）
                    y=6     = 单红料B全帧观察请求，不启动机械动作 */
        if ((v >= 0.5f && v < 1.5f) || (v >= 5.5f && v < 6.5f)) {
            const bool turntable = v >= 5.5f;
            JetLinkRequestParams_t rp;
            memset(&rp, 0, sizeof(rp));
            rp.vision_task    = JETLINK_TASK_MATERIAL;
            rp.target_class   = turntable ? 1u : 0u;
            rp.target_index   = 0u;                  /* 不指定 */
            rp.output_frame   = JETLINK_FRAME_BODY;  /* V1 默认 BODY */
            rp.profile_id     = turntable ? ARM_BENCH_TT_PROFILE : 1u;
            rp.deadline_ms    = 500u;
            rp.tower_yaw_mrad = 0;                   /* PIXEL 阶段 0；接塔吊 θ 后填 DM 采样 */
            if (JetLink_SendRequest(&rp)) {
                Dbg_Printf("ACK y=%u (vision request tx)\r\n", turntable ? 6u : 1u);
            } else {
                Dbg_Printf("NAK y=%u (uart?)\r\n", turntable ? 6u : 1u);
            }
        } else if (v >= 1.5f && v < 2.5f) {
            Dbg_Printf(JetLink_SendVisionMode(JETLINK_VMODE_MAT) ?
                       "ACK y=2 (V|mode|mat)\r\n" : "NAK y=2\r\n");
        } else if (v >= 2.5f && v < 3.5f) {
            Dbg_Printf(JetLink_SendVisionMode(JETLINK_VMODE_RING) ?
                       "ACK y=3 (V|mode|ring)\r\n" : "NAK y=3\r\n");
        } else if (v >= 3.5f && v < 4.5f) {
            Dbg_Printf(JetLink_SendVisionMode(JETLINK_VMODE_IDLE) ?
                       "ACK y=4 (V|mode|idle)\r\n" : "NAK y=4\r\n");
        } else if (v >= 4.5f && v < 5.5f) {
            Dbg_Printf(JetLink_SendVisionMode(JETLINK_VMODE_TURNTABLE) ?
                       "ACK y=5 (V|mode|turntable)\r\n" : "NAK y=5\r\n");
        } else {
            Dbg_Printf("NAK y=%.1f (1..6)\r\n", (double)v);
        }
        break;
    default:
        Dbg_Printf("NAK %s\r\n", cmd);
        break;
    }
}

void VofaConsole_OnRxByte(void)
{
    if (s_huart->ErrorCode != HAL_UART_ERROR_NONE) {
        /* HAL 可先派发 RX 完成再派发错误回调；损坏的换行也不能把坏命令提交进队列。 */
        VofaRx_OnError(&s_rx);
    } else {
        VofaRx_PushByte(&s_rx, s_rx_byte);
    }
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}

void VofaConsole_OnUartError(void)
{
    VofaRx_OnError(&s_rx);
    /* HAL 出错默认中止 Receive_IT，必须重新武装 */
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}
