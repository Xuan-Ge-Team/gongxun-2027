/* ------------------------------------------------------------------
 * 基础：常量、反馈读取、初始化与任务循环、到位判定、标定表、急停
 * Arm_Init / Arm_Task / Arm_AtTarget 以及各轴反馈读取、停车保持、标定表写入。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

#define ARM_ADDR_LIFT      5u
#define ARM_ADDR_TELE      6u
#define ARM_AXIS_LIFT      0u      /* Arm_SetAxisPositionCal 的轴号：0=#5 升降 */
#define ARM_AXIS_TELE      1u      /* 1=#6 伸缩 */
#define ARM_HOME_O_MODE    2u      /* 碰撞回零（无限位开关机构） */
#define ARM_HOME_FLAG_DONE 0xFFu   /* ⚠ 哨兵占位：S_OFLAG 回零完成真值须实测后回填。
                                      回填前回零流程必然超时 → FAULT（安全侧默认） */
#define ARM_HOME_SAFE_US   1350u   /* 夹爪上电/回零后安全位（1500 即闭合会夹伤） */

#define ARM_OK_N           3u      /* 到位连续计数 */
#define ARM_TIMEOUT_MS     10000u  /* 单个位姿跟踪超时 */
#define ARM_VEL_RPM        500u    /* #6 伸缩定位速度（RPM）；升降改走 ARM_LIFT_SPEED_RPM */
#define ARM_ACC            5u      /* #6 伸缩加速度档（0-255，缓）；升降改走 ARM_LIFT_ACC */
#define ARM_LIFT_ACC       208u    /* #5 升降加速度档：
                                      手册 §5.3.12 每 (256-acc)*50us 增减 1RPM。
                                      acc=5：0→1000RPM 12.55s，123000p 理想 10.76s；
                                      acc=50：0→1000RPM 10.30s，理想 9.75s；
                                      acc=208：0→1000RPM 2.40s，123000p 理想 4.71s；伸缩保持 ARM_ACC=5 */
#define ARM_THETA_SPEED    30.0f   /* θ 定位速度 °/s */
#define ARM_THETA_STOP_SPEED 10.0f /* θ 急停伺服速度 °/s（低速收停） */
#define ARM_THETA_TOL_DEG  1.0f    /* θ 到位窗口 */
#define ARM_THETA_FB_MS    3000u   /* θ 无反馈 fallback 时限 */

#define ARM_HSTEP_IDLE     0xFFFFFFFFu  /* s_hstep_t0 哨兵：本子步尚未启动（防 HAL_GetTick()==0 误判） */

/* ---- 反馈新鲜度 / 证据门 ----
 * 门限按 ArmTask 周期派生而非拍脑袋：ArmTask=30ms（freertos.c），10 拍没收到
 * 有效帧即判陈旧 = 300ms，与底盘 IMU 帧龄门同量级。 */
#define ARM_TASK_PERIOD_MS  30u
#define ARM_FB_FRESH_MS     ARM_FEEDBACK_MAX_AGE_MS
/* 锁存到位后的复验节奏（防永久为真）。
 * ⚠ 时序关系是硬约束：复验间隔 + 一拍必须**落在新鲜度门以内**（180+30 < 300）。
 *   若两者相等，arm_xfer_supervise() 会在本拍复验刷新 last_ok_ms 之前就看到
 *   age > 门限，把"证据其实还在"误判成过期 ⇒ CLEAR_READY 被莫名撤销。 */
#define ARM_REVERIFY_MS     (6u * ARM_TASK_PERIOD_MS)
#define ARM_HOME_CONFIRM_N  3u       /* 回零完成需连续同值读取次数（单次不算证据） */
#define ARM_SEND_RETRY_MAX  3u       /* 同一目标连续发送失败上限 ⇒ EStop */
#define ARM_STOP_RETRY_MAX  3u       /* 同一轴停车命令连续下发失败上限（超限也不认"已停稳"） */

/* ---- 软件行程限幅：#5/#6 为模型/机械文档名义边界（非实物行程实测）；θ 无可靠角域，仍保持显式未限幅。 ---- */
#define ARM_LIFT_MIN_PULSE (0)             /* 模型级边界（非实车标定）：顶位零点，不再向负向走 */
#define ARM_LIFT_MAX_PULSE (132000)        /* 模型级边界：沿用现场最大工作上限，约247.5mm */
#define ARM_TELE_MIN_PULSE (-1200)         /* 模型级边界：横移内缩负向窗口 */
#define ARM_TELE_MAX_PULSE (3700)          /* 模型级边界：横移外伸窗口，35.09p/mm */
#define ARM_THETA_MIN_DEG  (-1.0e9f)       /* TODO_MEASURE：回转角域无模型依据，保持显式未限幅 */
#define ARM_THETA_MAX_DEG  ( 1.0e9f)       /* TODO_MEASURE：同上 */

typedef enum { ST_HOMING = 0, ST_TRACK, ST_FAULT, ST_WAIT } ArmState_t;
static ArmState_t s_state = ST_WAIT;
static ArmPose_t s_target, s_sent;
static bool s_target_valid;              /* 无显式目标 ⇒ TRACK 不下发任何轴 */
static uint8_t s_ok_cnt;
static uint32_t s_track_t0;
static uint32_t s_theta_fb_t0;
static bool s_theta_fb_seen;
static bool  s_theta_fb_ever;           /* 是否曾收到过 θ 反馈（EStop 保持用） */
static float s_theta_fb_last;
static uint32_t s_theta_fb_ms;           /* 最近一次成功 θ 读回时刻（新鲜度用） */
static uint32_t s_reverify_t0;           /* 锁存后的复验节奏 */
static uint16_t s_grip_cmd_us;           /* 最近一次实际发出的夹爪脉宽（03 JOG 夹爪路径使用） */
static bool     s_grip_gate_warned;      /* 派发被释放门扣住只告警一次（重新受理即重置） */

/* 逐轴下发确认：
 * 轴序 0=#5 升降 1=#6 伸缩 2=θ 3=夹爪（夹爪开环，写即视为送出，但不计失败）。 */
typedef enum { AX_LIFT = 0, AX_TELE = 1, AX_THETA = 2, AX_GRIP = 3, AX_N = 4 } ArmAxisIdx_t;
static bool     s_ax_ack[AX_N];          /* 该轴的 s_sent 现值确由"本代目标成功下发"确认 */
static uint8_t  s_ax_fail[AX_N];         /* 该轴当前目标连续下发失败次数（有界重试） */

/* 每轴反馈记录（X42 #5/#6） */
typedef struct {
    uint32_t last_ok_ms;      /* 最近一次读回成功时刻（转速或位置任一失败即不更新） */
    bool     ever_ok;
    /* 取证代次：每次取证尝试（成功或失败）都推进一代。证据只在"属于当前这一代"时成立
     * ⇒ 读失败那一拍就撤销依赖该样本的证据，不靠 ARM_FB_FRESH_MS 帧龄门兜底。 */
    uint32_t gen;
    bool     stopped;         /* 自洽的"停转"证据：转速报 0 且单圈读数没在变 */
    uint32_t stopped_gen;     /* stopped 属于哪一代取证（!= gen ⇒ 最近一次取证没成功） */
    uint16_t last_counts;     /* 0x36 单圈原始计数；只作"是否在动/是否仍静止"证据 */
    bool     counts_valid;
    /* 绝对位置读数缓存：只在已经走总线读回的那一拍顺带取，不额外增加总线流量。
     * 只有绑定了多圈绝对源（固件里恒不成立）才会被填成 valid。 */
    int32_t  abs_pulse;
    bool     abs_valid;
    uint32_t abs_gen;         /* 绝对读数与哪一代取证同代（!= gen ⇒ 本代没拿到位置样本） */
} AxisFb_t;
static AxisFb_t s_fb[2];      /* [0]=#5 升降 [1]=#6 伸缩 */

static ArmAbsPosRead_t s_abs_read;       /* 唯一绝对位置读数入口；固件内恒为 NULL */

/* 发送失败记账：mask bit0=#5 bit1=#6 bit2=θ（夹爪开环无回读不计） */
static uint8_t  s_send_mask;
static bool     s_no_target_warned;      /* "无目标"只提醒一次，不每拍刷屏 */

/* 安全取消闩锁与停车/保持确认机 */
static bool     s_hold_latched;          /* 安全取消后为真；相位重新打开也不会自动续跑旧动作 */
static uint8_t  s_stop_pending;          /* bit0=#5 bit1=#6：停车已请求，尚未由新鲜零转速确认 */
static uint8_t  s_stop_sent;             /* bit0=#5 bit1=#6：至少一帧停车命令已被总线接受 */
static uint8_t  s_stop_try[2];           /* 每轴停车命令重发次数（有界，防每拍打总线） */
/* θ 就地保持的发送结果计入记账：没交出去就记 pending，由 arm_hold_step() 有界补发；
 *   耗尽后 pending 保持为真并置"未送出"标志——保持没确证就不许说它确证了。 */
static bool     s_theta_hold_pend;       /* θ 保持已请求，帧尚未被 CAN 接受 */
static uint8_t  s_theta_hold_try;        /* θ 保持补发次数（有界，防每拍刷 CAN） */
static bool     s_theta_hold_gaveup;     /* 重发耗尽仍未送出 ⇒ 可观测，不谎报保持成功 */

static void arm_hold_step(void);
static void arm_fault(void);

/* 定义在后面各个分块文件里、这里要提前声明的函数 */
static void arm_fl_tt_station_reset(void);
static void arm_fl_tt_item_reset(void);
static void arm03_poll(void);
static inline bool armwork_busy(void) { return false; }
static void arm03_reset(void);   /* Arm_Init 复位 03 会话/基准/请求身份（重新上电语义） */

static void arm_seq_tick(void);  /* 取放相位机，定义在 arm_seq_tick.inc；Arm_Task 每拍调用 */
void Arm_BenchSeqAbort(void);    /* 定义在 arm_seq_field_entry.inc（部分宏配置下 arm.h 不声明原型） */
static bool arm_seq_place_sample_active(void);

/* 每轴"绝对位置语义"是否已登记（POSITION_OK 的前提；默认无效 ⇒ 转运永不开） */
static ArmAxisCal_t s_axis_cal[2];

/* 标定表：实测回填；回填前 cal_version=0 ⇒ 一切具名位姿拒绝 */
typedef struct {
    ArmPose_t    pose;
    ArmCalMeta_t meta;
} ArmPoseSlot_t;
static ArmPoseSlot_t s_pose_table[ARM_POSE_COUNT];
static ArmPoseSlot_t s_turntable_table[3];   /* 外部原料转盘 3 工位（E1 赛题 L112-113） */
static ArmPoseSlot_t s_vehicle_table[3];     /* 三个**固定车载物料台**——与转盘表互不相通 */
static ArmActionPhase_t s_action_phase = ARM_PHASE_IDLE;

/* 安全转运序列状态 */
typedef struct {
    ArmTransferPhase_t phase;
    ArmTransferVoid_t  void_reason;
    ArmPose_t          clear;         /* TRANSFER_CLEAR 快照（夹爪字段被冻结值覆盖） */
    float              theta_from;    /* 冻结的当前 θ（取自新鲜反馈） */
    float              theta_to;      /* 有向回转后的目标角（= from + 行程，不取最短） */
    float              theta_ready;   /* CLEAR_READY 时锁存的 θ（偏离判定基准） */
    uint16_t           cal_ver;       /* 锁存的目标版本（标定改了即作废） */
    uint16_t           axis_cal_ver[2];  /* 受理时快照的两轴位置标定版本（中途改标定即取消） */
    ArmPose_t          station_pose;     /* 车载台位姿**快照**：执行期间改表不得悄悄改最终目标 */
    uint16_t           station_cal_ver;
    bool               station_snap_ok;
    uint8_t            station;
    uint32_t           stage_t0;
    uint8_t            ok_cnt;
} ArmXfer_t;
static ArmXfer_t s_xfer;

/* "已确证到达快照车载台"闩锁：只在 APPROACH 拿到 POSITION_OK 且当场重验通过时置位，
 * 任何新目标 / 取消 / 上电复位都清零。它只记录"曾经到位"，**不**代替释放入口的当场重验。 */
static bool s_place_ready;

static bool pose_fields_valid(const ArmPose_t *p)
{
    if (p == NULL) { return false; }
    return isfinite(p->theta_deg) && p->grip_us >= 500u && p->grip_us <= 2500u;
}

static bool cal_meta_ok(const ArmCalMeta_t *m)
{
    return (m != NULL) && (m->cal_version != 0u) && (m->machine_id == (uint16_t)ARM_MACHINE_ID);
}

static bool slot_valid(const ArmPoseSlot_t *s)
{
    return cal_meta_ok(&s->meta) && pose_fields_valid(&s->pose);
}

/* 相位门：仅车停（Mission 非 RUN_PATH）时下发五轴。
   车停 = Mission ∈ {IDLE（等启动）, ROUND_DONE（一轮完成）, ABORTED（已中止）}。 */
static bool phase_ok(void)
{
    MissionState_t ms = Mission_GetState();
    return (ms == MISSION_IDLE) || (ms == MISSION_ROUND_DONE) || (ms == MISSION_ABORTED);
}

/* 目标归一：三轴钳进软件行程限位。
 * 夹爪不在此钳（500-2500 由使用者按标定给值，越界帧 servo 侧自处理）。 */
static void arm_norm_pose(ArmPose_t *p)
{
    p->theta_deg  = Arm_LimitF(p->theta_deg, ARM_THETA_MIN_DEG, ARM_THETA_MAX_DEG);
    p->lift_pulse = Arm_LimitI32(p->lift_pulse, ARM_LIFT_MIN_PULSE, ARM_LIFT_MAX_PULSE);
    p->tele_pulse = Arm_LimitI32(p->tele_pulse, ARM_TELE_MIN_PULSE, ARM_TELE_MAX_PULSE);
}

static uint8_t axis_of_addr(uint8_t addr) { return (addr == ARM_ADDR_TELE) ? 1u : 0u; }

/* 读回一轴（转速 + 单圈位置）：两者都成功才算"反馈新鲜"。
 * 单圈读数只用来区分"报告停转但轴仍在走"，**不做任何毫米/脉冲换算，也不充当绝对位置**。
 * 顺带在同一取证窗内取一次绝对位置（仅当已绑定多圈源；实机恒不成立 ⇒ 零额外总线流量）。
 * 取证代次在**进入函数时**就推进：读失败直接 return 时，上一拍的 stopped/绝对样本
 *   因为代次不再匹配而当场失效——"这一拍没读到"不等于"轴还停在上次的位置"。 */
static bool axis_read(uint8_t addr)
{
    AxisFb_t *fb = &s_fb[axis_of_addr(addr)];
    const ArmAxisCal_t *cal = &s_axis_cal[axis_of_addr(addr)];
    int16_t rpm = 0;
    uint16_t counts = 0;
    int32_t abs_v = 0;

    fb->gen++;
    if (X42_ReadSpeed(addr, &rpm) != MOTOR_BUS_OK) { return false; }
    if (X42_ReadPositionRaw(addr, &counts) != MOTOR_BUS_OK) { return false; }
    fb->ever_ok = true;
    fb->last_ok_ms = HAL_GetTick();
    fb->stopped_gen = fb->gen;      /* 本代取到了停转样本 */
    if (fb->counts_valid && counts != fb->last_counts) {
        /* 读数在变 ⇒ 轴在动：转速却报 0 ⇒ 证据不自洽，按"未停"处理 */
        fb->stopped = false;
    } else {
        fb->stopped = (rpm == 0);
    }
    fb->last_counts = counts;
    fb->counts_valid = true;

    /* 绝对位置只经已确证的多圈源取得；读失败即"本轮无位置证据"，不沿用旧值 */
    if (s_abs_read != NULL && cal->src == ARM_POS_SRC_MULTI_TURN_ABS) {
        if (s_abs_read(addr, &abs_v)) {
            fb->abs_pulse = abs_v;
            fb->abs_valid = true;
            fb->abs_gen = fb->gen;  /* 位置样本与本次取证同代 */
        } else {
            fb->abs_valid = false;
        }
    } else {
        fb->abs_valid = false;
    }
    return true;
}

static bool axis_is_stopped(uint8_t addr)
{
    const AxisFb_t *fb = &s_fb[axis_of_addr(addr)];
    /* 证据必须属于**最近一次**取证尝试，再叠加帧龄门：帧龄门只是"别用很久以前的样本"，
     *   它挡不住"上一拍还好、这一拍读失败"这种刚刚发生的证据丢失。 */
    return fb->ever_ok && fb->stopped && (fb->stopped_gen == fb->gen)
           && (HAL_GetTick() - fb->last_ok_ms) <= ARM_FB_FRESH_MS;
}

/* 某轴当前的"已确认下发"是否覆盖本代目标：
 * 只有成功下发过（s_ax_ack）且缓存值仍等于当前请求值才算确认——
 * 绝不用"数值恰等于缓存占位值"代替成功发送。 */
static bool ax_confirmed(ArmAxisIdx_t a)
{
    if (!s_ax_ack[a]) { return false; }
    switch (a) {
    case AX_LIFT:  return (s_sent.lift_pulse == s_target.lift_pulse);
    case AX_TELE:  return (s_sent.tele_pulse  == s_target.tele_pulse);
    case AX_THETA: return (s_sent.theta_deg   == s_target.theta_deg);
    case AX_GRIP:  return (s_sent.grip_us     == s_target.grip_us);
    default:       return false;
    }
}

static bool ax_confirmed_addr(uint8_t addr)
{
    return ax_confirmed(axis_of_addr(addr));
}

/* 该轴的绝对位置通路是否"够格"（能力声明；不含零位基准、新鲜度与误差比较）。
 * 回零那一拍要用它判断"能不能建立基准"，故基准本身不在此检查。 */
static bool axis_abs_capable(uint8_t addr)
{
    const ArmAxisCal_t *cal = &s_axis_cal[axis_of_addr(addr)];
    return cal_meta_ok(&cal->meta)
           && cal->src == ARM_POS_SRC_MULTI_TURN_ABS   /* 单圈读数不得充当绝对位置 */
           && cal->tol_pulse > 0                       /* 容差来源未登记 ⇒ 无法判到位 */
           && cal->counts_per_rev > 0u
           && s_abs_read != NULL;
}

/* 该轴真实位置证据是否成立：够格的源 + 有效零位基准 + 自洽停转 + 新鲜绝对读数
 *   + 本目标成功下发 + 实测与"零位基准 + 已下发目标"之差在容差内。
 * 卡滞、停在错误位置、反馈冻结、基准失效、版本不匹配都在这里挡住。 */
static bool axis_position_ok(uint8_t addr)
{
    const ArmAxisCal_t *cal = &s_axis_cal[axis_of_addr(addr)];
    const AxisFb_t *fb = &s_fb[axis_of_addr(addr)];
    int64_t want, err;
    int32_t sent_val;

    if (!axis_abs_capable(addr)) { return false; }
    if (!cal->origin_valid) { return false; }
    if (!axis_is_stopped(addr)) { return false; }
    /* 位置样本必须与"新鲜停转"出自**同一次**取证：代次不匹配即失效（读失败当拍就撤销），
     *    缓存不得活得比它所属的那次取证更久 */
    if (!fb->abs_valid || fb->abs_gen != fb->gen) { return false; }
    if (!ax_confirmed_addr(addr)) { return false; }

    sent_val = (addr == ARM_ADDR_TELE) ? s_sent.tele_pulse : s_sent.lift_pulse;
    want = (int64_t)cal->origin_pulse + (int64_t)sent_val;
    err = (int64_t)fb->abs_pulse - want;
    if (err < 0) { err = -err; }
    return err <= (int64_t)cal->tol_pulse;
}

static bool theta_fb_fresh(void)
{
    return s_theta_fb_ever && (HAL_GetTick() - s_theta_fb_ms) <= ARM_FB_FRESH_MS;
}

/* 停车/保持确认机：每拍跑，不受 target_valid 与闩锁限制；故障态同样继续服务
 *   （Arm_Task 的 ST_FAULT 分支经 arm_fault() 调到这里）。
 * 确认 = 至少一帧停车命令被总线接受 **且** 拿到新鲜且自洽的零转速读回；
 * 读总线只能在相位内进行（防与 Mission 抢 USART1）。
 * ⚠ 若取消是在 arm_xfer_step 里发起的（本拍已跑过 hold_step），停稳确认最多晚一拍
 *   （= ArmTask 周期 30ms）；这一拍内显式受控接管会被拒，是有意的气口而非遗漏。
 * ⚠ 重试耗尽**不**解除闩锁：停不住就一直是"未确认"，绝不因为"想往下走"而改判成已停稳。 */
static void arm_hold_step(void)
{
    if (s_stop_pending == 0u && !s_theta_hold_pend) { return; }

    for (uint8_t i = 0u; i < 2u; i++) {
        uint8_t bit = (uint8_t)(1u << i);
        uint8_t addr = (i == 0u) ? (uint8_t)ARM_ADDR_LIFT : (uint8_t)ARM_ADDR_TELE;
        if ((s_stop_pending & bit) == 0u) { continue; }
        if ((s_stop_sent & bit) != 0u) {
            /* 帧已被总线接受：只能等相位内读回确认。读不到就一直握着闩锁，
             * 也绝不因为"想确认"而每拍重发停车刷屏（Emm 的 0xFE 无 ACK 通路可查）。 */
            if (phase_ok()) {
                bool got = axis_read(addr);
                if (got && axis_is_stopped(addr)) {
                    s_stop_pending &= (uint8_t)~bit;
                    Dbg_Printf("[ARM] stop ok #%u\r\n", (unsigned)addr);
                } else if (got) {
                    /* 读到了、轴却还在动 ⇒ 收回"已发"标记，让有界重发再补一帧停车命令 */
                    s_stop_sent &= (uint8_t)~bit;
                }
                /* **读失败**不等于"帧没交出去"：保持"已请求"状态，下一拍继续取证。
                 * 若在这里也收回 s_stop_sent，链路抖几拍就会把 s_stop_try 的**发送**额度
                 * 烧光 ⇒ 链路恢复后既不能再补发、也再也确认不了停稳。
                 * 宁可多发几拍"读"（每拍每轴至多一次，且只在相位=ARM 时），
                 * 也不在没证据的时候改判；轴真在动时仍走上面那条有界重发。 */
            }
            continue;
        }
        /* 帧没交出去（BUSY/ERROR/timeout）⇒ 有界重发；耗尽后仍未确认就不停地保持闩锁 */
        if (s_stop_try[i] < ARM_STOP_RETRY_MAX) {
            s_stop_try[i]++;
            if (X42_StopNow(addr) == MOTOR_BUS_OK) { s_stop_sent |= bit; }
        } else if (s_stop_try[i] == ARM_STOP_RETRY_MAX) {
            s_stop_try[i]++;      /* 只打印一次"重发已耗尽但仍未确认停稳" */
            Dbg_Printf("[ARM] stop NOT conf #%u\r\n", (unsigned)addr);
        }
    }

    /* θ 就地保持：帧没被 CAN 接受 ⇒ 同一节奏有界补发（首次尝试已在 arm_hold_all 里做过）。
     *   CAN1 与底盘的 USART1 不同线，故不受相位门约束；但仍然限次，不每拍刷总线。
     *   耗尽后 pending 保持为真 = "保持动作未确证"，供读 Arm_ThetaHoldPending() 查询。
     *   ⚠ 这里**不**改成 DM_Disable()：回转轴在持料转运里卸力是未经审查的替代策略。 */
    if (s_theta_hold_pend) {
        if (s_theta_hold_try < ARM_STOP_RETRY_MAX) {
            s_theta_hold_try++;
            if (DM_SetPosDeg(s_theta_fb_last, ARM_THETA_STOP_SPEED)) {
                s_theta_hold_pend = false;
            }
        } else if (!s_theta_hold_gaveup) {
            s_theta_hold_gaveup = true;     /* 只认一次"耗尽"，pending 仍保持为真 */
            Dbg_Printf("[ARM] theta hold NOT sent\r\n");
        }
    }
}

void Arm_Init(void)
{
    s_target = s_pose_table[ARM_POSE_HOME].pose;
    arm_norm_pose(&s_target);
    /* 即使登记过 HOME，生产冷启动也不能把它变成自动运动目标。 */
    s_target_valid = false;
    s_sent = s_target;
    for (uint8_t i = 0u; i < (uint8_t)AX_N; i++) {   /* 上电后没有任何一轴被确认下发过 */
        s_ax_ack[i] = false;
        s_ax_fail[i] = 0u;
    }
    s_ok_cnt = 0;
    s_state = ST_WAIT;
    s_theta_fb_seen = false;
    s_theta_fb_ever = false;
    s_theta_fb_last = 0.0f;
    s_theta_fb_ms = 0u;
    s_theta_fb_t0 = HAL_GetTick();
    s_track_t0 = HAL_GetTick();
    s_reverify_t0 = HAL_GetTick();
    s_send_mask = 0u;
    s_no_target_warned = false;
    s_action_phase = ARM_PHASE_IDLE;
    /* 上电即回到"无闩锁、无待确认停车"；多圈零位基准须由本次回零重建 */
    s_hold_latched = false;
    s_stop_pending = 0u;
    s_stop_sent = 0u;
    s_stop_try[0] = 0u;
    s_stop_try[1] = 0u;
    /* 停止/保持事务与释放门闩一律回零 */
    s_theta_hold_pend = false;
    s_theta_hold_try = 0u;
    s_theta_hold_gaveup = false;
    s_place_ready = false;
    s_grip_gate_warned = false;              /* 派发扣留告警随上电复位 */
    for (uint8_t i = 0u; i < 2u; i++) {
        s_fb[i].last_ok_ms = 0u; s_fb[i].ever_ok = false;
        s_fb[i].last_counts = 0u; s_fb[i].counts_valid = false; s_fb[i].stopped = false;
        s_fb[i].gen = 0u; s_fb[i].stopped_gen = 0u; s_fb[i].abs_gen = 0u;
        s_fb[i].abs_pulse = 0; s_fb[i].abs_valid = false;
        s_axis_cal[i].origin_valid = false;      /* 掉电/重启后基准不成立 */
    }
    s_xfer.phase = ARM_XFER_IDLE;
    s_xfer.void_reason = ARM_XFER_VOID_NONE;
    s_xfer.station_snap_ok = false;
    s_xfer.ok_cnt = 0u;
    s_xfer.stage_t0 = HAL_GetTick();
    arm_fl_tt_station_reset();
    arm_fl_tt_item_reset();
    /* 03：本次上电的配置/证据绑定/启动身份/控制令牌全部失效（重新上电语义）。
     * 不调用回零、不存零、不发位置/使能/夹爪 PWM。 */
    arm03_reset();
}

bool Arm_AtTarget(void)
{
    uint32_t now = HAL_GetTick();

    if (!s_target_valid) { return false; }     /* 没有目标就谈不上到位 */
    if (s_hold_latched) { return false; }      /* 安全取消后不得声称到位（须重新取证） */
    /* 到位前提 = 每个必要轴都确认了**本代**目标成功下发，且不存在未处理的发送失败。
     * 单轴失败（含"值恰等于缓存占位值"的零目标）时绝不判到位。 */
    if (!ax_confirmed(AX_THETA) || !ax_confirmed(AX_LIFT) ||
        !ax_confirmed(AX_TELE)  || !ax_confirmed(AX_GRIP)) { return false; }
    if (s_send_mask != 0u) { return false; }

    /* 锁存不等于永久为真：θ 每拍照常 poll（CAN 无 MotorBus 串帧风险），
       过期或被人推离窗口 ⇒ 撤销；#5/#6 按 ARM_REVERIFY_MS 重新读总线（省总线流量） */
    if (s_ok_cnt >= ARM_OK_N) {
        float th = 0.0f;
        if (DM_PollPosDeg(&th)) {
            s_theta_fb_seen = true;
            s_theta_fb_ever = true;
            s_theta_fb_last = th;
            s_theta_fb_ms = now;
            float d2 = th - s_target.theta_deg;
            if (d2 < 0.0f) { d2 = -d2; }
            if (d2 > ARM_THETA_TOL_DEG) { s_ok_cnt = 0; return false; }
        }
        if (!theta_fb_fresh()) { s_ok_cnt = 0; return false; }
        if ((now - s_reverify_t0) < ARM_REVERIFY_MS) { return true; }
        s_reverify_t0 = now;
        if (phase_ok()) {
            if (!axis_read(ARM_ADDR_LIFT) || !axis_is_stopped(ARM_ADDR_LIFT)) {
                s_ok_cnt = 0; return false;
            }
            if (!axis_read(ARM_ADDR_TELE) || !axis_is_stopped(ARM_ADDR_TELE)) {
                s_ok_cnt = 0; return false;
            }
        }
        return true;
    }

    if (phase_ok()) {   /* 复用 X42 读回≈0 连续 3 次；非相位不读总线防与 Mission 串帧 */
        if (!axis_read(ARM_ADDR_LIFT)) { return false; }
        if (!axis_read(ARM_ADDR_TELE)) { return false; }
        if (!axis_is_stopped(ARM_ADDR_LIFT) || !axis_is_stopped(ARM_ADDR_TELE)) { return false; }
    }

    float fb = 0.0f;
    if (DM_PollPosDeg(&fb)) {
        s_theta_fb_seen = true;
        s_theta_fb_ever = true;
        s_theta_fb_last = fb;
        s_theta_fb_ms = now;
        float d = fb - s_target.theta_deg;
        if (d < 0.0f) { d = -d; }
        if (d > ARM_THETA_TOL_DEG) { return false; }
    } else if (!s_theta_fb_seen &&
               (now - s_theta_fb_t0) > ARM_THETA_FB_MS) {
        Dbg_Printf("[ARM] theta fb timeout, open-loop done\r\n");
        s_theta_fb_seen = true;   /* 开环 fallback */
        /* ⚠ 开环 fallback 只放行**电机侧**到位；转运/承重门另需 theta_fb_fresh() */
    } else if (!s_theta_fb_seen) {
        return false;
    } else if (s_theta_fb_ever && !theta_fb_fresh()) {
        /* 确实有过位置源但现在过期 ⇒ 不认旧帧；从未收到过帧的开环 fallback 走上面分支 */
        return false;
    }
    return true;   /* 夹爪无反馈：设定点即视为到位 */
}

/* 到位证据分级对外接口（转运/承重门只认 ARM_ARRIVAL_POSITION_OK）。
 * 升格到 POSITION_OK 的**唯一**途径是"两轴各自有新鲜的多圈绝对读数、
 * 且落在本次已成功下发目标的容差内"——标定元数据、停转自报、θ 窗都不构成位置证据。 */
bool Arm_Arrival(ArmArrivalLevel_t *out_level)
{
    ArmArrivalLevel_t lvl = ARM_ARRIVAL_NONE;

    if (Arm_AtTarget()) {
        lvl = ARM_ARRIVAL_STOP_REPORTED;
        /* θ 走开环 fallback（从未有新鲜帧）不得升格；两轴无真实位置证据也不升格 */
        if (theta_fb_fresh() &&
            axis_position_ok(ARM_ADDR_LIFT) && axis_position_ok(ARM_ADDR_TELE)) {
            lvl = ARM_ARRIVAL_POSITION_OK;
        }
    }
    if (out_level != NULL) { *out_level = lvl; }
    return (lvl != ARM_ARRIVAL_NONE);
}

/* FAULT 分支：只提供停止/保持事务的后续服务（补发 + 停稳确认 + θ 保持补发），
 * 一轴运动目标都不派发——包括那条被撤销的旧目标。故障本身不提供恢复口子，
 * 排查后重新上电；届时 Arm_Init 把 pending/闩锁/门闩一律清零。 */

static void arm_fault(void)
{
    arm_hold_step();
}

void Arm_Task(void)
{
    if (s_state != ST_FAULT) {
        arm_seq_tick();   /* 取放相位机：同一 X42 owner 逐拍推进，FAULT 态不再推进任何序列动作 */
    }
    arm03_poll();     /* 03 启动展开引擎状态机轮询 */

    switch (s_state) {
    case ST_WAIT:   break;        /* START 尚未接入：反馈轮询也不占用执行器总线 */
    default:        arm_fault();  break;  /* FAULT 仍在服务停车/保持，但不派发任何运动目标 */
    }
}

bool Arm_HomeDone(void) { return (s_state == ST_TRACK); }
bool Arm_IsWaitingForStart(void) { return (s_state == ST_WAIT); }

/* 正在 #5/#6 碰撞回零（上电后 ≤ARM_TIMEOUT_MS=10s，超时即转 FAULT）。
   给一键启动按键做互锁：回零期间 ArmTask 每 30ms 在 X42 总线上
   发/读（X42_OriginReturn / X42_ReadHomeFlag），而 MotorBus 只有 20ms WaitIdle、
   **没有任务级互斥** ⇒ 此时发车会与臂抢同一条 USART1、丢底盘命令；
   且臂正朝机械限位冲撞，不宜同时动车。 */
bool Arm_IsHoming(void) { return (s_state == ST_HOMING); }

/* 受控接管入口：s_state 恒为 WAIT（非 TRACK 态），所以恒拒绝并返回 ARM_FAULT；vofa `n=` 走既有 NAK 路径。 */
ArmStatus_t Arm_SetPose(const ArmPose_t *p) { (void)p; return ARM_FAULT; }
ArmStatus_t Arm_GotoPose(ArmPoseId_t id) { (void)id; return ARM_FAULT; }

const ArmPose_t *Arm_TurntablePose(uint8_t station)
{
    if (station > 2u) { return NULL; }   /* 转盘 3 工位（E1 赛题 L112-113） */
    if (!slot_valid(&s_turntable_table[station])) { return NULL; }
    return &s_turntable_table[station].pose;
}

const ArmPose_t *Arm_VehicleStationPose(uint8_t idx)
{
    if (idx > 2u) { return NULL; }       /* 三个固定车载物料台，编号固定 0..2 */
    if (!slot_valid(&s_vehicle_table[idx])) { return NULL; }
    return &s_vehicle_table[idx].pose;
}

ArmStatus_t Arm_SetCalibratedPose(ArmPoseId_t id, const ArmPose_t *p, const ArmCalMeta_t *meta)
{
    if (id >= ARM_POSE_COUNT) { return ARM_FAULT; }
    if (!pose_fields_valid(p) || !cal_meta_ok(meta)) { return ARM_NOT_CALIBRATED; }
    s_pose_table[id].pose = *p;
    s_pose_table[id].meta = *meta;
    arm_norm_pose(&s_pose_table[id].pose);
    Dbg_Printf("[ARM] pose %u cal=%u\r\n", (unsigned)id, (unsigned)meta->cal_version);
    return ARM_OK;
}

ArmStatus_t Arm_SetCalibratedVehicleStation(uint8_t idx, const ArmPose_t *p, const ArmCalMeta_t *meta)
{
    if (idx > 2u) { return ARM_FAULT; }
    if (!pose_fields_valid(p) || !cal_meta_ok(meta)) { return ARM_NOT_CALIBRATED; }
    s_vehicle_table[idx].pose = *p;
    s_vehicle_table[idx].meta = *meta;
    arm_norm_pose(&s_vehicle_table[idx].pose);
    Dbg_Printf("[ARM] veh st%u cal=%u\r\n", (unsigned)idx, (unsigned)meta->cal_version);
    return ARM_OK;
}

/* 外部原料转盘 3 工位的标定写入。与车载台表**分开**：写这张表不会让
   Arm_BeginRotateToStation 放行，写那张表也不会让 Arm_TurntablePose 放行。 */
ArmStatus_t Arm_SetCalibratedTurntablePose(uint8_t idx, const ArmPose_t *p, const ArmCalMeta_t *meta)
{
    if (idx > 2u) { return ARM_FAULT; }
    if (!pose_fields_valid(p) || !cal_meta_ok(meta)) { return ARM_NOT_CALIBRATED; }
    s_turntable_table[idx].pose = *p;
    s_turntable_table[idx].meta = *meta;
    arm_norm_pose(&s_turntable_table[idx].pose);
    Dbg_Printf("[ARM] tt st%u cal=%u\r\n", (unsigned)idx, (unsigned)meta->cal_version);
    return ARM_OK;
}

/* 全零 = 该轴绝对位置证据不可达（文件作用域 static，隐式零初始化含 padding） */
static const ArmAxisCal_t k_axis_cal_off;

/* 单轴绝对位置证据登记：登记的是**能力声明 + 判据**（源类别、容差、每圈计数），
 * 不是"元数据齐了就放行"。src != MULTI_TURN_ABS 时该轴 POSITION_OK 恒不可达
 * （X42 0x36 只有单圈读数，不得静默折算成多圈位置）。
 * 任何一次重新登记都作废旧的零位基准与缓存读数：换了源/容差/版本，旧证据不再适用
 * ⇒ 必须重新回零建立基准。写入本身不产生任何动作。 */
ArmStatus_t Arm_SetAxisPositionCal(uint8_t axis, const ArmAxisCal_t *cal)
{
    if (axis > ARM_AXIS_TELE) { return ARM_FAULT; }
    if (cal == NULL) { return ARM_FAULT; }
    if (!cal_meta_ok(&cal->meta)) {
        s_axis_cal[axis] = k_axis_cal_off;      /* 清除 ⇒ 该轴证据退回不可达 */
        s_fb[axis].abs_valid = false;
        return ARM_NOT_CALIBRATED;
    }
    if (cal->src != ARM_POS_SRC_NONE &&
        cal->src != ARM_POS_SRC_X42_SINGLE_TURN &&
        cal->src != ARM_POS_SRC_MULTI_TURN_ABS) { return ARM_FAULT; }
    /* 声称多圈绝对源就必须同时给出正容差与每圈计数；缺一按"没登记完"拒收 */
    if (cal->src == ARM_POS_SRC_MULTI_TURN_ABS &&
        (cal->tol_pulse <= 0 || cal->counts_per_rev == 0u)) { return ARM_NOT_CALIBRATED; }

    s_axis_cal[axis] = *cal;
    s_axis_cal[axis].origin_valid = false;      /* 基准须由本次上电的回零重建 */
    s_axis_cal[axis].origin_pulse = 0;
    s_fb[axis].abs_valid = false;
    Dbg_Printf("[ARM] axis%u poscal=%u src=%u\r\n",
               (unsigned)axis, (unsigned)cal->meta.cal_version, (unsigned)cal->src);
    return ARM_OK;
}

/* 绑定多圈绝对位置读数入口。固件内没有任何调用点注册 ⇒ 恒 NULL ⇒ POSITION_OK 不可达。
 * 绑定/解绑都使既有基准与缓存读数作废：换源即换语义，不能沿用旧证据。 */
ArmStatus_t Arm_BindAbsPosSource(ArmAbsPosRead_t read_fn)
{
    s_abs_read = read_fn;
    for (uint8_t i = 0u; i < 2u; i++) {
        s_axis_cal[i].origin_valid = false;
        s_axis_cal[i].origin_pulse = 0;
        s_fb[i].abs_valid = false;
    }
    Dbg_Printf("[ARM] abssrc bind=%d\r\n", (read_fn != NULL) ? 1 : 0);
    return ARM_OK;
}

ArmStatus_t Arm_SetTransferRoute(int8_t front_sign)
{ (void)front_sign; return ARM_FAULT; }   /* 未接入，恒拒绝 */

/* 有向角路由：按标定方向 dir 走到 to（mod 360），行程恒 ≥0 且 ≤360，
 * **绝不**自动取最短路径（机械约束：必须从车头一侧回转）。
 * dir=0（未标定）或输入非有限 ⇒ out_valid=0、travel=0，调用方必须拒绝动作。 */
float Arm_RouteSweepDeg(float from_deg, float to_deg, int8_t dir, int *out_valid)
{
    if (out_valid != NULL) { *out_valid = 0; }
    if (dir != 1 && dir != -1) { return 0.0f; }
    if (!isfinite(from_deg) || !isfinite(to_deg)) { return 0.0f; }

    /* 在"按 dir 取向的角度空间"里把差值折到 [0,360)：同向行程，永不反向抄近路 */
    float raw = (float)dir * (to_deg - from_deg);
    float norm = fmodf(raw, 360.0f);
    if (norm < 0.0f) { norm += 360.0f; }
    if (!isfinite(norm)) { return 0.0f; }
    if (out_valid != NULL) { *out_valid = 1; }
    return (float)dir * norm;
}

/* 以下两个入口未接入，恒拒绝（s_state 恒 WAIT ⇒ ARM_FAULT）。 */
ArmStatus_t Arm_BeginSafeTransfer(void) { return ARM_FAULT; }
ArmStatus_t Arm_BeginRotateToStation(uint8_t station) { (void)station; return ARM_FAULT; }

ArmActionPhase_t Arm_GetActionPhase(void)
{
    return s_action_phase;
}

ArmTransferPhase_t Arm_XferPhase(void)
{
    return s_xfer.phase;
}

ArmTransferVoid_t Arm_XferVoidReason(void)
{
    return s_xfer.void_reason;
}

/* 发送失败位图（bit0=#5 bit1=#6 bit2=θ）：用于区分"没到位"与"根本没发出去" */
uint8_t Arm_SendFaultMask(void)
{
    return s_send_mask;
}

/* 安全取消闩锁（对外只读）：true ⇒ 除"停车已确认 + 显式受控接管"外不下发任何轴 */
bool Arm_IsSafetyHold(void)
{
    return s_hold_latched;
}

/* 停车是否仍未确认（bit0=#5 bit1=#6）。非零时连显式接管都被拒绝——不虚报停止成功 */
uint8_t Arm_StopPendingMask(void)
{
    return s_stop_pending;
}

/* θ 就地保持是否仍未确证送出（帧没被 CAN 接受，含"有界重发已耗尽"） */
bool Arm_ThetaHoldPending(void)
{
    return s_theta_hold_pend;
}

/* 保持帧是否在有限次补发后仍未交出去（true ⇒ 上面那个 pending 是"放弃补发"而非"还在试"） */
bool Arm_ThetaHoldSendFailed(void)
{
    return s_theta_hold_gaveup;
}

/* 直接设置夹爪的入口（现行夹爪控制走 03 引擎）：恒拒绝（s_state 恒 WAIT ⇒ ARM_FAULT）。 */
ArmStatus_t Arm_Gripper(uint16_t us) { (void)us; return ARM_FAULT; }

void Arm_EStop(void)
{
    /* 急停：先中止取放相位机（θ 回转中由 Abort 发原地保持），再撤升降/伸缩目标并置停车闩锁，
       由 arm_fault()→arm_hold_step() 每拍补发停车并等新鲜零转速确认；θ 有历史反馈才补发就地保持。 */
    Arm_BenchSeqAbort();
    s_stop_pending = 3u;
    s_stop_sent = 0u;
    s_stop_try[0] = 0u;
    s_stop_try[1] = 0u;
    s_hold_latched = true;
    if (s_theta_fb_ever) {
        s_theta_hold_pend = true;
        s_theta_hold_try = 0u;
        s_theta_hold_gaveup = false;
    }
    s_state = ST_FAULT;
    s_action_phase = ARM_PHASE_FAULT_HOLD;
    Dbg_Printf("[ARM] ESTOP\r\n");
}
