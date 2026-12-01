/* ------------------------------------------------------------------
 * 启动展开引擎（上）：请求、配置与对外接口
 * Arm03_Submit / Arm03_SetConfig 等对外接口：任务层怎样提交启动、点动、取消请求，怎样装载配置。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* ============================================================================
 * 03 塔吊启动展开引擎
 * ============================================================================
 */

/* ---- 时序/容量常数（全部由既有常量派生，不新增可调参数） ---- */
#define ARM03_TICK_MS            30u    /* 名义调度周期（不等于最坏周期承诺） */
#define ARM03_FB_MAX_AGE_MS      ARM_FB_FRESH_MS      /* 300ms：与各轴反馈新鲜度门同源 */
#define ARM03_ARRIVAL_N          ARM_OK_N             /* 3：不同 generation 的新鲜合格采样 */
#define ARM03_STOP_RETRY_MAX     ARM_STOP_RETRY_MAX   /* 3：停车命令有界重发 */
#define ARM03_HOLD_RETRY_MAX     3u                   /* θ 保持帧有界重发 */
#define ARM03_READY_EVAL_EVERY   4u    /* 准备评估节流：每 4 拍（≈120ms）一次 */
#define ARM03_OFFER_PERIOD_MS    200u  /* 状态 offer 周期 */
#define ARM03_U32_MAX            0xFFFFFFFFu
#define ARM03_TIMEOUT_MAX        ((uint32_t)0x7FFFFFFF)  /* 超时/帧龄 < 2^31ms */

/* 03 状态机与快照（GetSnapshot 只拷贝 s03_snap，不碰硬件） */
static Arm03State_t   s03_state   = ARM03_WAIT;
static Arm03Receipt_t s03_receipt = ARM03_NONE;
static Arm03Error_t   s03_error   = ARM03_E_NONE;
static uint32_t       s03_generation = 0u;
static Arm03Snapshot_t s03_snap;

/* 固定容量待取槽：Submit 只复制，不碰 HAL；槽满拒绝不覆盖 */
typedef struct { bool occupied; Arm03Request_t req; } Arm03Slot_t;   /* 03 内部实现细节，不进 arm.h */
static Arm03Slot_t s03_slot;
static Arm03Request_t s03_active;          /* 已从槽取走、正在执行的那一条 */
static bool           s03_active_valid;

/* 身份账：同身份重发只查原结果；原文不同 = CONFLICT（不执行） */
static Arm03Request_t s03_last_req;
static Arm03Receipt_t s03_last_receipt;
static Arm03Error_t   s03_last_error;
static bool           s03_last_valid;

/* 配置与证据适配（均为按值保存；实机默认未绑定 ⇒ 真实动作 fail-closed） */
static Arm03Config_t      s03_config;
static Arm03EvidenceOps_t s03_ops;
static bool               s03_config_valid;

/* 证据快照（由 read_axes 填充；未绑定则有效位恒 0） */
static Arm03Feedback_t s03_fb;
static uint16_t        s03_readiness;
static uint8_t         s03_ready_div;

/* 逐轴到位计数：只认**不同 generation** 的新鲜合格采样（重读同一缓存不累计） */
static uint8_t  s03_arrive_cnt[3];
static uint32_t s03_arrive_gen[3];
static uint8_t  s03_active_mask;
static uint8_t  s03_done_mask;

/* 动作计时：s03_t0 = 当前阶段起点（0=未启动哨兵）；s03_act_t0 = 本动作总计时起点 */
static uint32_t s03_t0;
static uint32_t s03_act_t0;
static int32_t  s03_theta_target_cdeg;
static int32_t  s03_lift_target;
static int32_t  s03_tele_target;
static uint8_t  s03_phase;
static uint8_t  s03_subphase;         /* 原语内并行装载的分步（一拍一笔 X42）*/
/* θ 冷启动探测计数：达妙应答式协议（收到命令才回反馈帧）⇒ 上电后 FIFO 恒空，
 * 首次点动拿不到"当前角"。探测 = 发一帧使能（幂等，激发一帧反馈），下拍重试取位。
 * 有界 3 次，耗尽即 E_FEEDBACK（真断链），不无限等。 */
static uint8_t  s03_jog_probe;

/* 停止/保持事务（03 自有）：bit0=#5 停车未确认 bit1=#6 停车未确认 */
static uint8_t s03_stop_pending;
static uint8_t s03_stop_try[2];
/* 停车确认必须挂靠"本事务开始之后"的证据代次 + 本事务至少一笔 StopNow 已成功发出。
 * 不能用事务前的停转缓存当拍清位（否则 0 帧发送即"确认"），且同拍只许发一笔。 */
static uint32_t s03_stop_base_gen[2];  /* 事务起点各轴取证代次（之后的新代次才有效）*/
static uint8_t  s03_stop_sent_mask;    /* bit=1 本事务该轴至少一笔 StopNow 发送成功 */
static uint8_t  s03_stop_rr;           /* 单拍单笔轮转：本拍允许发帧的轴 */
static uint8_t s03_theta_hold_try;
static bool    s03_theta_hold_pend;     /* θ 保持未确证（发送失败/重发耗尽/无新鲜角度）
                                         * ⇒ 未了结前不算空闲，不接新动作/不收尾取消 */
static uint8_t s03_telehome_token;      /* 受控寻底令牌（见 Arm03_TeleHomeArmToken） */
static bool s03_telehome_abort;
static int32_t s03_tele_origin_pulse; /* 机械逻辑0在电机当前会话内的脉冲坐标。 */
static bool    s03_cancel_pending;      /* 停车事务由取消触发 ⇒ 停稳确认后回 DONE */
static bool    s03_dm_ready;            /* DM4310 已使能（每次上电一次；随 arm03_reset 清除） */
static uint8_t s_seq_mat_sample_jog;    /* sq=J 物料采样：放行 θ/tele JOG，不动视觉/不发请求 */

/* 取消闩锁：Submit(CANCEL) 只复制进此闩锁，不发总线帧、
 * 不直接推进状态机；由 X42Task（arm03_poll）取走后执行停车。 */
static struct {
    volatile uint8_t pending;
    Arm03Request_t req;
} s03_cancel_latch;

/* 跨任务临界区：只保护 Submit(JetsonLinkTask/控制台) 与 poll(X42Task)
 * 共享槽/闩锁/快照标量的复制与交换；区内禁 HAL/总线/打印。
 * CS 正确性由目标端 PRIMASK 保证。 */
#define ARM03_CS_ENTER()  uint32_t arm03_pm_ = __get_PRIMASK(); __disable_irq()
#define ARM03_CS_LEAVE()  __set_PRIMASK(arm03_pm_)

/* 启动锁存与状态流代次 */
static uint8_t  s03_start_consumed;
static uint32_t s03_offer_gen;
static uint32_t s03_offer_ms;
static uint32_t s03_fault_mask;         /* bit0=发送失败 bit1=保持未确证；未定义位恒 0 */
static uint32_t s03_uptime_ms;

/* 控制会话（跨 MCU 复位唯一身份）。固件内**没有任何可信来源** ⇒ 默认未绑定，
 * 状态报告 E_SESSION 且启动不可用。 */
static bool     s03_epoch_bound;
static uint64_t s03_epoch;

/* 03 自有 X42 取证：每拍最多**一笔**事务，转速/位置分步推进。
 * [0]=#5 升降 [1]=#6 伸缩；一轮（转速+位置）都成功且都新鲜才产出"停转"样本。 */
typedef struct {
    uint8_t  step;            /* 0=待读转速 1=待读位置 */
    bool     speed_ok, pos_ok;
    int16_t  rpm;
    uint16_t counts;
    uint16_t prev_counts;
    bool     have_prev;
    uint32_t t_speed_ms, t_pos_ms;
    uint32_t gen;             /* 每完成一轮合格样本 +1 */
    bool     stopped;
    uint32_t stopped_gen;
} Arm03Ev_t;
static Arm03Ev_t s03_ev[2];
static uint8_t   s03_rr;     /* 轮转：0=#5 1=#6 */
/* "每次调度最多开始一笔 X42 事务"——只统计 RS485（X42）事务；
 * DM4310 走 CAN1，是另一条总线，不受这一笔约束。 */
static bool s03_bus_used;

/* ---- 小工具 ---- */

static bool arm03_req_equal(const Arm03Request_t *a, const Arm03Request_t *b)
{
    return a->session == b->session && a->id == b->id && a->source == b->source
        && a->op == b->op && a->axis == b->axis && a->delta == b->delta
        && a->target == b->target;
}

static bool arm03_req_same_identity(const Arm03Request_t *a, const Arm03Request_t *b)
{
    return a->source == b->source && a->session == b->session && a->id == b->id;
}

static Arm03Receipt_t arm03_reject(Arm03Error_t e)
{
    /* 有活动请求/槽请求/待执行取消时，新请求的拒绝
     * 不得污染活动请求的原收据——只回返回码，全局收据留给所有者更新。 */
    if (s03_active_valid || s03_slot.occupied || s03_cancel_latch.pending) {
        return ARM03_REJECTED;
    }
    s03_error   = e;
    s03_receipt = ARM03_REJECTED;
    s03_generation++;
    return ARM03_REJECTED;
}

static Arm03Receipt_t arm03_busy(void)
{
    if (s03_active_valid || s03_cancel_latch.pending) {   /* 槽满本身不改活动收据 */
        return ARM03_BUSY;
    }
    s03_error   = ARM03_E_BUSY;
    s03_receipt = ARM03_BUSY;
    s03_generation++;
    return ARM03_BUSY;
}

/* 拒绝一条**已从槽取出**的请求（没派发过任何帧，无需停车事务） */
static void arm03_reject_active(Arm03Error_t e)
{
    s03_active_valid = false;
    s03_slot.occupied = false;
    s03_state   = ARM03_WAIT;
    s03_receipt = ARM03_REJECTED;
    s03_error   = e;
    s03_t0 = 0u;
    s03_act_t0 = 0u;
    s03_generation++;
    if (s03_last_valid) { s03_last_receipt = s03_receipt; s03_last_error = s03_error; }
    Dbg_Printf("[ARM03] REJ e=%u\r\n", (unsigned)e);
}

/* 完成一条动作 ⇒ 回 WAIT（UNFOLD 走 READY，单独处理） */
static void arm03_finish(uint8_t done_mask)
{
    s03_done_mask = done_mask;
    s03_active_valid = false;
    s03_slot.occupied = false;
    s03_state   = ARM03_WAIT;
    s03_receipt = ARM03_DONE;
    s03_error   = ARM03_E_NONE;
    s03_t0 = 0u;
    s03_act_t0 = 0u;
    s03_phase = 0u;
    s03_generation++;
    if (s03_last_valid) { s03_last_receipt = s03_receipt; s03_last_error = s03_error; }
    Dbg_Printf("[ARM03] DONE m=%u\r\n", (unsigned)done_mask);
}

static void arm03_request_stop(void);
static bool arm_set_lift_enabled(uint8_t enabled);

/* 进入故障保持：撤销目标、请求停车/保持、夹爪保持原样、不自动重试/恢复 */
static void arm03_fail(Arm03Error_t e)
{
    if (s03_state != ARM03_FAULT_HOLD) {
        s03_state = ARM03_FAULT_HOLD;
        s03_active_valid = false;
        s03_slot.occupied = false;
        s03_receipt = ARM03_FAILED;
        s03_error   = e;
        s03_t0 = 0u;
        s03_act_t0 = 0u;
        s03_phase = 0u;
        if (e == ARM03_E_SEND) { s03_fault_mask |= 0x01u; }
        s03_generation++;
        arm03_request_stop();
    } else {
        s03_active_valid = false;
        s03_slot.occupied = false;
        s03_receipt = ARM03_FAILED;
        s03_error   = e;
        s03_t0 = 0u;
        s03_act_t0 = 0u;
        s03_phase = 0u;
        if (e == ARM03_E_SEND) { s03_fault_mask |= 0x01u; }
        s03_generation++;
        arm03_request_stop();
    }
    if (s03_last_valid) { s03_last_receipt = s03_receipt; s03_last_error = s03_error; }
    Dbg_Printf("[ARM03] FAULT e=%u\r\n", (unsigned)e);
}

/* ---- 公开 API ---- */

Arm03Receipt_t Arm03_Submit(const Arm03Request_t *req)
{
    if (req == NULL) { return ARM03_REJECTED; }
    const bool place_sample_jog = false;

    /* 身份与格式（纯软件检查；拒绝不动执行器）。ARM03_INTERNAL 为受控寻底
     * 专用来源，仅 TELE JOG 可用且须令牌已武装（令牌在模式门再核一次）。 */
    if (req->id == 0u || req->session == 0u) { return arm03_reject(ARM03_E_SESSION); }
    if (req->source != ARM03_SCREEN && req->source != ARM03_PA5 &&
        req->source != ARM03_BENCH &&
        !(req->source == ARM03_INTERNAL && req->op == ARM03_JOG &&
          req->axis == ARM03_TELE)) { return arm03_reject(ARM03_E_SESSION); }
    if (req->op != ARM03_START && req->op != ARM03_JOG &&
        req->op != ARM03_RETURN_CLEAR && req->op != ARM03_ROTATE_RETRACT &&
        req->op != ARM03_CANCEL) { return arm03_reject(ARM03_E_MODE); }
    if (req->op == ARM03_JOG) {
        if (req->axis > ARM03_GRIP) { return arm03_reject(ARM03_E_RANGE); }
        if (req->target != 0u)      { return arm03_reject(ARM03_E_RANGE); }
        if (req->delta == 0 || req->delta == INT32_MIN) { return arm03_reject(ARM03_E_RANGE); }
    } else {
        /* 非 JOG：axis 必须 0、delta 必须 0 */
        if (req->axis != ARM03_THETA) { return arm03_reject(ARM03_E_RANGE); }
        if (req->delta != 0)          { return arm03_reject(ARM03_E_RANGE); }
        if (req->op == ARM03_START || req->op == ARM03_CANCEL) {
            if (req->target != 0u) { return arm03_reject(ARM03_E_RANGE); }
        } else if (req->target > 2u) {
            return arm03_reject(ARM03_E_RANGE);
        }
    }

    /* 同身份重发：原文相同只回原收据；原文不同 = CONFLICT，绝不执行 */
    if (s03_active_valid && arm03_req_same_identity(req, &s03_active)) {
        if (arm03_req_equal(req, &s03_active)) { return s03_receipt; }
        return arm03_reject(ARM03_E_CONFLICT);
    }
    if (s03_slot.occupied && arm03_req_same_identity(req, &s03_slot.req)) {
        if (arm03_req_equal(req, &s03_slot.req)) { return ARM03_QUEUED; }
        return arm03_reject(ARM03_E_CONFLICT);
    }
    if (s03_last_valid && arm03_req_same_identity(req, &s03_last_req)) {
        if (arm03_req_equal(req, &s03_last_req)) {
            s03_receipt = s03_last_receipt;
            s03_error   = s03_last_error;
            return s03_last_receipt;
        }
        return arm03_reject(ARM03_E_CONFLICT);
    }

    /* 取消优先于待取普通请求：**不能被槽满吞掉**。
     * Submit 只复制——空闲态纯软件收尾 DONE；
     * 有在途动作/停车事务 ⇒ 写独立取消闩锁、返回 ACCEPTED。不发任何总线帧、
     * 不改状态机（FAULT 停车由 X42Task 取走闩锁后执行）。 */
    if (req->op == ARM03_CANCEL) {
        ARM03_CS_ENTER();
        /* θ 保持未确证同样不算完全空闲（保持未决 ⇒ 走闩锁由所有者收尾） */
        const bool idle = (s03_state == ARM03_WAIT) && (s03_stop_pending == 0u) &&
                          !s03_theta_hold_pend &&
                          !s03_active_valid && !s03_slot.occupied &&
                          (s03_cancel_latch.pending == 0u);
        if (idle) {
            s03_slot.occupied = false;
            s03_last_valid = true;
            s03_last_req = *req;
            s03_receipt = ARM03_DONE;
            s03_error   = ARM03_E_CANCELED;
            s03_generation++;
            s03_last_receipt = s03_receipt;
            s03_last_error   = s03_error;
            ARM03_CS_LEAVE();
            return ARM03_DONE;
        }
        s03_cancel_latch.pending = 1u;
        s03_cancel_latch.req = *req;
        ARM03_CS_LEAVE();
        return ARM03_ACCEPTED;
    }

    /* 停止/保持未决 ⇒ 不接新动作（θ 保持未确证同样算未决） */
    if (s03_stop_pending != 0u || s03_theta_hold_pend) { return arm03_reject(ARM03_E_HOLD); }
    if (s03_state == ARM03_FAULT_HOLD) { return arm03_reject(ARM03_E_HOLD); }

    /* 模式与状态门（静态部分；动态复核在受理拍再做一次） */
    if (req->op == ARM03_START) {
        if (GC1_DBG03_MODE != 2 && !GC1_WITH_SINGLE_ITEM) { return arm03_reject(ARM03_E_MODE); }
        if (s03_start_consumed != 0u) { return arm03_reject(ARM03_E_CONFLICT); }
        if (s03_state != ARM03_WAIT)  { return arm03_reject(ARM03_E_MODE); }
    } else if (req->op == ARM03_JOG) {
        if (GC1_DBG03_MODE != 1 && !GC1_ARM_POSE_SAMPLING &&
            req->source != ARM03_INTERNAL && !place_sample_jog) {
            return arm03_reject(ARM03_E_MODE);
        }
        if (s03_state != ARM03_WAIT) { return arm03_reject(ARM03_E_MODE); }
    } else {
        if (GC1_DBG03_MODE != 2 && !GC1_WITH_SINGLE_ITEM) { return arm03_reject(ARM03_E_MODE); }
        if (s03_state != ARM03_READY) { return arm03_reject(ARM03_E_BASE); }
    }

    /* 槽满拒绝（不覆盖已在槽里的那条） */
    if (s03_slot.occupied) { return arm03_busy(); }

    ARM03_CS_ENTER();
    s03_slot.occupied = true;
    s03_slot.req = *req;              /* 按值保存：调用方之后改原结构不影响动作 */
    s03_receipt = ARM03_QUEUED;
    s03_error   = ARM03_E_NONE;
    s03_generation++;
    ARM03_CS_LEAVE();
    Dbg_Printf("[ARM03] Q op=%u src=%u id=%lu\r\n",
               (unsigned)req->op, (unsigned)req->source, (unsigned long)req->id);
    return ARM03_QUEUED;
}

bool Arm03_CancelStartup(const Arm03Request_t *started)
{
    if (started == NULL || started->source != ARM03_SCREEN || started->op != ARM03_START ||
        started->session == 0u || started->id == 0u) { return false; }
    ARM03_CS_ENTER();
    const Arm03Request_t *held = s03_slot.occupied ? &s03_slot.req :
                                (s03_active_valid ? &s03_active : NULL);
    bool match = held != NULL && arm03_req_equal(held, started);
    if (match && s03_cancel_latch.pending == 0u) {
        s03_cancel_latch.req = *started;
        s03_cancel_latch.req.op = ARM03_CANCEL;
        s03_cancel_latch.pending = 1u;
    }
    ARM03_CS_LEAVE();
    return match; /* 停车/保持与完成判定仍由既有arm03_poll/stop_step推进。 */
}

bool Arm03_GetSnapshot(Arm03Snapshot_t *out)
{
    if (out == NULL) { return false; }
    /* 纯拷贝：不轮询任何硬件、不调用证据回调。
     * 状态/收据/错误/请求是"即时事实"⇒ 直接取当前值（Submit 被拒后立刻可查）；
     * 就绪掩码与反馈需要证据评估 ⇒ 取 arm03_poll（唯一所有者）发布的缓存。
     * 标量读取加短临界区（与 Submit/poll 的写入互斥；区内无 HAL/打印）。 */
    ARM03_CS_ENTER();
    *out = s03_snap;
    out->state      = s03_state;
    out->receipt    = s03_receipt;
    out->error      = s03_error;
    out->generation = s03_generation;
    if (s03_active_valid) {
        out->request = s03_active;
    } else if (s03_slot.occupied) {
        out->request = s03_slot.req;
    } else if (s03_last_valid) {
        out->request = s03_last_req;      /* 完成/拒绝后保留对应请求身份 */
    } else {
        memset(&out->request, 0, sizeof(out->request));
    }
    out->start_consumed     = s03_start_consumed;
    out->stop_pending       = s03_stop_pending;
    out->theta_hold_pending = (uint8_t)(s03_theta_hold_pend ? 1u : 0u);
    out->active_mask        = s03_active_mask;
    out->done_mask          = s03_done_mask;
    ARM03_CS_LEAVE();
    return true;
}

/* 单轴配置的数值合同：lo≤hi、tol/speed/timeout 严格>0、超时与帧龄 <2^31ms */
static bool arm03_axis_cfg_ok(const Arm03AxisCfg_t *a)
{
    if (!a->valid) { return true; }                    /* 未声明有效 ⇒ 该轴不参与动作 */
    if (a->lo >= a->hi) { return false; }
    if (a->tol == 0u) { return false; }
    if (a->speed == 0u) { return false; }
    if (a->timeout_ms == 0u || a->timeout_ms > ARM03_TIMEOUT_MAX) { return false; }
    if (a->feedback_max_age_ms == 0u || a->feedback_max_age_ms > ARM03_TIMEOUT_MAX) { return false; }
    return true;
}

static bool arm03_jog_cfg_ok(const Arm03JogCfg_t *j, Arm03Axis_t axis)
{
    if (!j->valid) { return true; }
    if (j->max_abs_delta == 0u) { return false; }
    if (j->timeout_ms == 0u || j->timeout_ms > ARM03_TIMEOUT_MAX) { return false; }
    if (axis == ARM03_GRIP) {
        /* 夹爪范围是脉宽：500..2500µs，且 lo<hi（只在本轴使用） */
        if (j->grip_lo_us < 500u || j->grip_hi_us > 2500u) { return false; }
        if (j->grip_lo_us >= j->grip_hi_us) { return false; }
    } else if (j->grip_lo_us != 0u || j->grip_hi_us != 0u) {
        return false;                                  /* 非 GRIP 项必须 0 */
    }
    return true;
}

static bool arm03_cfg_ok(const Arm03Config_t *c)
{
    /* theta 必须可安全换算为 float 度（0.01deg 单位；留足 float 尾数余量） */
    if (c->startup.valid) {
        if (c->startup.grip_boot_policy_valid &&
            (!c->jog[ARM03_GRIP].valid ||
             c->startup.grip_open_us < c->jog[ARM03_GRIP].grip_lo_us ||
             c->startup.grip_open_us > c->jog[ARM03_GRIP].grip_hi_us)) { return false; }
        if (c->startup.theta_observe_cdeg > 21474836 || c->startup.theta_observe_cdeg < -21474836) {
            return false;
        }
        if (c->startup.timeout_ms == 0u || c->startup.timeout_ms > ARM03_TIMEOUT_MAX) { return false; }
        /* 目标必须在已声明有效轴的行程内；未声明有效的轴不做范围约束 */
        if (c->axis[ARM03_THETA].valid &&
            (c->startup.theta_observe_cdeg < c->axis[ARM03_THETA].lo ||
             c->startup.theta_observe_cdeg > c->axis[ARM03_THETA].hi)) { return false; }
        if (c->axis[ARM03_LIFT].valid &&
            (c->startup.lift_top_pulse < c->axis[ARM03_LIFT].lo ||
             c->startup.lift_top_pulse > c->axis[ARM03_LIFT].hi)) { return false; }
        if (c->axis[ARM03_TELE].valid &&
            (c->startup.tele_outer_pulse < c->axis[ARM03_TELE].lo ||
             c->startup.tele_outer_pulse > c->axis[ARM03_TELE].hi)) { return false; }
    }
    for (uint8_t i = 0u; i < 3u; i++) {
        if (!arm03_axis_cfg_ok(&c->axis[i])) { return false; }
    }
    for (uint8_t i = 0u; i < 4u; i++) {
        if (!arm03_jog_cfg_ok(&c->jog[i], (Arm03Axis_t)i)) { return false; }
    }
    for (uint8_t i = 0u; i < 3u; i++) {
        const Arm03TransferCfg_t *t = &c->transfer[i];
        if (!t->valid) { continue; }
        if (t->lift_up_sign != 1 && t->lift_up_sign != -1) { return false; }
        if (t->tele_retract_sign != 1 && t->tele_retract_sign != -1) { return false; }
        if (t->turn_sign != 1 && t->turn_sign != -1) { return false; }
        if (t->timeout_ms == 0u || t->timeout_ms > ARM03_TIMEOUT_MAX) { return false; }
    }
    if (c->limits.valid) {
        if (c->limits.lift_up_sign != 1 && c->limits.lift_up_sign != -1) { return false; }
        if (c->limits.tele_outer_tol_pulse > ARM03_TIMEOUT_MAX) { return false; }
    }
    return true;
}

/* 配置/证据只允许在"完全空闲"时替换：WAIT、无待取、无在途、无停止/保持事务
 * （θ 保持未确证同样算未决） */
static bool arm03_idle_for_config(void)
{
    return s03_state == ARM03_WAIT && !s03_slot.occupied && !s03_active_valid
        && s03_stop_pending == 0u && !s03_theta_hold_pend;
}

Arm03Receipt_t Arm03_SetConfig(const Arm03Config_t *cfg)
{
    if (cfg == NULL) { return arm03_reject(ARM03_E_CONFIG); }
    if (!arm03_idle_for_config()) { return arm03_busy(); }   /* 忙 ⇒ BUSY，且不改原配置 */
    if (!arm03_cfg_ok(cfg))      { return arm03_reject(ARM03_E_CONFIG); }

    s03_config = *cfg;               /* 按值保存，不保留调用方指针 */
    s03_config_valid = true;
    s03_generation++;
    s03_error   = ARM03_E_NONE;
    s03_receipt = ARM03_DONE;
    Dbg_Printf("[ARM03] cfg ok gen=%lu\r\n", (unsigned long)s03_generation);
    return ARM03_DONE;
}

bool Arm03_BindEvidence(const Arm03EvidenceOps_t *ops)
{
    if (ops == NULL) { return false; }
    if (!arm03_idle_for_config()) { return false; }   /* 非空闲 ⇒ 保持原绑定、报告失败 */
    s03_ops = *ops;
    s03_generation++;
    Dbg_Printf("[ARM03] evidence bound\r\n");
    return true;
}

/* 寻底重锚：把伸缩命令坐标模型的当前缓存改写为
 * 实测量（真硬底=0）。只动坐标账、不发总线帧；仅在无在途/无占槽/无取消挂起时
 * 受理一次调用方的锚点事实（由启动序列的爬行寻底+堵转检测提供）。
 * 升降**不**重锚：顶部有用户保留余量的构件，停位即 0（相对框架，用法全为差值）。 */
bool Arm03_RebaseTeleCache(int32_t tele_pulse, int32_t verified_raw_count)
{
    if (!arm03_idle_for_config() || s03_cancel_latch.pending || s03_telehome_abort) { return false; }
    /* 调用者提交已验证且新鲜的物理锚点；后续绝对命令加电机原点偏置。
     * 不发清零/存零帧，不改驱动器持久参数。512/25 counts/pulse，最近整数舍入。 */
    int64_t scaled = (int64_t)verified_raw_count * 25;
    int64_t origin = (scaled >= 0 ? scaled + 256 : scaled - 256) / 512 - tele_pulse;
    if (origin < INT32_MIN || origin > INT32_MAX) { return false; }
    s03_tele_origin_pulse = (int32_t)origin;
    s_sent.tele_pulse = tele_pulse;
    s03_tele_target = tele_pulse;
    s03_generation++;
    Dbg_Printf("[ARM03] tele anchor rebased to %d\r\n", (int)tele_pulse);
    return true;
}

/* 受控寻底令牌。武装仅受理在完全空闲（无槽/无在途/无停止未决/
 * 非故障保持），撤除恒可。令牌存在期间且仅期间，ARM03_INTERNAL+TELE+JOG 可过
 * 模式门；槽/停止/窗口其余守卫照常生效。 */
bool Arm03_TeleHomeArmToken(void)
{
    if (s03_active_valid || s03_slot.occupied || s03_cancel_latch.pending ||
        s03_stop_pending != 0u || s03_theta_hold_pend ||
        s03_state == ARM03_FAULT_HOLD) { return false; }
    s03_telehome_token = 1u;
    return true;
}

bool Arm03_TeleHomeDisarmToken(void)
{
    s03_telehome_token = 0u;
    return true;
}

void Arm03_TeleHomeAbort(void)
{
    s03_telehome_token = 0u;
    s03_telehome_abort = true; /* 不在 TeleHome_Poll 中发总线，保留单拍预算。 */
}

/* 跨 MCU 复位的控制会话令牌。0 拒绝；只允许在未开放控制前绑定一次。
 * ⚠ 固件内**没有**任何可信来源调用它 ⇒ 默认未绑定 ⇒ SCREEN/PA5 启动不可用。 */
bool JetLink_BindControlEpoch(uint64_t epoch)
{
    if (epoch == 0u) { return false; }
    if (s03_epoch_bound) { return false; }            /* 只绑一次，跨复位身份不得复用 */
    s03_epoch = epoch;
    s03_epoch_bound = true;
    s03_generation++;
    return true;
}

bool Arm03_GetControlEpoch(uint64_t *out)
{
    if (out == NULL || !s03_epoch_bound) { return false; }
    *out = s03_epoch;
    return true;
}

/* ---- 内部轮询与状态推进 ---- */
