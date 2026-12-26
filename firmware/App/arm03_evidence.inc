/* ------------------------------------------------------------------
 * 启动展开引擎（中）：反馈取证、轴目标下发、回转零点保存
 * 三轴反馈怎样取证、目标怎样发给电机（含重发节流），θ 车头零点怎样断电保存。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* ---- 03 自有 X42 取证：每次调度最多**一笔**事务，转速/位置分步推进 ----
 * 返回 true = 本轮产出了一代合格样本（转速 + 位置都读到）。
 * ⚠ 读失败**当拍**撤销该轴停转证据（代次不前进），不得用上一拍样本续命。 */
static bool arm03_ev_step(uint8_t idx)
{
    Arm03Ev_t *e = &s03_ev[idx];
    uint8_t addr = (idx == 0u) ? (uint8_t)ARM_ADDR_LIFT : (uint8_t)ARM_ADDR_TELE;

    if (e->step == 0u) {
        s03_bus_used = true;
        if (X42_ReadSpeed(addr, &e->rpm) != MOTOR_BUS_OK) {
            e->speed_ok = false; e->pos_ok = false;
            e->step = 0u;
            return false;
        }
        e->speed_ok   = true;
        e->t_speed_ms = HAL_GetTick();
        e->step = 1u;
        return false;                          /* 本拍只做了一笔事务 */
    }

    s03_bus_used = true;
    if (X42_ReadPositionRaw(addr, &e->counts) != MOTOR_BUS_OK) {
        e->speed_ok = false; e->pos_ok = false;
        e->step = 0u;
        return false;
    }
    e->pos_ok   = true;
    e->t_pos_ms = HAL_GetTick();
    e->step = 0u;

    /* 自洽"停转"：转速报 0 且单圈读数在相邻两代之间没变（单圈只作在动/静止证据） */
    bool counts_still = e->have_prev && (e->counts == e->prev_counts);
    e->stopped = (e->rpm == 0) && counts_still;
    e->prev_counts = e->counts;
    e->have_prev = true;
    e->gen++;
    e->stopped_gen = e->gen;
    return true;
}

static uint32_t arm03_axis_age_ms(uint8_t idx)
{
    return HAL_GetTick() - s03_ev[idx].t_pos_ms;
}

static bool arm03_axis_stopped(uint8_t idx)
{
    const Arm03Ev_t *e = &s03_ev[idx];
    return e->gen != 0u && e->stopped && (e->stopped_gen == e->gen)
        && e->speed_ok && e->pos_ok && e->rpm == 0
        && arm03_axis_age_ms(idx) <= ARM03_FB_MAX_AGE_MS;
}

/* XAUT 持续绝对目标重发 + 防轰总线节流：目标变更立即发，到位前每 150ms 重发一次，
 * 既越过 X42 回零/重使能后的受理恢复窗（避免 ACK 后不动），又不以 500Hz 抢占半双工总线。 */
#define ARM_FL_X42_RESEND_MS 150u
static uint8_t s_fl_x42_ack[2];
static int32_t s_fl_x42_sent[2];
static uint32_t s_fl_x42_tx_ms[2];
static uint32_t s_fl_lift_poll_ms;
static uint32_t s_fl_tele_poll_ms;
static uint8_t s_fl_tele_homed; /* XAUT 原则：上电碰撞回零建零点后全赛复用，赛中不再重复撞限位 */
static uint8_t s_fl_place_stack_color; /* 层2码垛对位目标色（1..6=对同色已放物料顶面；0=对圆环） */
static uint8_t  s_fl_need_theta_stop;  /* 回转中途被中止后，须先等 θ 停稳再重新使能 #5 升降 */
static float    s_fl_stop_th;
static uint32_t s_fl_stop_gen;

static bool arm03_send_theta(int32_t target_cdeg);

static bool arm_fl_theta_stopped_ready(const DmFeedbackSnapshot_t *fb)
{
    if (s_fl_need_theta_stop == 0u) { return true; }
    if (s_fl_stop_gen == 0u || s_fl_stop_gen == fb->generation ||
        fabsf(fb->theta_deg - s_fl_stop_th) > 0.5f) {
        s_fl_stop_gen = fb->generation;
        s_fl_stop_th  = fb->theta_deg;
        (void)arm03_send_theta((int32_t)lroundf(fb->theta_deg * 100.0f));
        (void)DM_RequestFeedback();
        return false;
    }
    s_fl_need_theta_stop = 0u;
    s_fl_stop_gen        = 0u;
    return true;
}

void Arm_SeqSetPlaceStackColor(uint8_t color)
{
    s_fl_place_stack_color = (color <= 6u) ? color : 0u;
}

static void arm_fl_x42_invalidate(uint8_t idx)
{
    if (idx < 2u) {
        s_fl_x42_ack[idx]   = 0u;
        s_fl_x42_tx_ms[idx] = 0u;
    } else {
        s_fl_x42_ack[0]   = 0u; s_fl_x42_ack[1]   = 0u;
        s_fl_x42_tx_ms[0] = 0u; s_fl_x42_tx_ms[1] = 0u;
    }
}
static bool arm_set_lift_enabled(uint8_t enabled)
{
    /* X42 异步发送，失能帧必须发完才许转，恢复帧发完才许缩臂。 */
    const bool ok = X42_Enable(ARM_ADDR_LIFT, enabled) == MOTOR_BUS_OK &&
                    MotorBus_WaitIdle() == MOTOR_BUS_OK;
    if (ok) {
        osDelay(10); /* 官方例程 10ms 帧间隔，杜绝使能帧与下一帧位置命令粘包 */
        arm_fl_x42_invalidate(0u);
    }
    return ok;
}

/* 证据快照的**唯一**发布路径 = 既定 read_axes 适配器。
 * 逐次评估真实调用；逐轴验证 valid 位、有限 θ、同钟帧龄、
 * **代次前进**（同代 = 同一份缓存，不给它续命）；任一不合格当拍全撤。
 * 自有 ev 循环的单圈 counts 只服务"停转"判定（内部），**不**充当快照里的
 * 多圈脉冲位置——单圈反馈仅证明停转，不升级绝对基准（origin 位由适配器负责，
 * 未标定源不得置位）。
 * s03_axes_gen 记录上次已消费代次；适配器 gen 不前进 ⇒ 视为读失败。 */
static uint32_t s03_axes_gen[3];

/* 请求受理时的证据代次盖章。机械原语只消费**受理之后**的新代次证据——
 * 受理前的旧快照（哪怕位置恰好过窗）不得授权任何派发/完成。 */
static uint32_t s03_prim_gen[3];

/* 同一真实样本可由就绪/点动/保持复读；原接收时刻不因读取刷新。
 * 各调用者不独占一次 FIFO，避免先读者把反馈抢空。 */
static bool arm03_read_theta(float *deg, uint32_t *sample_ms)
{
    if (!DM_PollPosDeg(deg) || !isfinite(*deg)) { return false; }
    *sample_ms = HAL_GetTick();
    return true;
}

static void theta_anchor_persist(int32_t theta_cdeg);   /* 定义见 arm03_send_theta 前 */

static void arm03_refresh_feedback(void)
{
    float fb = 0.0f;
    s03_fb.valid_mask  = 0u;
    s03_fb.origin_mask = 0u;

    /* 维护停止/保持用的实际θ；三轴仍由read_axes发布，不以读取时间续龄。 */
    uint32_t theta_ms;
    if (arm03_read_theta(&fb, &theta_ms)) {
        s_theta_fb_last = fb;
        s_theta_fb_ms   = theta_ms;
        s_theta_fb_ever = true;
        /* 车头零点圈数持久化：每拍消费的真实应用θ写 BKP（节流见定义）。 */
        theta_anchor_persist((int32_t)lroundf(fb * 100.0f));
    }

    if (s03_ops.read_axes == NULL) { return; }        /* 未绑定 ⇒ 快照保持未就绪 */

    Arm03Feedback_t ax;
    memset(&ax, 0, sizeof(ax));
    if (!s03_ops.read_axes(&ax)) { return; }          /* 失读当拍全撤 */
    if ((ax.valid_mask & 0x07u) != 0x07u) { return; } /* 三轴齐才有效 */
    if (!isfinite(ax.theta_deg)) { return; }

    uint32_t now = HAL_GetTick();
    for (uint8_t i = 0u; i < 3u; i++) {
        /* 同钟帧龄：适配器保证 sampled_ms 与 HAL_GetTick 同钟*/
        if ((uint32_t)(now - ax.sampled_ms[i]) > ARM03_FB_MAX_AGE_MS) { return; }
        if (ax.generation[i] == s03_axes_gen[i]) { return; }
    }
    for (uint8_t i = 0u; i < 3u; i++) { s03_axes_gen[i] = ax.generation[i]; }
    s03_fb = ax;                                      /* 全部验证通过才整份发布 */
}

/* ---- 派发（逐轴；返回 true = 帧已被驱动接受） ---- */

static volatile uint8_t s_seq_tele_tx;   /* 最近一次伸缩事务的 MotorBusStatus_t（台架诊断） */

/* 显式速度/acc 版本：台架相位分档用；帧编码/伸缩原点/计账只此一份。 */
static bool arm03_send_lift_tele_va(uint8_t idx, int32_t target_pulse, uint16_t vel, uint8_t acc)
{
    if (idx == 0u) {
        if (target_pulse < ARM_LIFT_MIN_PULSE || target_pulse > ARM_LIFT_MAX_PULSE) { return false; }
    } else if (idx == 1u) {
        if (target_pulse < ARM_TELE_MIN_PULSE || target_pulse > ARM_TELE_MAX_PULSE) { return false; }
    } else {
        return false;
    }
    uint8_t addr = (idx == 0u) ? (uint8_t)ARM_ADDR_LIFT : (uint8_t)ARM_ADDR_TELE;
    uint32_t mag;
    if (idx == 1u) {
        int64_t driver_target = (int64_t)target_pulse + s03_tele_origin_pulse;
        if (driver_target < INT32_MIN || driver_target > INT32_MAX) { return false; }
        target_pulse = (int32_t)driver_target;
    }
    if (vel == 0u) { vel = (uint16_t)ARM_VEL_RPM; }
    if (acc == 0u) { acc = (uint8_t)ARM_ACC; }
    mag = (uint32_t)((target_pulse < 0) ? -(int64_t)target_pulse : (int64_t)target_pulse);
    s03_bus_used = true;
    /* 持续重发 + 150ms 节流：
     * 1) 目标变更或未获 ACK ⇒ 0ms 立即发；
     * 2) 目标未变且已 ACK ⇒ 150ms 冷却期内跳过，满 150ms 自动重发，确保越过 X42 回零/重使能
     *    后的受理恢复窗（驱动回 02 OK 但暂未动），同时把半双工总线占用压在 ~10% 以下；
     * 3) 若拒收/超时 ⇒ 当场清堵转(0E 52 6B)+重使能+重发。 */
    const uint32_t tx_now = HAL_GetTick();
    if (idx < 2u && s_fl_x42_ack[idx] && s_fl_x42_sent[idx] == target_pulse &&
        (uint32_t)(tx_now - s_fl_x42_tx_ms[idx]) < ARM_FL_X42_RESEND_MS) {
        if (idx == 1u) { s_seq_tele_tx = (uint8_t)MOTOR_BUS_OK; }
        return true;
    }
    {
        const uint8_t dir = (target_pulse < 0) ? 1u : 0u;
        MotorBus_FlushRx();
        MotorBusStatus_t st = X42_SetPosition(addr, dir, vel, acc, mag, 1u, 0u);
        if (st == MOTOR_BUS_OK) { st = MotorBus_WaitIdle(); }
        if (st == MOTOR_BUS_OK) { st = MotorBus_WaitAck(addr, X42_CMD_POSITION, 25u); }
        osDelay(10);
        if (st != MOTOR_BUS_OK) {
            uint8_t rb[8] = {0};
            const uint16_t rn = MotorBus_GetLastRx(rb, sizeof(rb));
            Dbg_Printf("[X42] a=%u st=%d n=%u r=%02X %02X\r\n",
                       (unsigned)addr, (int)st, (unsigned)rn,
                       (unsigned)(rn > 1u ? rb[1] : 0u),
                       (unsigned)(rn > 2u ? rb[2] : 0u));
            /* 当场清堵转保护(0x0E) + 重使能(0xF3) + 帧间 10ms + 立刻重发一次 */
            (void)X42_ResetClogPro(addr);
            (void)MotorBus_WaitIdle();
            osDelay(10);
            (void)X42_Enable(addr, 1u);
            (void)MotorBus_WaitIdle();
            osDelay(10);
            MotorBus_FlushRx();
            st = X42_SetPosition(addr, dir, vel, acc, mag, 1u, 0u);
            if (st == MOTOR_BUS_OK) { st = MotorBus_WaitIdle(); }
            if (st == MOTOR_BUS_OK) { st = MotorBus_WaitAck(addr, X42_CMD_POSITION, 25u); }
            osDelay(10);
        }
        if (idx == 1u) { s_seq_tele_tx = (uint8_t)st; }
        if (idx < 2u) {
            s_fl_x42_tx_ms[idx] = HAL_GetTick();
            if (st == MOTOR_BUS_OK) {
                s_fl_x42_sent[idx] = target_pulse;
                s_fl_x42_ack[idx]  = 1u;
            }
        }
        return st == MOTOR_BUS_OK;
    }
}

static bool arm03_send_lift_tele(uint8_t idx, int32_t target_pulse)
{
    const Arm03Axis_t ax_id = (idx == 0u) ? ARM03_LIFT : ARM03_TELE;
    return arm03_send_lift_tele_va(idx, target_pulse, s03_config.axis[ax_id].speed,
                                   s03_config.axis[ax_id].acc);
}

/* ==== θ 车头零点圈数持久化 ====
 * 车头零点由 DMTool / w=1 固化进电机，绝对编码器单圈读数永久相对车头。
 * 多圈偏移 s_position_frame_turns 若只存 RAM、上电归零，单圈等价值就会被当成真实坐标
 * （例如 −543° 电机角被读成 +174°），绝对目标会绕远路转反。这里把应用帧 θ（相对
 * 车头零点的完整 cdeg）存 BKP16R/17R（断电不丢；复位原因已用 18/19），上电首次使能
 * 后按"最近等价"恢复圈数：MCU 复位/全断电/手动搬动<180°电机均确定性恢复。
 * 帧协变：序列目标=frame_base+常量，frame_anchor 随帧自适应 ⇒ 绑 turns 不改
 * 实际电机命令，只修正 [POSE] 读数与绝对目标。 */
#define THETA_ANCHOR_BKP_MAGIC   0x54484554uL   /* "THET" */
#define THETA_ANCHOR_MAGIC_REG   16u
#define THETA_ANCHOR_DATA_REG    17u
#define THETA_ANCHOR_PERIOD_CDEG 36000          /* 360°电机=单圈周期 */

#define ARM_THETA_CANON_MIN_CDEG (-28000)
#define ARM_THETA_CANON_MAX_CDEG 25000
#define ARM_INSPECT_MIN_CDEG     (-15000)
#define ARM_INSPECT_MAX_CDEG     (-3000)

static int32_t theta_wrap_half_turn(int32_t raw_cdeg)
{
    int32_t r = raw_cdeg % THETA_ANCHOR_PERIOD_CDEG;
    if (r >= 18000)  { r -= THETA_ANCHOR_PERIOD_CDEG; }
    if (r < -18000)  { r += THETA_ANCHOR_PERIOD_CDEG; }
    return r;
}

/* 纯函数（主机可测）：cur=上电单圈反馈cdeg(turns=0)，last=持久化应用θcdeg。
 * 返回 DM_BindPositionFrame 所需 turns（application = raw − turns×36000）。
 * 取 last 相对 cur 的最近等价（周期36000），假设手动搬动<180°电机。 */
static int32_t theta_anchor_bind_turns(int32_t cur_cdeg, int32_t last_cdeg)
{
    const int32_t d = last_cdeg - cur_cdeg;
    int32_t turns = d / THETA_ANCHOR_PERIOD_CDEG;
    if (d - turns * THETA_ANCHOR_PERIOD_CDEG > 18000)  { turns++; }
    if (d - turns * THETA_ANCHOR_PERIOD_CDEG < -18000) { turns--; }
    return -turns;
}

/* 统一选帧（主机可测）：冷启(motor_status==0)且处于审核姿态[-15000,-3000]时
 * 直接按车头零点半圈折叠绑帧，不被旧BKP从工作区/槽2跨±18000拉偏；其余有效规范BKP
 * 仅当绑定结果仍在[-28000,+25000]有效前侧工作半圆内才恢复。 */
static bool theta_anchor_select_turns(int32_t raw_cdeg, uint8_t motor_status,
                                      bool has_bkp, int32_t bkp_cdeg, int32_t *turns_out)
{
    if (turns_out == NULL) { return false; }
    const int32_t folded = theta_wrap_half_turn(raw_cdeg);
    if (motor_status == 0u &&
        folded >= ARM_INSPECT_MIN_CDEG && folded <= ARM_INSPECT_MAX_CDEG) {
        *turns_out = (raw_cdeg - folded) / THETA_ANCHOR_PERIOD_CDEG;
        return true;
    }
    if (has_bkp &&
        bkp_cdeg >= ARM_THETA_CANON_MIN_CDEG && bkp_cdeg <= ARM_THETA_CANON_MAX_CDEG) {
        const int32_t bt = theta_anchor_bind_turns(raw_cdeg, bkp_cdeg);
        const int32_t cand = raw_cdeg - bt * THETA_ANCHOR_PERIOD_CDEG;
        if (bt >= -4 && bt <= 4 &&
            cand >= ARM_THETA_CANON_MIN_CDEG && cand <= ARM_THETA_CANON_MAX_CDEG) {
            *turns_out = bt;
            return true;
        }
    }
    if (folded >= ARM_INSPECT_MIN_CDEG && folded <= ARM_INSPECT_MAX_CDEG) {
        *turns_out = (raw_cdeg - folded) / THETA_ANCHOR_PERIOD_CDEG;
        return true;
    }
    return false;
}

static void theta_anchor_persist(int32_t theta_cdeg)
{
    static int32_t s_last = INT32_MIN;
    static uint32_t s_ms;
    /* 未绑帧=单圈歧义值，且仅保存规范前侧半圆角[-28000,+25000]，防多圈漂移污染 BKP。 */
    if (!DM_PositionFrameConfirmed()) { return; }
    if (theta_cdeg < ARM_THETA_CANON_MIN_CDEG || theta_cdeg > ARM_THETA_CANON_MAX_CDEG) { return; }
    const uint32_t now = HAL_GetTick();
    int32_t diff = theta_cdeg - s_last;
    if (diff < 0) { diff = -diff; }
    if (s_last != INT32_MIN && diff < 100 && (now - s_ms) < 500u) { return; }
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    RTC->BKP16R = THETA_ANCHOR_BKP_MAGIC;
    RTC->BKP17R = (uint32_t)theta_cdeg;
    s_last = theta_cdeg;
    s_ms = now;
}

/* 等首帧按统一车头零点绑帧：冷启审核姿态免BKP直绑，其余有效规范BKP恢复；歧义缝拒绝伪造。 */
static bool theta_anchor_restore(void)
{
    if (DM_PositionFrameConfirmed()) { return true; }
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    const bool has_bkp = (RTC->BKP16R == THETA_ANCHOR_BKP_MAGIC);
    const int32_t last = has_bkp ? (int32_t)RTC->BKP17R : 0;
    DmFeedbackSnapshot_t fb;
    const uint32_t t0 = HAL_GetTick();
    for (;;) {
        if (DM_GetFeedbackSnapshot(&fb) && fb.valid && fb.generation &&
            isfinite(fb.theta_deg)) { break; }
        if (HAL_GetTick() - t0 > 300u) {
            Dbg_Printf("[THANCH] restore no fb turns=0\r\n");
            return false;
        }
    }
    const int32_t cur = (int32_t)lroundf(fb.theta_deg * 100.0f);
    int32_t bt = 0;
    if (!theta_anchor_select_turns(cur, fb.motor_status, has_bkp, last, &bt) ||
        !DM_BindPositionFrame(bt)) {
        Dbg_Printf("[THANCH] unresolved cur=%ld st=%u\r\n",
                   (long)cur, (unsigned)fb.motor_status);
        return false;
    }
    Dbg_Printf("[THANCH] turns=%ld last=%ld cur=%ld st=%u\r\n",
               (long)bt, (long)last, (long)cur, (unsigned)fb.motor_status);
    return true;
}


static bool arm03_send_theta_speed(int32_t target_cdeg, float speed)
{
        /* DM4310 上电默认失能；03 无回零流程 ⇒ 首次 θ 派发前必须显式使能
         * （已接受动作后，必要轴按已验证策略使能）。每次上电一次。 */
    if (!s03_dm_ready) {
        /* 必须在 DM_Enable() 之前先以只读查询绑帧：保留 motor_status==0 让审核姿态
         * [-15000,-3000] 确定性绑 turns=0，不被旧 BKP 拉偏（否则冷启动会绑错 180°）。 */
        if (!DM_PositionFrameConfirmed()) {
            (void)DM_RequestFeedback();
            (void)theta_anchor_restore();
        }
        if (!DM_ClearErr()) { return false; }
        if (!DM_Enable())   { return false; }
        s03_dm_ready = true;
        /* 使能即回帧（H_THETA 同款）；发位置命令前恢复车头零点圈数，
         * 否则首条绝对命令在 turns=0 单圈帧里绕远路。 */
        (void)theta_anchor_restore();
    }
    float deg = (float)target_cdeg * 0.01f;
    return DM_SetPosDeg(deg, speed);
}

static bool arm03_send_theta(int32_t target_cdeg)
{
    float speed = (float)s03_config.axis[ARM03_THETA].speed * 0.01f;
    if (speed <= 0.0f) { speed = ARM_THETA_SPEED; }
    return arm03_send_theta_speed(target_cdeg, speed);
}
