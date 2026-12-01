/* ------------------------------------------------------------------
 * 启动展开引擎（末）：就绪评估、展开流程、机械原语、主循环
 * arm03_poll 主循环及其调用的就绪评估、PRECHECK→UNFOLD→READY 展开流程和机械原语；上电后的启动展开在这里。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* ---- 就绪评估（WAIT 也周期评估，供按钮显示未就绪原因） ---- */

/* 实际位置证据（定义在机械原语一节；此处前置声明） */
static bool arm03_abs_lift(int32_t *pos);
static bool arm03_abs_tele(int32_t *pos);
static bool arm03_in_window(int32_t pos, int32_t target, uint32_t tol);
static bool arm03_swept_ok(void);
static bool arm03_accum_window(bool evidence_ok, bool in_window,
                               uint8_t idx, uint32_t gen);

static uint16_t arm03_eval_readiness(void)
{
    uint16_t m = 0u;

    /* bit1/bit2 都消费本拍实际反馈 ⇒ 先取证（read_axes 是证据快照唯一发布路径，逐次真实调用）。 */
    arm03_refresh_feedback();

    /* bit0 配置：启动配置完整（含保持/夹爪准备依据声明）+ 展开实际用到的两轴配置。
     * lift_hold/grip_boot 依据未声明 = 静态缺陷，PRECHECK 快速拒绝（见下）。 */
    if (s03_config_valid && s03_config.startup.valid &&
        s03_config.startup.lift_hold_valid && s03_config.startup.grip_boot_policy_valid &&
        s03_config.axis[ARM03_THETA].valid && s03_config.axis[ARM03_TELE].valid) {
        m |= 0x01u;
    }
    /* bit1 基准：回调存在 ≠ 基准已建立——必须本拍实际反馈带绝对基准位
     * （origin 标定过），且升降实际位置在配置最高位窗内。
     * 回调非 NULL / 配置有数值 / 上电清零，都不冒充基准。 */
    if ((s03_fb.origin_mask & 0x06u) == 0x06u) {
        int32_t pl = 0;
        bool lift_at_top = true;
        if (s03_config_valid && s03_config.startup.valid) {
            lift_at_top = arm03_abs_lift(&pl) &&
                arm03_in_window(pl, (int32_t)s03_config.startup.lift_top_pulse,
                                s03_config.startup.lift_top_tol_pulse);
        }
        if (lift_at_top) { m |= 0x02u; }
    }

    /* bit2 新鲜反馈： 逐次评估**真实调用** read_axes 并全链验证
     * （valid/有限 θ/同钟帧龄/代次前进；失读或缓存不续代 ⇒ 当拍全撤）。 */
    if ((s03_fb.valid_mask & 0x07u) == 0x07u) { m |= 0x04u; }

    /* bit3 底盘/机构静止：只信回调；未绑定 ⇒ 不置位（不拿 Mission IDLE 冒充停稳） */
    if (s03_ops.read_stationary != NULL && s03_ops.read_stationary(HAL_GetTick())) {
        m |= 0x08u;
    }
    /* bit4 停止/保持事务已了结（θ 保持未确证同样算未决） */
    if (s03_stop_pending == 0u && !s03_theta_hold_pend) { m |= 0x10u; }
    /* bit5 控制会话： epoch 已绑定 **且** read_control_ready 对当前请求
     * 来源真实放行（未绑定回调 ⇒ 保持未就绪，不冒充）。空闲显示时用零请求身份。 */
    if (s03_epoch_bound && s03_ops.read_control_ready != NULL) {
        Arm03Source_t src = s03_active_valid ? s03_active.source : ARM03_SCREEN;
        uint16_t sess = s03_active_valid ? s03_active.session : 0u;
        if (s03_ops.read_control_ready(src, sess)) { m |= 0x20u; }
    }
    /* bit6 启动准备姿态/扫掠依据： 真实调用判定，未绑定 ⇒ 不置位 */
    if (s03_ops.check_swept_range != NULL &&
        s03_ops.check_swept_range(&s03_active, &s03_fb)) {
        m |= 0x40u;
    }
    return m;
}

/* ---- 启动展开：PRECHECK → UNFOLD → READY（展开后保持 READY，不自动发车） ---- */

/* 控制会话许可的**持续**复核——对活动/保持请求保留的 source/session 检查，
 * 不只在 PRECHECK 查一次。epoch 未绑定 / 回调缺失 / 回调拒绝 ⇒ 一律不许可（fail-closed）。 */
static Arm03Error_t arm03_control_perm(Arm03Source_t src, uint16_t sess)
{
    if (!s03_epoch_bound || s03_ops.read_control_ready == NULL ||
        !s03_ops.read_control_ready(src, sess)) {
        return ARM03_E_SESSION;
    }
    return ARM03_E_NONE;
}

static void arm03_task_startup(void)
{
    uint32_t now = HAL_GetTick();

    if (!s03_active_valid) { return; }

    if (s03_state == ARM03_PRECHECK) {
        /* 无效启动配置 = 静态缺陷，取证再久也补不齐 ⇒
         * 有界快速拒绝，不得用 0x7FFFFFFF 当超时挂起等待。 */
        if (!s03_config_valid || !s03_config.startup.valid) {
            arm03_reject_active(ARM03_E_CONFIG);
            Dbg_Printf("[ARM03] PRECHECK rej (no startup cfg)\r\n");
            return;
        }
        /* 保持/夹爪准备依据未声明 = 静态缺陷，取证再久也补不齐 ⇒ 当拍快速拒绝，不用总超时挂起。 */
        if (!s03_config.startup.lift_hold_valid || !s03_config.startup.grip_boot_policy_valid) {
            arm03_reject_active(ARM03_E_CONFIG);
            Dbg_Printf("[ARM03] PRECHECK rej (startup basis)\r\n");
            return;
        }
        if (s03_t0 == 0u) { s03_t0 = (now == 0u) ? 1u : now; }
        /* PRECHECK 是"有界时间内的一次分步取证"：每拍重评当前证据，
         * 任何一项不足都只是继续观察到总超时，不在后台无限等待。 */
        s03_readiness = arm03_eval_readiness();

        uint32_t limit = s03_config.startup.timeout_ms;
        bool cfg_ok   = (s03_readiness & 0x01u) != 0u;
        bool base_ok  = (s03_readiness & 0x02u) != 0u;
        bool fb_ok    = (s03_readiness & 0x04u) != 0u;
        bool still_ok = (s03_readiness & 0x08u) != 0u;
        bool stop_ok  = (s03_readiness & 0x10u) != 0u;
        bool sess_ok  = (s03_readiness & 0x20u) != 0u;
        bool prep_ok  = (s03_readiness & 0x40u) != 0u;

        const bool move_ok = still_ok;
        if (cfg_ok && base_ok && fb_ok && move_ok && stop_ok && sess_ok && prep_ok) {
            /* 受理成功锁存一次启动；升降保持 top。在显式 START 时开爪，
             * 上电 WAIT 不输出 PWM；后续放置仍由 ArmWork 支持位/释放门执行。 */
            s03_start_consumed = 1u;
            s03_state   = ARM03_UNFOLD;
            s03_receipt = ARM03_ACCEPTED;
            s03_error   = ARM03_E_NONE;
            s03_t0      = (now == 0u) ? 1u : now;

            int32_t theta_t = s03_config.startup.theta_observe_cdeg;
            int32_t tele_t  = s03_config.startup.tele_outer_pulse;
            s03_theta_target_cdeg = theta_t;
            s03_tele_target       = tele_t;
            s03_arrive_cnt[0] = 0u; s03_arrive_cnt[2] = 0u;
            s03_arrive_gen[0] = 0u; s03_arrive_gen[2] = 0u;

            if (!Servo_EnableUs(s03_config.startup.grip_open_us)) {
                arm03_fail(ARM03_E_SEND);
                return;                     /* 开爪发送失败，不派发展开位置目标 */
            }
            s_grip_cmd_us = s03_config.startup.grip_open_us;

            /* 首轮**立即依次提交两轴**，不等第一轴到位才启动第二轴 */
            bool theta_ok = arm03_send_theta(theta_t);
            bool tele_ok  = arm03_send_lift_tele(1u, tele_t);
            if (tele_ok) {
                s_sent.tele_pulse = tele_t;
                s_target.tele_pulse = tele_t;
                s_target_valid = true;
            }
            s03_active_mask = 0x05u;                 /* θ=bit0, tele=bit2（框架位序） */
            if (!theta_ok || !tele_ok) {
                arm03_fail(ARM03_E_SEND);            /* 撤动作，不重试 */
                return;
            }
            s03_generation++;
            Dbg_Printf("[ARM03] PRECHECK ok -> UNFOLD\r\n");
            return;
        }

        if ((now - s03_t0) > limit) {
            /* 回 WAIT 并显示原因；**不消耗**这次启动（start_consumed 不动） */
            Arm03Error_t e = ARM03_E_CONFIG;
            if (cfg_ok) {
                e = !base_ok  ? ARM03_E_BASE
                  : !fb_ok    ? ARM03_E_FEEDBACK
                  : !still_ok ? ARM03_E_STILL
                  : !stop_ok  ? ARM03_E_HOLD
                  : !sess_ok  ? ARM03_E_SESSION
                  :             ARM03_E_BASE;    /* 只剩 prep 未满足 ⇒ 准备姿态/扫掠依据缺 */
            }
            Dbg_Printf("[ARM03] PRECHECK rej rd=0x%04x\r\n", (unsigned)s03_readiness);
            arm03_reject_active(e);
        }
        return;
    }

    if (s03_state == ARM03_UNFOLD) {
        /* PRECHECK 已过 ⇒ startup 配置必然有效 */
        uint32_t limit = s03_config.startup.timeout_ms;

        /* UNFOLD 全程持续消费必要证据与控制会话——受理时查一次不算数；
         * 任一失效当拍撤目标进停车保持。 */
        Arm03Error_t perk = arm03_control_perm(s03_active.source, s03_active.session);
        if (perk == ARM03_E_NONE &&
            (s03_ops.read_stationary == NULL || !s03_ops.read_stationary(now))) {
            perk = ARM03_E_STILL;            /* 底盘/机构静止许可被撤 */
        }
        if (perk == ARM03_E_NONE) { arm03_refresh_feedback(); }
        if (perk == ARM03_E_NONE && (s03_fb.valid_mask & 0x07u) != 0x07u) {
            perk = ARM03_E_FEEDBACK;         /* 轴反馈失读/过期/缓存冻结 */
        }
        if (perk == ARM03_E_NONE && !arm03_swept_ok()) {
            perk = ARM03_E_ROUTE;            /* 扫掠许可被撤 */
        }
        if (perk != ARM03_E_NONE) { arm03_fail(perk); return; }

        /* θ 到位：只认**不同 generation** 的新鲜合格采样（重读同一缓存不累计）。
         * 应答式协议：每拍重发同一目标换取反馈帧（与 JOG 推进拍同款）。 */
        (void)arm03_send_theta(s03_theta_target_cdeg);
        float fb = 0.0f;
        if (DM_PollPosDeg(&fb)) {
            s_theta_fb_last = fb;
            s_theta_fb_ms   = now;
            s_theta_fb_ever = true;
            s03_fb.generation[0]++;
            int32_t d = (int32_t)lroundf(fb * 100.0f) - s03_theta_target_cdeg;
            if (d < 0) { d = -d; }
            if (d <= (int32_t)s03_config.axis[ARM03_THETA].tol) {
                if (s03_arrive_cnt[0] < 0xFFu) { s03_arrive_cnt[0]++; }
            } else {
                s03_arrive_cnt[0] = 0u;              /* 先到轴偏离 ⇒ 撤销完成位 */
            }
        } else {
            s03_arrive_cnt[0] = 0u;                  /* 读失败当拍撤销，不用旧样本续命 */
        }

        /* tele 到位：停转缓存只证"没在动"，不是位置——到位必须
         * **实际位置窗**（origin 基准 + 受理后新代次 + 连续 N 拍合格）；
         * 失证/偏离当拍清零。只靠停转累计不得判 READY。 */
        {
            int32_t pt = 0;
            bool evt = arm03_abs_tele(&pt) && (s03_fb.generation[2] > s03_prim_gen[2]);
            bool tele_ok = evt && arm03_in_window(pt, s03_tele_target,
                                                  s03_config.axis[ARM03_TELE].tol);
            (void)arm03_accum_window(evt, tele_ok, 2u, s03_fb.generation[2]);
        }

        /* READY 前重验：θ/tele 到位计数已含"偏离即清零"，转换前再核
         * 升降实际仍在配置最高位窗内（展开全程不许掉出 top）。 */
        bool theta_done = (s03_arrive_cnt[0] >= ARM03_ARRIVAL_N);
        bool tele_done  = (s03_arrive_cnt[2] >= ARM03_ARRIVAL_N);

        if (theta_done && tele_done) {
            int32_t pl = 0;
            if (arm03_abs_lift(&pl) &&
                arm03_in_window(pl, (int32_t)s03_config.startup.lift_top_pulse,
                                s03_config.startup.lift_top_tol_pulse)) {
                s03_done_mask = 0x05u;
                s03_active_valid = false;
                s03_slot.occupied = false;
                s03_state   = ARM03_READY;
                s03_receipt = ARM03_DONE;
                s03_error   = ARM03_E_NONE;
                s03_t0 = 0u;
                s03_generation++;
                if (s03_last_valid) { s03_last_receipt = s03_receipt; s03_last_error = s03_error; }
                s03_readiness = arm03_eval_readiness();
                Dbg_Printf("[ARM03] UNFOLD -> READY\r\n");
                return;
            }
            /* 升降失证/掉出 top ⇒ 留在 UNFOLD 继续观察（总超时兜底），不 READY */
        }

        if ((now - s03_t0) > limit) { arm03_fail(ARM03_E_TIMEOUT); return; }
        return;
    }
}

/* ---- 机械原语（READY 下受理；每步都重验扫掠/许可，不只比终点） ---- */

/* 扫掠依据：只有证据适配明确给出"这一笔路径全程有证据"才放行；
 * 未绑定 ⇒ 一律拒绝（不自行拆临时绕障轨迹）。 */
static bool arm03_swept_ok(void)
{
    return s03_ops.check_swept_range != NULL && s03_ops.check_swept_range(&s03_active, &s03_fb);
}

/* 原语总超时：从动作受理（s03_act_t0）算起，阶段推进**不重置**总计时 */
static bool arm03_primitive_timeout(uint32_t now, uint32_t limit_ms)
{
    return limit_ms != 0u && (now - s03_act_t0) > limit_ms;
}

/* ---- 机械协同的**实际位置**证据 ----
 * 位置唯一来源 = read_axes 适配器快照（s03_fb）+ origin 位（绝对基准已标定）。
 * 单圈计数/未标定反馈不构成位置证据（fail-closed）；
 * 到位 = 新代次的实际位置落在目标窗内连续 N 次；偏离/失读当拍清零。 */

static bool arm03_abs_lift(int32_t *pos)
{
    if ((s03_fb.valid_mask & 0x02u) == 0u) { return false; }
    if ((s03_fb.origin_mask & 0x02u) == 0u) { return false; }   /* 未标定 ⇒ 非位置证据 */
    if (pos != NULL) { *pos = s03_fb.lift_pulse; }
    return true;
}

static bool arm03_abs_tele(int32_t *pos)
{
    if ((s03_fb.valid_mask & 0x04u) == 0u) { return false; }
    if ((s03_fb.origin_mask & 0x04u) == 0u) { return false; }
    if (pos != NULL) { *pos = s03_fb.tele_pulse; }
    return true;
}

static bool arm03_in_window(int32_t pos, int32_t target, uint32_t tol)
{
    int64_t d = (int64_t)pos - (int64_t)target;
    if (d < 0) { d = -d; }
    return d <= (int64_t)tol;
}

/* 实际越过避让高度：已在 clear 窗内，或按上升方向越过它 */
static bool arm03_passed_clear(int32_t pos, const Arm03TransferCfg_t *t, uint32_t tol)
{
    if (t->lift_up_sign >= 0) {
        return pos >= (int32_t)(t->lift_clear_pulse - (int64_t)tol);
    }
    return pos <= (int32_t)((int64_t)t->lift_clear_pulse + (int64_t)tol);
}

/* 逐轴"新代次 + 位置窗"合格采样累计（idx：s03_arrive_* 下标；gen：适配器代次）。
 * 证据失效或偏离 ⇒ 计数清零（不重读缓存续命）。返回 true = 已连续达标 N 次。 */
static bool arm03_accum_window(bool evidence_ok, bool in_window,
                               uint8_t idx, uint32_t gen)
{
    if (!evidence_ok || !in_window || s03_arrive_gen[idx] == gen) {
        if (!evidence_ok || !in_window) { s03_arrive_cnt[idx] = 0u; }
        return false;
    }
    s03_arrive_gen[idx] = gen;
    if (s03_arrive_cnt[idx] < 0xFFu) { s03_arrive_cnt[idx]++; }
    return s03_arrive_cnt[idx] >= ARM03_ARRIVAL_N;
}

/* 原语完成（回 READY，保持夹爪不动） */
static void arm03_primitive_done(uint8_t done_mask, const char *tag)
{
    s03_done_mask = done_mask;
    s03_active_valid = false;
    s03_slot.occupied = false;
    s03_state   = ARM03_READY;
    s03_receipt = ARM03_DONE;
    s03_error   = ARM03_E_NONE;
    s03_t0 = 0u;
    s03_generation++;
    if (s03_last_valid) { s03_last_receipt = s03_receipt; s03_last_error = s03_error; }
    Dbg_Printf("[ARM03] %s -> READY\r\n", tag);
}

/* RETURN_CLEAR：保持夹爪 → 升到 clear 并以**实际位置**确认越过避让高度
 * → 升降继续至 top、tele 回缩至 turn_gate（并行推进）→ 两轴实际位置窗达标 → READY。
 * 无绝对位置证据（origin 未标定）⇒ 受理即拒（停在无证据位置绝不动作）。 */
static void arm03_task_return_clear(void)
{
    const Arm03TransferCfg_t *t = &s03_config.transfer[s03_active.target];
    uint32_t now = HAL_GetTick();
    if (!t->valid) { arm03_fail(ARM03_E_CONFIG); return; }
    if (s03_phase != 0u && arm03_primitive_timeout(now, t->timeout_ms)) {
        arm03_fail(ARM03_E_TIMEOUT); return;      /* phase0 的界由证据等待自管（E_BASE）*/

    }
    /* 原语**全程**持续消费控制会话与扫掠许可（不只 PRECHECK/受理入口）。 */
    {
        Arm03Error_t perk = arm03_control_perm(s03_active.source, s03_active.session);
        if (perk != ARM03_E_NONE) { arm03_fail(perk); return; }
    }
    if (!arm03_swept_ok()) { arm03_fail(ARM03_E_ROUTE); return; }

    if (s03_phase == 0u) {
        int32_t pos = 0;
        bool ev_new = s03_fb.generation[1] > s03_prim_gen[1];
        if (!ev_new || !arm03_abs_lift(&pos)) {
            /* 位置证据未到，或仍是**受理前**的旧代次快照（旧位置不得授权）：
             * 有界等待，期间不派发、不猜；超时 ⇒ E_BASE。 */
            if (arm03_primitive_timeout(now, t->timeout_ms)) { arm03_fail(ARM03_E_BASE); }
            return;
        }
        if (!arm03_send_lift_tele(0u, t->lift_clear_pulse)) { arm03_fail(ARM03_E_SEND); return; }
        s03_lift_target = t->lift_clear_pulse;
        s03_active_mask = 0x02u;
        s03_done_mask   = 0u;
        s03_phase = 1u;
        s03_arrive_cnt[1] = 0u; s03_arrive_gen[1] = 0u;
        return;
    }
    if (s03_phase == 1u) {
        /* 只升到 clear：**实际位置**越过避让高度后才许回缩/继续 */
        int32_t pos = 0;
        bool ev = arm03_abs_lift(&pos) && (s03_fb.generation[1] > s03_prim_gen[1]);
        bool passed = ev && arm03_passed_clear(pos, t, s03_config.axis[ARM03_LIFT].tol);
        if (arm03_accum_window(ev, passed, 1u, s03_fb.generation[1])) {
            if (!arm03_swept_ok()) { arm03_fail(ARM03_E_ROUTE); return; }
            s03_done_mask |= 0x02u;
            s03_phase = 2u;
            s03_subphase = 0u;                       /* 先发 lift→top，下拍发 tele→gate */
            s03_arrive_cnt[1] = 0u; s03_arrive_gen[1] = 0u;
            s03_arrive_cnt[2] = 0u; s03_arrive_gen[2] = 0u;
        }
        return;
    }
    if (s03_phase == 2u) {
        /* 过 clear 后：升 top 与缩 gate 并行（一拍一笔 X42，首两拍依次装载） */
        if (s03_subphase == 0u) {
            if (!arm03_send_lift_tele(0u, t->lift_top_pulse)) { arm03_fail(ARM03_E_SEND); return; }
            s03_lift_target = t->lift_top_pulse;
            s03_active_mask |= 0x04u;
            s03_subphase = 1u;
            return;
        }
        if (s03_subphase == 1u) {
            if (!arm03_send_lift_tele(1u, t->tele_turn_gate_pulse)) { arm03_fail(ARM03_E_SEND); return; }
            s03_tele_target = t->tele_turn_gate_pulse;
            s03_subphase = 2u;
            return;
        }
        int32_t pl = 0, pt = 0;
        bool evl = arm03_abs_lift(&pl) && (s03_fb.generation[1] > s03_prim_gen[1]);
        bool evt = arm03_abs_tele(&pt) && (s03_fb.generation[2] > s03_prim_gen[2]);
        bool lift_ok = evl && arm03_in_window(pl, t->lift_top_pulse,
                                              s03_config.axis[ARM03_LIFT].tol);
        bool tele_ok = evt && arm03_in_window(pt, t->tele_turn_gate_pulse,
                                              s03_config.axis[ARM03_TELE].tol);
        bool lift_n = arm03_accum_window(evl, lift_ok, 1u, s03_fb.generation[1]);
        bool tele_n = arm03_accum_window(evt, tele_ok, 2u, s03_fb.generation[2]);
        if (!arm03_swept_ok()) { arm03_fail(ARM03_E_ROUTE); return; }
        if (lift_n) { s03_done_mask |= 0x02u; }
        if (tele_n) { s03_done_mask |= 0x04u; }
        if (lift_n && tele_n) { arm03_primitive_done(0x06u, "RETURN_CLEAR"); }
        return;
    }
}

/* ROTATE_RETRACT：受理门 = **实际位置**证据显示升降已在最高位、
 * tele 已在转向准备位（读的是适配器快照，不是命令缓存——停在错误位置绝不回转/缩臂）；
 * 受理后有向回转 θ→target 与 tele→final 并行；全程扫掠监督；两轴窗达标 → READY。 */
static void arm03_task_rotate_retract(void)
{
    const Arm03TransferCfg_t *t = &s03_config.transfer[s03_active.target];
    uint32_t now = HAL_GetTick();
    if (!t->valid) { arm03_fail(ARM03_E_CONFIG); return; }
    /* 原语全程持续消费控制会话许可（扫掠许可下方已有逐拍监督） */
    {
        Arm03Error_t perk = arm03_control_perm(s03_active.source, s03_active.session);
        if (perk != ARM03_E_NONE) { arm03_fail(perk); return; }
    }
    if (!arm03_swept_ok()) { arm03_fail(ARM03_E_ROUTE); return; }
    if (s03_phase != 0u && arm03_primitive_timeout(now, t->timeout_ms)) {
        arm03_fail(ARM03_E_TIMEOUT); return;      /* phase0 的界由证据等待自管（E_BASE/E_RANGE）*/
    }

    if (s03_phase == 0u) {
        if (!s03_config.limits.valid) { arm03_fail(ARM03_E_CONFIG); return; }
        int32_t pl = 0, pt = 0;
        bool ev_new = (s03_fb.generation[1] > s03_prim_gen[1]) &&
                      (s03_fb.generation[2] > s03_prim_gen[2]);
        if (!ev_new || !arm03_abs_lift(&pl) || !arm03_abs_tele(&pt)) {
            /* 位置证据未到，或仍是受理前旧代次（不得授权回转/缩臂）：
             * 有界等待；超时 ⇒ E_BASE。 */
            if (arm03_primitive_timeout(now, t->timeout_ms)) { arm03_fail(ARM03_E_BASE); }
            return;
        }
        if (!arm03_in_window(pl, t->lift_top_pulse, s03_config.limits.tele_outer_tol_pulse)) {
            arm03_fail(ARM03_E_RANGE); return;      /* 不在最高位 ⇒ 绝不回转 */
        }
        if (!arm03_in_window(pt, t->tele_turn_gate_pulse, s03_config.limits.tele_outer_tol_pulse)) {
            arm03_fail(ARM03_E_RANGE); return;      /* 不在转向准备位 ⇒ 绝不缩臂 */
        }
        /* 有向回转 + tele 继续回缩并行（θ 走 CAN 可同拍；tele 下一拍装载） */
        if (!arm03_send_theta(t->theta_target_cdeg)) { arm03_fail(ARM03_E_SEND); return; }
        s03_theta_target_cdeg = t->theta_target_cdeg;
        s03_active_mask = 0x01u;
        s03_done_mask   = 0u;
        s03_arrive_cnt[0] = 0u; s03_arrive_cnt[2] = 0u;
        s03_arrive_gen[0] = 0u; s03_arrive_gen[2] = 0u;
        s03_phase = 1u;
        s03_subphase = 0u;
        s03_t0 = (now == 0u) ? 1u : now;
        return;
    }
    if (s03_subphase == 0u) {
        if (!arm03_send_lift_tele(1u, t->tele_final_pulse)) { arm03_fail(ARM03_E_SEND); return; }
        s03_tele_target = t->tele_final_pulse;
        s03_active_mask |= 0x04u;
        s03_subphase = 1u;
        return;
    }

    /* θ 到位（应答式：重发同一目标换取反馈帧） */
    (void)arm03_send_theta(s03_theta_target_cdeg);
    float fb = 0.0f;
    bool theta_ok = false;
    if (DM_PollPosDeg(&fb)) {
        s_theta_fb_last = fb;
        s_theta_fb_ms   = now;
        s_theta_fb_ever = true;
        s03_fb.generation[0]++;                     /* θ 自有源：代次推进 */
        int32_t d = (int32_t)lroundf(fb * 100.0f) - s03_theta_target_cdeg;
        if (d < 0) { d = -d; }
        theta_ok = (d <= (int32_t)s03_config.axis[ARM03_THETA].tol);
    }
    bool theta_n = arm03_accum_window(theta_fb_fresh() && (s03_fb.generation[0] > s03_prim_gen[0]),
                                      theta_ok, 0u, s03_fb.generation[0]);
    /* tele 到 final 的实际位置窗 */
    int32_t pt = 0;
    bool evt = arm03_abs_tele(&pt) && (s03_fb.generation[2] > s03_prim_gen[2]);
    bool tele_ok = evt && arm03_in_window(pt, t->tele_final_pulse,
                                          s03_config.axis[ARM03_TELE].tol);
    bool tele_n = arm03_accum_window(evt, tele_ok, 2u, s03_fb.generation[2]);
    /* 整个原语都监督许可（不只比终点） */
    if (!arm03_swept_ok()) { arm03_fail(ARM03_E_ROUTE); return; }

    if (theta_n) { s03_done_mask |= 0x01u; }
    if (tele_n)  { s03_done_mask |= 0x04u; }
    if (theta_n && tele_n) { arm03_primitive_done(0x05u, "ROTATE_RETRACT"); }
}

/* READY 保持期的必要证据监督：反馈丢失/保持失效 ⇒ 进 FAULT_HOLD（不自动恢复）。
 * READY 同样持续消费控制会话与轴反馈活性——不只展开时查一次；
 * 控制会话按**产生当前状态的那条请求**（last_req）的 source/session 复核。 */
static void arm03_ready_supervise(void)
{
    if (s03_state != ARM03_READY) { return; }
    if (s03_stop_pending != 0u) { arm03_fail(ARM03_E_HOLD); return; }
    {
        Arm03Source_t src = s03_last_valid ? s03_last_req.source : ARM03_SCREEN;
        uint16_t sess = s03_last_valid ? s03_last_req.session : 0u;
        Arm03Error_t perk = arm03_control_perm(src, sess);
        if (perk == ARM03_E_NONE) {
            arm03_refresh_feedback();
            if ((s03_fb.valid_mask & 0x07u) != 0x07u) { perk = ARM03_E_FEEDBACK; }
        }
        if (perk != ARM03_E_NONE) { arm03_fail(perk); return; }
    }
    /* θ 反馈一旦过期就撤销 READY 的依据；本版没有可信绝对源，不重新取证即进保持 */
    if (s_theta_fb_ever && !theta_fb_fresh()) { arm03_fail(ARM03_E_FEEDBACK); }
}

/* ---- 03 初始化复位（Arm_Init 调用；重新上电后原基准与启动身份全部失效） ---- */

static void arm03_reset(void)
{
    s03_state   = ARM03_WAIT;
    s03_receipt = ARM03_NONE;
    s03_error   = ARM03_E_NONE;
    s03_generation++;
    memset(&s03_slot, 0, sizeof(s03_slot));
    memset(&s03_active, 0, sizeof(s03_active));
    s03_active_valid = false;
    memset(&s03_last_req, 0, sizeof(s03_last_req));
    s03_last_valid = false;
    s03_last_receipt = ARM03_NONE;
    s03_last_error = ARM03_E_NONE;
    memset(&s03_config, 0, sizeof(s03_config));    /* 配置数值随断电失效（valid 标记全 false） */
    s03_config_valid = false;
    memset(&s03_ops, 0, sizeof(s03_ops));          /* 证据适配须重新绑定 */
    memset(&s03_fb, 0, sizeof(s03_fb));
    memset(s03_axes_gen, 0, sizeof(s03_axes_gen)); /* 已消费代次随复位失效 */
    memset(s03_prim_gen, 0, sizeof(s03_prim_gen)); /* 受理盖章随复位失效 */
    s03_readiness = 0u;
    s03_ready_div = 0u;
    memset(s03_arrive_cnt, 0, sizeof(s03_arrive_cnt));
    memset(s03_arrive_gen, 0, sizeof(s03_arrive_gen));
    s03_active_mask = 0u;
    s03_done_mask = 0u;
    s03_t0 = 0u;
    s03_act_t0 = 0u;
    s03_theta_target_cdeg = 0;
    s03_lift_target = 0;
    s03_tele_target = 0;
    s03_phase = 0u;
    s03_subphase = 0u;
    s03_jog_probe = 0u;
    s03_telehome_token = 0u;
    s03_telehome_abort = false;
    s03_tele_origin_pulse = 0;
    s03_stop_pending = 0u;
    s03_stop_try[0] = 0u;
    s03_stop_try[1] = 0u;
    s03_stop_base_gen[0] = 0u;
    s03_stop_base_gen[1] = 0u;
    s03_stop_sent_mask = 0u;
    s03_stop_rr = 0u;
    s03_theta_hold_try = 0u;
    s03_theta_hold_pend = false;
    s03_cancel_pending = false;
    s03_cancel_latch.pending = 0u;    /* 重新上电后待执行取消作废 */
    s03_dm_ready = false;            /* 重新上电后 DM 使能状态未知 ⇒ 首次 θ 派发重新走使能序列 */
    s03_start_consumed = 0u;
    s03_offer_gen = 0u;
    s03_offer_ms = 0u;
    s03_fault_mask = 0u;
    s03_uptime_ms = HAL_GetTick();
    memset(s03_ev, 0, sizeof(s03_ev));
    s03_rr = 0u;
    s03_epoch_bound = false;      /* 跨复位身份必须重新绑定，不复用旧令牌 */
    s03_epoch = 0u;
    memset(&s03_snap, 0, sizeof(s03_snap));
    s03_snap.state = ARM03_WAIT;
    s03_snap.sampled_ms = s03_uptime_ms;

    /* 默认配置：走 Arm03_SetConfig 同一条校验路径装载，不另开"绕过校验"的通道。
     *   θ：±70000（±700° 电机侧 < PMAX 716°）；tol 100（1°）；speed 3000（30°/s）
     *   升降：0=最高位（停放/审核姿态），hi 132000（行程底比 229mm 标称至少多 1cm，见下）；
     *         正脉冲=向下（CW）
     *   伸缩：窗 [-1200,+3700]p（35.09p/mm）；上电零点是锚，不是物理硬底
     *   夹爪：取 ARM_GRIP_OPEN_US ~ ARM_GRIP_CLOSE_US
     * ⚠ 三类数值**不得混用**：
     *   ① 升降/伸缩的 lo/hi 是"上电停放姿态起的**相对点动范围**"（ZDT 断电清零，
     *      依赖上电纪律），不是物理绝对基准；② X42 单圈读数只证停转（ev 循环内部），
     *      绝不升级为本表脉冲位置（origin 位只可能来自 read_axes 适配器）；
     *   ③ θ 的 lo/hi 是电机侧多圈坐标（达妙绝对编码器），与 ①② 不同源。
     * 数值均为实测值；未经新实测+确认不得改动。 */
    {
        /* observe 位=0 恰在下界，编码器半脉冲抖动（≥11 counts→1p）会被 [0,132000] 判越界并撤锚；
         * 升降下界统一放宽到 -200。顶部物理余量约 24000p，无风险；向内逼近硬限位由
         * Clog_Pro 兜底，START 后碰撞回零可重建零点。 */
#define ARM03_LIFT_LO_PULSE (-200)
        Arm03Config_t cfg = {
            .meta = { .cal_version = 1u, .machine_id = ARM_MACHINE_ID,
                      .cal_tick_ms = 0u },
            .axis = {
                [ARM03_THETA] = { .valid = true, .lo = -70000, .hi = 70000,
                                  .tol = 100u, .speed = 3000u, .acc = 0u,
                                  .feedback_max_age_ms = 300u, .timeout_ms = 20000u },
                /* 物理行程底比 229mm 标称至少多 1cm；上限放宽至 132000（放/取料接触面低于旧窗底）。 */
                [ARM03_LIFT]  = { .valid = true, .lo = ARM03_LIFT_LO_PULSE, .hi = 132000,
                                  .tol = ARM_LIFT_TOL_PULSE, .speed = ARM_LIFT_SPEED_RPM, .acc = ARM_LIFT_ACC,
                                  .feedback_max_age_ms = 300u, .timeout_ms = 10000u },
                /* 伸缩窗=[-1200,+3700]p(35.09p/mm)。
                 * lo=-1200p(34.2mm):35mm 向内硬约束留 0.8mm 量化/皮带裕度;
                 * hi=+3700p(106.6mm):实测外止点 3,768p(107mm)留 ~2% 裕。
                 * 寻底退役(上电零点=锚;撞底寻底在该窗内不可执行);向内点动保留供放置
                 * 回退(审核姿态超托盘中心需回退再下降——ArmWork profile 标定项)。
                 * 窗=软件限幅,不是物理限位声明。 */
                [ARM03_TELE]  = { .valid = true, .lo = -1200, .hi = 3700,
                                  .tol = ARM_TELE_TOL_PULSE, .speed = ARM_TELE_SPEED_RPM, .acc = 5u,
                                  .feedback_max_age_ms = 300u, .timeout_ms = 5000u },
            },
            .jog = {
                [ARM03_THETA] = { .valid = true, .max_abs_delta = 36200u,
                                  .timeout_ms = 20000u },
                /* 36200：机械180°=36000cdeg，加上电帧/读数±5cdeg余量（上电帧端点，源→目的 θ 差 36001）。 */
                /* 转运链按比赛流程一次性到位，步长上限放开到全行程，
                 * 超时按全行程最长时间配套放宽。 */
                [ARM03_LIFT]  = { .valid = true, .max_abs_delta = 121600u,
                                  .timeout_ms = 30000u },
                [ARM03_TELE]  = { .valid = true, .max_abs_delta = 4900u,
                                  .timeout_ms = 15000u },
                [ARM03_GRIP]  = { .valid = true, .max_abs_delta = 500u,
                                  .timeout_ms = 3000u,
                                  .grip_lo_us = ARM_GRIP_OPEN_US, .grip_hi_us = ARM_GRIP_CLOSE_US },
            },
            /* native 观测角和 lift 顶位直接复用实测值。900 全开、1800 闭合。
             * START 准备采用已观察可用的中间开度 1200，避免全开干涉车载筒；
             * 抓取 1375/绿色 1390 仍由 ArmWork 沿既有候选执行。
             * 上电 WAIT 不输出 PWM，显式 START 过 PRECHECK 后只输出一次准备开度。
             * lift_hold=升降顶位 0/tol320 保持（往返回顶残差 +5p）。tele_outer_pulse 取 2400
             * （θ=-18009、升降顶 0、伸缩 2400p 时目视距外止点约 2mm），
             * 不采用换算值 2300/2647，也不把软件界 3700 当工作位。 */
            .startup = { .valid = true, .theta_observe_cdeg = -18411,
                         .lift_top_pulse = 0, .lift_top_tol_pulse = 320u,
                         .tele_outer_pulse = 2400,
                         .grip_boot_policy_valid = true,
                         .lift_hold_valid = true,
                         .timeout_ms = 20000u, .grip_open_us = ARM_GRIP_SLOT_OPEN_US },
            .transfer = { [0 ... 2] = { .valid = false } },
            .limits.valid = false,
        };
        (void)Arm03_SetConfig(&cfg);
    }
}

/* ---- 每拍推进：停止事务优先，其次取证与当前动作，最后受理新请求 ---- */


static void arm03_poll(void)
{
    uint32_t now = HAL_GetTick();
    s03_uptime_ms = now;
    s03_bus_used = false;                 /* 本拍 X42 事务预算 */


    if (s03_telehome_abort) {
        s03_telehome_abort = false;
        arm03_fail(ARM03_E_CANCELED); /* 撤待取/在途请求，复用停止保持，不自动恢复。 */
    }

    /* 1) 停止/保持事务优先（故障态也服务） */
    arm03_stop_step();

    /* 1.5) 取消闩锁服务（唯一动作所有者取走 Submit 写入的取消）。
     * 取消优先于当前动作与普通槽：撤销目标/槽，请求停车进 FAULT_HOLD；
     * 停稳确认由 stop_step 收尾回 DONE。重复取消（停车已在途）不重置重试。 */
    if (s03_cancel_latch.pending != 0u) {
        Arm03Request_t creq;
        ARM03_CS_ENTER();
        creq = s03_cancel_latch.req;
        s03_cancel_latch.pending = 0u;
        ARM03_CS_LEAVE();

        s03_last_valid = true;
        s03_last_req = creq;
        /* θ 保持未确证同样算忙（不得借取消路径把保持未决洗成空闲） */
        const bool busy = s03_active_valid || s03_slot.occupied ||
                          (s03_stop_pending != 0u) || s03_theta_hold_pend ||
                          (s03_state != ARM03_WAIT);
        if (!busy) {
            /* 竞态收尾：闩锁到达时一切已结束 ⇒ 无事可停，直接 DONE */
            s03_receipt = ARM03_DONE;
            s03_error   = ARM03_E_CANCELED;
            s03_generation++;
            s03_last_receipt = s03_receipt;
            s03_last_error   = s03_error;
        } else if (!s03_cancel_pending) {          /* 停车未在途才起事务；重复取消不重置 */
            s03_active_valid = false;
            s03_slot.occupied = false;
            s03_phase = 0u;
            s03_t0 = 0u;
            s03_act_t0 = 0u;
            s03_active_mask = 0u;
            s03_cancel_pending = true;
            s03_state   = ARM03_FAULT_HOLD;
            s03_receipt = ARM03_ACCEPTED;
            s03_error   = ARM03_E_CANCELED;
            s03_generation++;
            arm03_request_stop();                  /* ← 总线帧只在此（X42Task）发 */
            s03_last_receipt = s03_receipt;
            s03_last_error   = s03_error;
        }
    }


    /* 2) 推进当前动作（受理新请求在下面；动作内部只读缓存证据，
     *    DM(CAN) 轮询不受 X42 单笔预算约束） */
    if (s03_active_valid
    ) {
        switch (s03_active.op) {
        case ARM03_JOG:             arm03_task_diag();           break;
        case ARM03_START:           arm03_task_startup();        break;
        case ARM03_RETURN_CLEAR:    arm03_task_return_clear();   break;
        case ARM03_ROTATE_RETRACT:  arm03_task_rotate_retract(); break;
        default: break;
        }
    }
    arm03_ready_supervise();

    /* 3) 受理新请求：每拍最多取一条（先来先服务；槽不可覆盖）。
     *    停止/保持未决时不取。取走（复制+清槽）加短临界区，
     *    与 Submit 的发布互斥。 */
    if (!s03_active_valid && s03_slot.occupied && s03_stop_pending == 0u &&
        !s03_theta_hold_pend && s03_state != ARM03_FAULT_HOLD) {
        ARM03_CS_ENTER();
        s03_active = s03_slot.req;
        s03_slot.occupied = false;
        ARM03_CS_LEAVE();
        s03_active_valid = true;
        s03_phase = 0u;
        s03_subphase = 0u;        /* 并行装载分步随新请求重置 */
        s03_prim_gen[0] = s03_fb.generation[0];   /* 受理时代次盖章 */
        s03_prim_gen[1] = s03_fb.generation[1];
        s03_prim_gen[2] = s03_fb.generation[2];
        s03_active_mask = 0u;                     /* 新请求从干净掩码起步 */
        s03_done_mask   = 0u;
        s03_jog_probe = 0u;       /* 探测计数随新请求重置（每请求独立有界） */
        s03_t0 = 0u;
        s03_act_t0 = now;
        s03_last_valid = true;
        s03_last_req = s03_active;
        s03_last_receipt = s03_receipt;
        s03_last_error = s03_error;
        /* 状态机入口：START 进 PRECHECK（JOG 在 DIAG_MOVE、原语在 TRANSFER） */
        if (s03_active.op == ARM03_START)        { s03_state = ARM03_PRECHECK; }
        else if (s03_active.op == ARM03_JOG)     { s03_state = ARM03_DIAG_MOVE; }
        else if (s03_active.op == ARM03_RETURN_CLEAR ||
                 s03_active.op == ARM03_ROTATE_RETRACT) { s03_state = ARM03_TRANSFER; }
    }

    /* 4) 取证：本拍还剩 X42 预算时推进一笔（两轴轮转，转速/位置分步） */
    if (!s03_bus_used) {
        (void)arm03_ev_step(s03_rr);
        if (s03_ev[s03_rr].step == 0u) { s03_rr ^= 1u; }   /* 本轴本轮收尾 ⇒ 换轴 */
    }

    /* 5) WAIT 也周期评估就绪（不要求先点击才知道未就绪原因） */
    if ((++s03_ready_div % ARM03_READY_EVAL_EVERY) == 0u) {
        s03_readiness = arm03_eval_readiness();
    }

    /* 6) 发布快照（GetSnapshot 只做只读拷贝，不再计算/轮询硬件） */
    s03_snap.state          = s03_state;
    s03_snap.receipt        = s03_receipt;
    s03_snap.error          = s03_error;
    s03_snap.generation     = s03_generation;
    s03_snap.readiness_mask = s03_readiness;
    s03_snap.active_mask    = s03_active_mask;
    s03_snap.done_mask      = s03_done_mask;
    s03_snap.start_consumed = s03_start_consumed;
    s03_snap.stop_pending   = s03_stop_pending;
    s03_snap.theta_hold_pending = (uint8_t)(s03_theta_hold_pend ? 1u : 0u);
    {
        Arm03Request_t none;
        memset(&none, 0, sizeof(none));
        s03_snap.request = s03_active_valid ? s03_active
                         : (s03_slot.occupied ? s03_slot.req
                         : (s03_last_valid ? s03_last_req : none));  /* 完成身份保留 */
    }
    s03_snap.feedback       = s03_fb;
    s03_snap.sampled_ms     = now;
    s03_fault_mask = (uint32_t)((s03_theta_hold_pend ? 0x02u : 0u) | (s03_fault_mask & 0x01u));

    /* 7) offer 代次：状态变更即递增；平时 200ms 周期递增。
     * 它只走 s03_offer_gen，不进 Arm03Snapshot_t（冻结结构不多加字段）。 */
    if ((now - s03_offer_ms) >= ARM03_OFFER_PERIOD_MS || s03_snap.generation != s03_generation) {
        s03_offer_ms = now;
        s03_offer_gen++;
    }
}
