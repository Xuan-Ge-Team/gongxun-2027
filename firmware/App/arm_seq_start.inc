/* ------------------------------------------------------------------
 * 启动入口：启动一次取放、码垛、回槽
 * Arm_BenchSeqStart* 系列和批内衔接。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* 启动伸缩回零停远（sq=D）：上电/启动做一次内侧碰撞回零保住标定零点，
 * 随后外伸到最远工作位 rot_tele 停着——夹爪远离车体，全开也不碰。θ/升降保持当前不动。
 * 比赛 START 展开段同口径（伸缩到最外展开位）。回零复用 HOME 段。 */
bool Arm_BenchSeqStartupHome(void)
{
    if (Arm_BenchSeqBusy()) { return false; }
    DmFeedbackSnapshot_t fb;
    int64_t lc = 0, tc = 0;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid || !fb.generation ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(fb.theta_deg) ||
        !arm_seq_lift_raw(&lc) || !arm_seq_tele_read(&tc)) {
        Dbg_Printf("[SEQ] startup home: pose unavailable\r\n");
        return false;
    }
    if (!arm_fl_theta_stopped_ready(&fb)) { return false; }
    memset(&s_seq, 0, sizeof(s_seq));
    s_seq.frame_base = DM_PositionFrameTurns() * 36000;
    s_seq.th   = (int32_t)lroundf(fb.theta_deg * 100.0f);   /* 保持当前θ（裸cdeg，帧偏移相消） */
    s_seq.lift = arm_seq_counts_to_pulse(lc);               /* 保持当前升降 */
    s_seq.tele = arm_seq_counts_to_pulse(tc) - s03_tele_origin_pulse;
    s_seq.startup_home = 1u;
    (void)X42_Enable(ARM_ADDR_LIFT, 1u);
    (void)MotorBus_WaitIdle();
    osDelay(10);
    (void)X42_Enable(ARM_ADDR_TELE, 1u);
    (void)MotorBus_WaitIdle();
    osDelay(10);
    arm_fl_x42_invalidate(2u);
    arm_seq_enter(ARM_SEQ_HOME);
    arm_seq_grip_us(s_seq_slot_open_us);   /* 回零缩回前爪收观察位，防宽爪扫车体 */
    Dbg_Printf("[SEQ] startup tele home + park out\r\n");
    return true;
}

/* 后半段专用入口：从"工作区取料"开始——
 * REOBSERVE → RESERVO(视觉对料) → REDESCEND → REGRAB → RELIFT
 * → RETURN → HOME_APPROACH(顶位回缩) → HOME_PLACE → HOME_RELEASE → HOME_CLEAR → DONE。
 * 前提前提：料在纸环工作区内、臂当前不在半空中被别的相位占用。 */
bool Arm_BenchSeqStartWorkPick(void)
{
    if (Arm_BenchSeqBusy()) { return false; }
    s_place_only_mode = 0u;
    s_item_place_ended = 0u;
    s_place_released_latch = 0u;
    DmFeedbackSnapshot_t fb;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid || !fb.generation ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(fb.theta_deg)) {
        Dbg_Printf("[SEQ] work-pick theta feedback unavailable\r\n");
        return false;
    }
    if (!arm_fl_theta_stopped_ready(&fb)) { return false; }
    memset(&s_seq, 0, sizeof(s_seq));
    s_seq.return_offset_th = s_seq_return_offset_th;
    /* frame_base=当前绑定帧圈数×36000，与 theta_from_raw 的 -T*36000
     * 相消，dst_th/src_th 落到规范角（与已帧移的反馈同基准）。置0会双重帧移致回转算错
     * 。回转由 workpick_swing_target 按车头弧+已在位判定。 */
    s_seq.frame_base = DM_PositionFrameTurns() * 36000;
    /* 工作区独立 wtrim 与槽侧 trim 解耦（不再把槽侧 trim 叠到环侧） */
    s_seq.dst_th   = s_seq.frame_base + arm_seq_theta_from_raw(arm_seq_dst_raw());
    s_seq.dst_tele = s_seq_rot_tele;
    s_seq.src_th   = s_seq.frame_base + arm_seq_theta_from_raw(arm_seq_src_raw()) + s_seq_trim_th;
    s_seq.home_th  = s_seq.src_th;
    s_seq.src_tele = ARM_SEQ_SRC_TELE;
    s_seq.th   = s_seq.dst_th;
    s_seq.tele = s_seq.dst_tele;
    s_seq.lift = s_seq_ring_observe_lift;   /* sq=2 环侧起步=环观察高度 */
    Dbg_Printf("[SEQ] start work-pick frame=%ld base=%ld\r\n",
               (long)DM_PositionFrameTurns(), (long)s_seq.frame_base);
    (void)X42_Enable(ARM_ADDR_LIFT, 1u);
    (void)MotorBus_WaitIdle();
    osDelay(10);
    (void)X42_Enable(ARM_ADDR_TELE, 1u);
    (void)MotorBus_WaitIdle();
    osDelay(10);
    arm_fl_x42_invalidate(2u);
    if (!Servo_IsEnabled()) { (void)Servo_EnableUs(s_seq_slot_open_us); }
    else                   { Servo_SetUs(s_seq_slot_open_us); }
    /* 不先回零时 tele=src_tele 落在上电帧里、物理仍在车外；
     * 必须先做 #6 Senless 回零，把零点建立在内侧硬限位。 */
    s_seq.home_then_pick = 1u;
    /* XAUT 原则：已回过零且臂已在工作侧(+18426)与安全高度附近，直接进 PRE_APPROACH，
     * 跳过零位移的 WORK_PICK_SWING 升降释能/重使能循环 */
    {
        const int32_t fb_cdeg  = (int32_t)lroundf(fb.theta_deg * 100.0f);
        const int32_t dst_goal = arm_seq_front_swing_to(s_seq.dst_th);
        int64_t lc_now = 0;
        if (s_fl_tele_homed &&
            labs(fb_cdeg - dst_goal) <= 800 &&
            arm_seq_lift_raw(&lc_now) &&
            arm_seq_counts_to_pulse(lc_now) <= s_seq_swing_lift + 1500) {
            s_seq.th = dst_goal;
            arm_seq_enter(ARM_SEQ_PRE_APPROACH);
        } else {
            arm_seq_enter(s_fl_tele_homed ? ARM_SEQ_WORK_PICK_SWING : ARM_SEQ_HOME);
        }
    }
    return true;
}

/* 批量三色取回（sq=V<色序>）：环1→槽1…环N→槽N 连续取回，
 * 色序来自任务（colors[i]=环i+1内实际料色，1红2黄4绿），逐件传 s_seq_tt_color。
 * 取回完一件 HOME_CLEAR 同拍接下一件（复用帧锚，不重锚）。 */
bool Arm_BenchSeqStartRetrieveBatch(uint8_t n, const uint8_t *colors)
{
    if (n < 1u || n > 3u || Arm_BenchSeqBusy()) { return false; }
    s_retrieve_batch_total = n;
    s_retrieve_batch_cur = 0u;
    for (uint8_t i = 0u; i < n; ++i) { s_retrieve_colors[i] = colors[i]; }
    s_seq_source_slot = 1u;
    s_seq_target_ring = 1u;
    s_seq_tt_color = colors[0];
    s_item_overlap_next_mm = arm_seq_retrieve_overlap_mm();   /* 首件回转并行走向环2 */
    if (!Arm_BenchSeqStartWorkPick()) {
        s_retrieve_batch_total = 0u;
        return false;
    }
    Dbg_Printf("[SEQ] retrieve batch %u colors\r\n", (unsigned)n);
    return true;
}

bool Arm_BenchSeqReturnHome(void)
{
    if (Arm_BenchSeqBusy()) { return false; }
    DmFeedbackSnapshot_t fb;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid || !fb.generation ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(fb.theta_deg)) { return false; }
    /* 不依赖本轮 RAM 记账（复位/中止后已丢）：以当前实际 θ 作为回程起点，
     * 槽位用固定名义角+现场 trim；RETURN 会按 src-dst 选反向弧。 */
    memset(&s_seq, 0, sizeof(s_seq));
    s_seq.return_offset_th = s_seq_return_offset_th;
    /* sq=r 物理在环侧起步：已确认且在正工作半圆(>=0)直接取 turns×36000，否则按 DST 锚定。 */
    const int32_t fb_cdeg = (int32_t)lroundf(fb.theta_deg * 100.0f);
    s_seq.frame_base = (DM_PositionFrameConfirmed() && fb_cdeg >= 0)
        ? (DM_PositionFrameTurns() * THETA_ANCHOR_PERIOD_CDEG)
        : arm_seq_frame_anchor(fb_cdeg, ARM_SEQ_DST_RAW_TH);
    s_seq.src_th   = s_seq.frame_base + arm_seq_theta_from_raw(arm_seq_src_raw()) + s_seq_trim_th;
    s_seq.home_th  = s_seq.src_th;
    s_seq.src_tele = ARM_SEQ_SRC_TELE;
    s_seq.dst_th   = (int32_t)lroundf(fb.theta_deg * 100.0f);
    s_seq.dst_tele = ARM_SEQ_DST_TELE;
    s_seq.th       = s_seq.src_th;
    s_seq.tele     = s_seq_rot_tele;
    s_seq.lift     = s_seq_swing_lift;
    arm_seq_enter(ARM_SEQ_RETURN);
    return s_seq.phase == ARM_SEQ_RETURN;
}

bool Arm_BenchSeqIsHolding(void)
{
    return s_seq.tt_holding != 0u;
}

bool Arm_BenchSeqIsPostRelease(void)
{
    return s_seq.phase == ARM_SEQ_HOME_RELEASE ||
           s_seq.phase == ARM_SEQ_HOME_CLEAR ||
           s_seq.phase == ARM_SEQ_RELEASE ||
           s_seq.phase == ARM_SEQ_CLEAR ||
           s_seq.phase == ARM_SEQ_DONE;
}

void Arm_SeqForceClearHolding(void)
{
    s_seq.tt_holding = 0u;
}

bool Arm_FieldRecoverToSlot(uint8_t slot)
{
    static float s_fl_rec_th = 0.0f;
    static uint32_t s_fl_rec_gen = 0u;
    if (Arm_BenchSeqBusy()) { s_fl_rec_gen = 0u; return false; }
    DmFeedbackSnapshot_t fb;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid || !fb.generation ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(fb.theta_deg)) {
        return false;
    }
    /* 若上一次中止发生在 θ 回转途中，先发原地保持并等连续两帧反馈停转再重新使能 #5 升降，
       严守倒置丝杆不带载硬掰红线 */
    if (s_fl_rec_gen == 0u || s_fl_rec_gen == fb.generation ||
        fabsf(fb.theta_deg - s_fl_rec_th) > 0.5f) {
        s_fl_rec_gen = fb.generation;
        s_fl_rec_th = fb.theta_deg;
        (void)arm03_send_theta((int32_t)lroundf(fb.theta_deg * 100.0f));
        (void)DM_RequestFeedback();
        return false;
    }
    s_fl_rec_gen = 0u;
    s_fl_need_theta_stop = 0u;
    s_fl_stop_gen        = 0u;
    if (slot < 1u || slot > 3u) { slot = 2u; }
    /* 退出 place_only_mode，确保 RETURN 不中途开爪且 HOME_APPROACH 真正落槽释放 */
    s_place_only_mode = false;
    s_seq_source_slot = slot;
    /* 恢复 #5/#6 使能（防回转中途被中止时升降仍处于失能态），严守先升后转互锁 */
    (void)X42_Enable(ARM_ADDR_LIFT, 1u);
    (void)MotorBus_WaitIdle();
    osDelay(10);
    (void)X42_Enable(ARM_ADDR_TELE, 1u);
    (void)MotorBus_WaitIdle();
    osDelay(10);
    arm_fl_x42_invalidate(2u);

    memset(&s_seq, 0, sizeof(s_seq));
    s_seq.tt_holding       = 1u;
    s_seq.return_offset_th = s_seq_return_offset_th;
    const int32_t fb_cdeg  = (int32_t)lroundf(fb.theta_deg * 100.0f);
    s_seq.frame_base = (DM_PositionFrameConfirmed() && fb_cdeg >= 0)
        ? (DM_PositionFrameTurns() * THETA_ANCHOR_PERIOD_CDEG)
        : arm_seq_frame_anchor(fb_cdeg, arm_seq_dst_raw());
    s_seq.src_th   = s_seq.frame_base + arm_seq_theta_from_raw(arm_seq_src_raw()) + s_seq_trim_th;
    s_seq.home_th  = s_seq.src_th;
    s_seq.src_tele = ARM_SEQ_SRC_TELE;
    s_seq.dst_th   = fb_cdeg;
    s_seq.dst_tele = ARM_SEQ_DST_TELE;
    s_seq.th       = s_seq.src_th;
    s_seq.tele     = s_seq_rot_tele;
    s_seq.lift     = s_seq_swing_lift;

    /* 已在目标槽正上方（±3° 内）直接升离并落槽松爪，避免槽内盲外伸磕壁；否则先 RELIFT 再 RETURN */
    if (labs(fb_cdeg - (s_seq.home_th + s_seq.return_offset_th)) <= 600) {
        s_seq.th = fb_cdeg;
        arm_seq_enter(ARM_SEQ_HOME_APPROACH);
    } else {
        arm_seq_enter(ARM_SEQ_RELIFT);
    }
    return s_seq.phase != ARM_SEQ_IDLE;
}

/* sq=w 环侧起步：臂已被人工放到环侧观察位（升降≈24000 且停稳、
 * 伸缩任意、θ 任意）。跳过全部回转，直接 PRE_SERVO 对中 → REF_253，参考到手后
 * 停在观察位等 sq=v。θ 一律用当前实际反馈，不引用槽/环固定角——圈帧别名免疫；
 * 相机/线缆不经受回转扰动。 */
bool Arm_BenchSeqStartWorkObserve(void)
{
    if (Arm_BenchSeqBusy()) { return false; }
    DmFeedbackSnapshot_t fb;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid || !fb.generation ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(fb.theta_deg)) { return false; }
    /* 本入口不移动升降：必须已在观察高度并停稳，否则 NAK 让操作者先摆好。 */
    if (!arm_seq_lift_reached(s_seq_ring_observe_lift, ARM_SEQ_TOP_TOL_P) ||
        !arm_seq_lift_stopped()) { return false; }
    memset(&s_seq, 0, sizeof(s_seq));
    /* sq=w 环侧起步：已确认且在正工作半圆(>=0)直接取 turns×36000，否则按 DST 锚定。 */
    const int32_t fb_cdeg = (int32_t)lroundf(fb.theta_deg * 100.0f);
    s_seq.frame_base = (DM_PositionFrameConfirmed() && fb_cdeg >= 0)
        ? (DM_PositionFrameTurns() * THETA_ANCHOR_PERIOD_CDEG)
        : arm_seq_frame_anchor(fb_cdeg, ARM_SEQ_DST_RAW_TH);
    s_seq.th   = (int32_t)lroundf(fb.theta_deg * 100.0f);
    s_seq.tele = ARM_SEQ_DST_TELE;
    s_seq.lift = s_seq_ring_observe_lift;   /* sq=w 环侧观察高度 */
    s_seq.src_th   = s_seq.frame_base + arm_seq_theta_from_raw(arm_seq_src_raw());
    s_seq.home_th  = s_seq.src_th + s_seq_trim_th;
    s_seq.src_tele = ARM_SEQ_SRC_TELE;
    s_seq.ring_start = 1u;
    Dbg_Printf("[SEQ] ring-start armed (th=%ld, frame=%ld)\r\n",
               (long)s_seq.th, (long)DM_PositionFrameTurns());
    /* 底盘增益已注入（sq=A）⇒ 塔吊冻结、整车对环（对环靠底盘不动塔吊）；
     * 缺测（全零）保持旧 PRE_SERVO 臂侧对中。 */
    arm_seq_enter(arm_seq_chassis_cfg_valid() ? ARM_SEQ_CHASSIS_ALIGN
                                              : ARM_SEQ_PRE_SERVO);
    return s_seq.phase == ARM_SEQ_PRE_SERVO || s_seq.phase == ARM_SEQ_CHASSIS_ALIGN;
}

bool Arm_BenchSeqStartPlaceSample(void){
    if (s_seq.phase != ARM_SEQ_IDLE || !s_seq.ref253_valid ||
        s03_state != ARM03_WAIT || s03_active_valid || s03_slot.occupied || armwork_busy() ||
        s_seq.lift != s_seq_ring_observe_lift ||
        !arm_seq_lift_reached(s_seq_ring_observe_lift, ARM_SEQ_TOP_TOL_P) ||
        !arm_seq_lift_stopped()) { return false; }
    arm_seq_enter(ARM_SEQ_PLACE_SAMPLE);
    return true;
}

bool Arm_BenchSeqPlaceSampleActive(void)
{
    return arm_seq_place_sample_active();
}

/* sq=J 物料采样 jog 武装（槽侧 M 采样工具）：仅 IDLE/DONE 可武装；
 * 放行 BENCH θ/tele JOG（arm03 门同 place_sample 例外），不切视觉模式、不发视觉请求、
 * 不推进相位。sq=0 清除；在途 jog 未了时 Abort 等待（同采样保护）。 */
bool Arm_BenchSeqMatSampleArm(void)
{
    if (Arm_BenchSeqBusy()) { return false; }
    s_seq_mat_sample_jog = 1u;
    Dbg_Printf("[SEQ] mat sample jog armed\r\n");
    return true;
}

bool Arm_BenchSeqSamplePose(int32_t *theta_cdeg, int32_t *lift_p, int32_t *tele_p)
{
    DmFeedbackSnapshot_t theta;
    int64_t lift_count = 0, tele_count = 0;
    if (!theta_cdeg || !lift_p || !tele_p || !arm_seq_place_sample_active() ||
        !arm_seq_lift_raw(&lift_count) || !arm_seq_tele_read(&tele_count) ||
        !DM_GetFeedbackSnapshot(&theta) || !theta.valid || !theta.generation ||
        (uint32_t)(HAL_GetTick() - theta.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(theta.theta_deg)) { return false; }
    *theta_cdeg = (int32_t)lroundf(theta.theta_deg * 100.0f);
    *lift_p = arm_seq_counts_to_pulse(lift_count);
    *tele_p = arm_seq_counts_to_pulse(tele_count) - s03_tele_origin_pulse;
    return true;
}

/* 只读原始位姿（槽侧物料采样工具）：与 SamplePose 同反馈源/
 * 同坐标系，去掉 sq=v 在册门——物料采样在 mat 模式跑，不能为读位姿强切 ring。
 * 纯查询：不发帧、不改相位、不动轴。反馈无效/过期仍 fail-closed 返 false。 */
bool Arm_BenchSeqRawPose(int32_t *theta_cdeg, int32_t *lift_p, int32_t *tele_p)
{
    DmFeedbackSnapshot_t theta;
    int64_t lift_count = 0, tele_count = 0;
    if (!theta_cdeg || !lift_p || !tele_p ||
        !arm_seq_lift_raw(&lift_count) || !arm_seq_tele_read(&tele_count) ||
        !DM_GetFeedbackSnapshot(&theta) || !theta.valid || !theta.generation ||
        (uint32_t)(HAL_GetTick() - theta.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(theta.theta_deg)) { return false; }
    *theta_cdeg = (int32_t)lroundf(theta.theta_deg * 100.0f);
    *lift_p = arm_seq_counts_to_pulse(lift_count);
    *tele_p = arm_seq_counts_to_pulse(tele_count) - s03_tele_origin_pulse;
    return true;
}

/* SamplePose 的失败卡点位域（[POSE] wait why= 消费）。与 SamplePose 同前提、只读，
 * 不发任何总线帧；相位机内部卡点返回 0。 */

unsigned Arm_BenchSeqSamplePoseWhy(void)
{
    unsigned why = 0u;
    DmFeedbackSnapshot_t theta;
    int64_t lift_count = 0, tele_count = 0;
    if (!arm_seq_lift_raw(&lift_count)) { why |= 1u; }
    if (!arm_seq_tele_read(&tele_count)) { why |= 2u; }
    if (!DM_GetFeedbackSnapshot(&theta) || !theta.valid || !theta.generation) { why |= 4u; }
    else if ((uint32_t)(HAL_GetTick() - theta.sampled_ms) > ARM_FB_FRESH_MS) { why |= 8u; }
    return why;
}

bool Arm_BenchSeqGetTiming(Arm_BenchSeqTiming_t *out)
{
    if (!out || s_seq.t_release_done_ms == 0u || s_seq.t_align_done_ms == 0u) { return false; }
    out->chassis_still_ms = s_seq.t_chassis_still_ms;
    out->align_done_ms = s_seq.t_align_done_ms;
    out->pick_done_ms = s_seq.t_pick_done_ms;
    out->swing_done_ms = s_seq.t_swing_done_ms;
    out->obs254_ms = s_seq.t_obs254_ms;
    out->place_contact_ms = s_seq.t_place_contact_ms;
    out->release_done_ms = s_seq.t_release_done_ms;
    return true;
}

bool Arm_BenchSeqStart(void)
{
    if (Arm_BenchSeqBusy()) { return false; }
    /* 持料保护：若上一拍持料中途被中止，绝不在半空盲目开爪(1150us)扔料或回零回收 */
    if (s_seq.tt_holding) {
        Dbg_Printf("[SEQ] reject start while holding\r\n");
        return false;
    }
    if (s_place_only_mode && !arm_seq_chassis_cfg_valid()) {
        Dbg_Printf("[SEQ] place requires chassis ring alignment (sq=A)\r\n");
        return false;  /* 放置链只能底盘对环，不回落到塔吊视觉伺服。 */
    }
    DmFeedbackSnapshot_t fb;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid || !fb.generation ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(fb.theta_deg)) {
        Dbg_Printf("[SEQ] start theta feedback unavailable\r\n");
        return false;
    }
    const bool theta_was_aborted = (s_fl_need_theta_stop != 0u);
    if (!arm_fl_theta_stopped_ready(&fb)) { return false; }
    if (!DM_PositionInRange((float)arm_seq_dst_raw() * 0.01f)) {
        Dbg_Printf("[SEQ] start theta out of range\r\n");
        return false;
    }
    memset(&s_seq, 0, sizeof(s_seq));
    s_seq.return_offset_th = s_seq_return_offset_th;
    const int32_t fb_cdeg = (int32_t)lroundf(fb.theta_deg * 100.0f);
    s_seq.frame_base = (DM_PositionFrameConfirmed() &&
                        fb_cdeg >= ARM_THETA_CANON_MIN_CDEG &&
                        fb_cdeg <= ARM_THETA_CANON_MAX_CDEG)
        ? (DM_PositionFrameTurns() * THETA_ANCHOR_PERIOD_CDEG)
        : arm_seq_frame_anchor(fb_cdeg, arm_seq_src_raw());
    s_seq.home_th = s_seq.frame_base + arm_seq_theta_from_raw(arm_seq_src_raw()) + s_seq_trim_th;
    s_seq.th   = s_seq.frame_base + arm_seq_theta_from_raw(arm_seq_src_raw());
    Dbg_Printf("[SEQ] src slot=%u raw=%ld home=%ld trim=%ld\r\n",
               (unsigned)s_seq_source_slot, (long)arm_seq_src_raw(),
               (long)s_seq.home_th, (long)s_seq_trim_th);
    s_seq.tele = ARM_SEQ_SRC_TELE;
    s_seq.lift = ARM_SEQ_LIFT_OBSERVE;   /* 槽侧起步=固定观察位24000（槽侧M域） */
    Dbg_Printf("[SEQ] start frame=%ld base=%ld\r\n",
               (long)DM_PositionFrameTurns(), (long)s_seq.frame_base);
    /* 起始在槽2上方：接近开度 1200，900 全开会磕邻位物料。 */
    if (!Servo_IsEnabled()) { (void)Servo_EnableUs(s_seq_slot_open_us); }
    else                   { Servo_SetUs(s_seq_slot_open_us); }
    if (s_fl_tele_homed) {
        /* XAUT 原则：step0 已建立伸缩零点，赛中跳过重复撞限位回零；
           若行车途中已完成预摆且已在回转安全高度，直接进 PRE_APPROACH 省掉多余 PRE_SWING 升降释放（~4.5s） */
        (void)X42_Enable(ARM_ADDR_LIFT, 1u);
        (void)MotorBus_WaitIdle();
        osDelay(10);
        (void)X42_Enable(ARM_ADDR_TELE, 1u);
        (void)MotorBus_WaitIdle();
        osDelay(10);
        arm_fl_x42_invalidate(2u);
        const int32_t dst_goal = arm_seq_front_swing_to(
            s_seq.frame_base + arm_seq_theta_from_raw(arm_seq_dst_raw()));
        int64_t lc_now = 0;
        if (!theta_was_aborted && s_place_only_mode &&
            labs(fb_cdeg - dst_goal) <= 800 &&
            arm_seq_lift_raw(&lc_now) &&
            arm_seq_counts_to_pulse(lc_now) <= s_seq_swing_lift + 1500) {
            s_seq.th = dst_goal;
            arm_seq_enter(ARM_SEQ_PRE_APPROACH);
        } else {
            arm_seq_enter(ARM_SEQ_PRE_SWING);
        }
    } else {
        arm_seq_enter(ARM_SEQ_HOME);
    }
    return true;
}

/* 码垛放置即停标志：1=车槽取料→环台对环精放→料留环里→空爪回车槽，
 * 不从环里取回（sq=3）；0=常规放置+取回（sq=1）。下次 sq=3 取料叠放，
 * 层2接触 sq=d 抬一个料高（80mm=42640p）。须在 Arm_BenchSeqStart 前设置。 */
void Arm_BenchSeqSetPlaceOnly(uint8_t mode)
{
    s_place_only_mode = mode ? 1u : 0u;
}

/* 单色连续整流程码垛（sq=3<n>）：n层自动衔接，层1接触=当前sq=d，
 * 每叠一层接触抬 s_stack_height_p（料高80mm）。放完层i空爪回车槽同拍取料叠层i+1。 */
bool Arm_BenchSeqStartStack(uint8_t layers)
{
    if (layers == 0u || Arm_BenchSeqBusy()) { return false; }
    s_stack_total = layers;
    s_stack_cur = 0u;
    s_stack_base_contact = s_seq_work_contact;
    s_place_only_mode = 1u;
    if (!Arm_BenchSeqStart()) {
        s_place_only_mode = 0u; s_stack_total = 0u;
        return false;
    }
    Dbg_Printf("[SEQ] stack %u layers base=%ld height=%ld\r\n",
               (unsigned)layers, (long)s_stack_base_contact, (long)s_stack_height_p);
    return true;
}

/* 放置即停完成（HOME_APPROACH 空爪回车槽到位即调，跳过停车升降）：
 * 还有层⇒同拍抬料高 restart 取料叠下层；末层⇒释放视觉清状态。 */
/* 批量三色下一槽：复用帧锚；HOME只回伸缩，先去固定环侧对齐，再回新槽取料。 */
static bool arm_seq_place_batch_next(void)
{
    const int32_t fb = s_seq.frame_base;
    const int32_t ro = s_seq.return_offset_th;
    memset(&s_seq, 0, sizeof(s_seq));
    s_seq.frame_base = fb;
    s_seq.return_offset_th = ro;
    s_seq.home_th = fb + arm_seq_theta_from_raw(arm_seq_src_raw()) + s_seq_trim_th;
    s_seq.th   = fb + arm_seq_theta_from_raw(arm_seq_src_raw());
    s_seq.src_th = s_seq.home_th;
    s_seq.tele = ARM_SEQ_SRC_TELE;
    s_seq.lift = ARM_SEQ_LIFT_OBSERVE;
    Dbg_Printf("[SEQ] batch next slot=%u ring=%u home=%ld\r\n",
               (unsigned)s_seq_source_slot, (unsigned)s_seq_target_ring,
               (long)s_seq.home_th);
    /* 放完直接去下一槽，不回伸缩回零复位；
     * 直接 PRE_SWING 外伸摆到环侧→对环→夹料→放。tele零点沿用上轮（已建立）。 */
    /* 上一件放置完成已停在环侧观察位（+18426 / rot_tele / observe_lift），
     * 直接进 PRE_APPROACH→对环→PRE_LIFT→回槽取下一件，跳过多余 PRE_SWING 升降释放循环 */
    {
        const uint32_t now = HAL_GetTick();
        s_seq.t_chassis_still_ms = now;
        s_seq.t_align_done_ms    = now;
    }
    s_seq.th = arm_seq_front_swing_to(fb + arm_seq_theta_from_raw(arm_seq_dst_raw()));
    arm_seq_enter(ARM_SEQ_PRE_APPROACH);
    return s_seq.phase == ARM_SEQ_PRE_APPROACH;
}

/* 同槽同环码垛下一层：底盘未动、环侧姿态已冻结，空爪直接 PRE_RETURN
 * 回车槽取料叠下层，不 HOME 伸缩回零、不重复对环。
 * 复用上一段冻结的 dst_th/dst_tele 与帧锚；接触高度已由 place_only_finish 抬一个料高。 */
static bool arm_seq_stack_next(void)
{
    const int32_t fb = s_seq.frame_base;
    const int32_t ro = s_seq.return_offset_th;
    const int32_t home_th = s_seq.home_th;
    const int32_t dst_th = s_seq.dst_th;
    const int32_t dst_tele = s_seq.dst_tele;
    memset(&s_seq, 0, sizeof(s_seq));
    s_seq.frame_base = fb;
    s_seq.return_offset_th = ro;
    s_seq.home_th = home_th;
    s_seq.dst_th = dst_th;
    s_seq.dst_tele = dst_tele;
    s_seq.src_th = home_th;
    s_seq.th = home_th;
    s_seq.tele = ARM_SEQ_SRC_TELE;
    s_seq.lift = ARM_SEQ_LIFT_OBSERVE;
    Dbg_Printf("[SEQ] stack next slot=%u ring=%u dst=%ld\r\n",
               (unsigned)s_seq_source_slot, (unsigned)s_seq_target_ring, (long)dst_th);
    arm_seq_enter(ARM_SEQ_PRE_RETURN);
    return s_seq.phase == ARM_SEQ_PRE_RETURN;
}

bool Arm_BenchSeqStartPlaceBatch(uint8_t n)
{
    if (n < 1u || n > 3u || Arm_BenchSeqBusy()) { return false; }
    s_place_batch_total = n;
    s_place_batch_cur = 0u;
    s_seq_source_slot = 1u;
    s_seq_target_ring = 1u;
    s_place_only_mode = 1u;
    s_stack_total = 1u; s_stack_cur = 0u;
    if (!Arm_BenchSeqStart()) {
        s_place_only_mode = 0u; s_place_batch_total = 0u;
        return false;
    }
    Dbg_Printf("[SEQ] place batch %u colors\r\n", (unsigned)n);
    return true;
}
