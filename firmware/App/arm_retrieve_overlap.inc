/* ------------------------------------------------------------------
 * 到位判定与取回并行移车
 * arm_seq_theta_reached / swing_arrived，取回时边回转边让底盘走向下一环。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* 持续请求 254；不发轴目标，受控微动复用现有 Arm03 JOG。 */
static void arm_seq_place_sample(void)
{
    const uint32_t now = HAL_GetTick();
    if (!s03_active_valid && !s03_slot.occupied &&
        (uint32_t)(now - s_seq.t_step_ms) >= 200u) {
        (void)DM_RequestFeedback(); /* 只读查询，保持静止时角反馈新鲜。 */
        s_seq.t_step_ms = now;
    }
    if (s_seq.req_out && (uint32_t)(now - s_seq.t_req_ms) > ARM_SEQ_REQ_TTL_MS) {
        s_seq.req_out = false;
    }
    if (!s_seq.req_out && (uint32_t)(now - s_seq.t_req_ms) >= ARM_SEQ_REQ_GAP_MS) {
        JetLinkRequestParams_t rp;
        memset(&rp, 0, sizeof(rp));
        rp.vision_task = JETLINK_TASK_RING;
        rp.target_class = s_seq_target_ring;
        rp.target_index = ARM_SEQ_HELD_COLOR;
        rp.output_frame = JETLINK_FRAME_BODY;
        rp.profile_id = 254u;
        rp.deadline_ms = 500u;
        if (JetLink_SendRequest(&rp)) {
            s_seq.req_out = true;
            s_seq.req_seq = JetLink_GetPendingReqSeq();
        }
        s_seq.t_req_ms = now;
    }
}

/* 转运结束必须读取当前角度，避免固定延时未走完就下降。 */
static bool arm_seq_theta_reached(void)
{
    DmFeedbackSnapshot_t fb;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid || !fb.generation ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(fb.theta_deg)) { return false; }
    return fabsf(fb.theta_deg - (float)s_seq.th / 100.0f) <= ARM_THETA_TOL_DEG;
}

/* 回转落窗不能拿旧反馈或只发过升降命令冒充；两次不同反馈保持到位。 */
static bool arm_seq_swing_arrived(void)
{
    DmFeedbackSnapshot_t fb;
    if (!s_seq.swing_cmd_sent || !DM_GetFeedbackSnapshot(&fb) || !fb.valid ||
        !fb.generation || (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        (uint32_t)(fb.sampled_ms - s_seq.swing_cmd_ms) == 0u ||
        (uint32_t)(fb.sampled_ms - s_seq.swing_cmd_ms) >= 0x80000000u ||
        !isfinite(fb.theta_deg) ||
        fabsf(fb.theta_deg - (float)s_seq.th / 100.0f) > ARM_THETA_TOL_DEG) {
        s_seq.swing_near_valid = 0u;
        return false;
    }
    if (!s_seq.swing_near_valid) {
        s_seq.swing_near_valid = 1u;
        s_seq.swing_near_ms = fb.sampled_ms;
        return false;
    }
    return (uint32_t)(fb.sampled_ms - s_seq.swing_near_ms) >= ARM_SEQ_SWING_STABLE_MS &&
           (uint32_t)(fb.sampled_ms - s_seq.swing_near_ms) < 0x80000000u;
}

static bool arm_seq_elapsed(uint32_t ms)
{
    return (uint32_t)(HAL_GetTick() - s_seq.t_phase_ms) >= ms;
}

/* ══ 取回并行══
 * 夹住抬离当前物料点进回转段时，底盘 LocalFollow 开环走向下一任务环（有符号位移，
 * 环距由任务计划传入），塔吊同时回转送原槽；下一件 CHASSIS_ALIGN 精对补偿开环误差。
 * 期间臂仅回转+读反馈（tele/lift 已停稳），无臂侧 X42 运动事务与底盘轮并发。
 * state1 恒速判距→Stop，state2 停稳500ms→Release；落槽下探门等 overlap 归零。 */
static float s_item_overlap_next_mm;   /* 本件回转时待走的下一件位移（0=不并行） */

/* 取回批量（sq=V）并行位移：本件环→任务顺序下一环沿环排的有符号位移
 * =gfwd×环差×实测环距px（与邻环平移同一环向量）。末件无下一环=0；环距/增益缺测=0。
 * 由 Arm_SeqStartRetrieveItem 逐件传 overlap_next_fwd_mm。 */
/* 单位环距 mm 唯一真值源=gfwd×实测环距px（sq=I/gain 同源）。 */
float Arm_SeqRingPitchMm(void)
{
    if (!arm_seq_chassis_cfg_valid() || s_seq_ring_pitch_px <= 0) { return 0.0f; }
    return s_seq_chassis_gfwd * (float)s_seq_ring_pitch_px;
}

static float arm_seq_retrieve_overlap_mm(void)
{
    if (!arm_seq_chassis_cfg_valid() || s_seq_ring_pitch_px <= 0) { return 0.0f; }
    if ((uint8_t)(s_retrieve_batch_cur + 1u) >= s_retrieve_batch_total) { return 0.0f; }
    /* 批量按任务顺序逐环取回（环1→2→3），本件到下一件=一个实测环向量；
     * 方向由 gfwd 符号定（不固定右移），大小=环距px×gfwd。 */
    return s_seq_chassis_gfwd * (float)s_seq_ring_pitch_px;
}

static void arm_seq_overlap_begin(void)
{
    if (s_seq.overlap_state != 0u || s_item_overlap_next_mm == 0.0f) { return; }
    /* 轮证据陈旧/总线争用由 LocalFollowTick 跨Tick续做建立（motion.c），不在此预建/不Reset。 */
    if (!Motion_LocalFollowBegin(HAL_GetTick() + 5000u)) {
        Dbg_Printf("[SEQ] overlap begin fail (serial retrieve)\r\n");
        s_seq.overlap_failed = 1u;
        return;
    }
    s_seq.overlap_target_mm = s_item_overlap_next_mm;
    s_seq.overlap_start_dist = Odom_GetDistanceRaw();   /* 真实位移基准（本次起点） */
    s_seq.overlap_failed = 0u;
    s_seq.overlap_state = 1u;
    Dbg_Printf("[SEQ] overlap move next=%ldmm\r\n", (long)lroundf(s_item_overlap_next_mm));
}

static void arm_seq_overlap_tick(void)
{
    const uint32_t now = HAL_GetTick();
    if (s_seq.overlap_state == 1u) {
        Motion_LocalFollowTick(now);
        const float vel = (s_seq.overlap_target_mm >= 0.0f)
                             ? ARM_SEQ_CHASSIS_VEL : -ARM_SEQ_CHASSIS_VEL;
        (void)Motion_LocalFollowSetVelocity(vel, 0.0f, now + 300u);
        /* 判距用真实Odom位移差（本次起点→当前），不用 fwd_used_mm
         * （那是已下发轮速×时间的命令账，非实际位移）。复用现有Odom，不另造积分器。 */
        const float disp = Odom_GetDistanceRaw() - s_seq.overlap_start_dist;
        const bool arrived = (s_seq.overlap_target_mm >= 0.0f)
                                 ? (disp >= s_seq.overlap_target_mm)
                                 : (disp <= s_seq.overlap_target_mm);
        MotionLocalFollowSnapshot_t snap;
        const bool have = Motion_LocalFollowGetSnapshot(&snap);
        if (arrived) {
            Motion_LocalFollowStop(false);
            s_seq.overlap_state = 2u;
        } else if (have && (snap.follow.first_error != MOTION_FOLLOW_E_NONE ||
                            snap.follow.phase != MOTION_FOLLOW_CLAIMED)) {
            /* 并行失败：登记首因（不冒充完成），收尾释放，本件退顺序取回。 */
            Dbg_Printf("[SEQ] overlap FAIL err=%u disp=%ldx0.1mm ph=%u\r\n",
                       (unsigned)snap.follow.first_error, (long)lroundf(disp * 10.0f),
                       (unsigned)snap.follow.phase);
            s_seq.overlap_failed = 1u;
            s_seq.overlap_state = 2u;
        }
    } else if (s_seq.overlap_state == 2u) {
        /* Release 已核真实停稳（physical_stopped），不再叠固定500ms等待层。 */
        Motion_LocalFollowTick(now);
        if (Motion_LocalFollowRelease()) { s_seq.overlap_state = 0u; }
    }
}
