/* ------------------------------------------------------------------
 * 相位入口：进入每个相位时做什么
 * arm_seq_enter()，一个相位一个 case。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

static void arm_seq_enter(ArmSeqPhase_t p)
{
    const bool was_rotating = arm_seq_rotating();
    const ArmSeqPhase_t prev_phase = s_seq.phase;
    s_fl_release_now = 0u;   /* 只有 LIFT→SWING、RELIFT→RETURN 才置 1，见对应 case */
    s_seq.phase      = p;
    s_seq.t_phase_ms = HAL_GetTick();
    s_seq.t_hold_ms  = s_seq.t_phase_ms;
    /* 回转段进出：
     *   进入回转：不立刻释放，先让升降把"归顶"目标走完（仍在使能、位置准）；
     *   到顶确认后由 arm_seq_tick 调 arm_seq_release_lift() 释放并记 mark；
     *   离开回转：在重新使能前读取实际计数并记录倒拖量，不平移工作高度。 */
    {
        const bool now_rotating = arm_seq_rotating();
        if (!now_rotating && was_rotating) {
            s_seq.swing_ready = 0u;
            Dbg_Printf("[SEQ] lift re-enabled after rotation\r\n");
        }
    }
    switch (p) {
    case ARM_SEQ_HOME:
        s_seq.home_step = 0u;
        break;
    case ARM_SEQ_TELE_PARK:
        s_seq.tele = s_seq_rot_tele;   /* 外伸到最远工作位停着 */
        (void)X42_Enable(ARM_ADDR_TELE, 1u);
        (void)MotorBus_WaitIdle();
        osDelay(10);
        arm_fl_x42_invalidate(1u);
        s_fl_tele_poll_ms = 0u;
        break;
    case ARM_SEQ_PRE_SWING:
    case ARM_SEQ_WORK_PICK_SWING:
        /* 段1 先把升降归顶、伸缩伸到回转外伸位（**都不许转 θ**）；
         * 到位后由 tick 释放 #5 再开始转（机械约束）。
         * 统一经规范车头前侧半圆弧抵达扫码/工作区侧(+18426)，不经车尾。 */
        s_seq.th = arm_seq_front_swing_to(
            s_seq.home_then_pick
                ? s_seq.dst_th
                : (s_seq.frame_base + arm_seq_theta_from_raw(arm_seq_dst_raw())));
        s_seq.tele = s_seq_rot_tele;     /* 回转前必须外伸（机械约束） */
        s_seq.lift = s_seq_swing_lift;   /* 回转准备高度（sq=T 覆盖；默认=顶2400） */
        s_seq.swing_ready = 0u;
        s_seq_lift_tele_armed = 1u;
        if (p == ARM_SEQ_PRE_SWING) {
            int64_t lc = 0;
            if (arm_seq_lift_raw(&lc) &&
                arm_seq_counts_to_pulse(lc) > ARM_SEQ_LIFT_OBSERVE + 1500) {
                /* 若从 DESCEND 深位中止重开，先抬出槽口再外伸 #6，防低位外伸磕槽壁 */
                s_seq_lift_tele_armed = 0u;
                s_seq.tele = ARM_SEQ_SRC_TELE;
            }
        }
        break;
    case ARM_SEQ_PRE_APPROACH:
        /* 所有工位统一最大工作位rot_tele（机械限制下底盘调高精度、达妙只做
         * 横向精修、纵向伸缩尽量不动）。取回/放置同几何即可复用已验单料链；无底盘路径
         * 仍沿用已验DST_TELE。进入底盘微调后不再向臂发目标。 */
        s_seq.tele = arm_seq_chassis_cfg_valid() ? s_seq_rot_tele : ARM_SEQ_DST_TELE;
        s_seq.lift = s_seq_ring_observe_lift;
        /* 对环检测期夹爪全开（让相机看到环，环被夹爪挡住）；取回链此时已在
         * 环侧rot_tele外伸位远离车体，全开安全。识别到环进RESERVO精调时切观察位防折爪。
         * 放置链全开供253看全三工位。车体附近（回槽链）仍由各自相位收观察位。 */
        arm_seq_grip_us(ARM_SEQ_GRIP_OPEN);
        break;
    case ARM_SEQ_PRE_LIFT:  s_seq.lift = s_seq_swing_lift; break;
    case ARM_SEQ_PRE_RETURN:
        s_seq.th = arm_seq_front_swing_to(
            s_place_only_mode
                ? s_seq.home_th
                : (s_seq.frame_base + arm_seq_theta_from_raw(arm_seq_src_raw()) + s_seq_trim_th));
        s_seq.tele = s_seq_rot_tele;     /* 回转前必须外伸 */
        s_seq.lift = s_seq_swing_lift;   /* 回转准备高度（sq=T 覆盖；默认=顶2400） */
        s_seq.swing_ready = 0u;
        s_seq.ret_overlap_done = 0u;
        (void)X42_Enable(ARM_ADDR_TELE, 1u);  /* B腿/回收不经PRE_SWING，须自带使能 */
        /* 空爪回车槽前收回到槽位开度（1100），避免宽爪碰相邻物料。 */
        arm_seq_grip_us(s_seq_slot_open_us);
        /* PRE_LIFT/ALIGN 前已确认升降与外伸到位；进 PRE_RETURN 立即释放 #5 后发 θ，省多余轮询 */
        if (prev_phase == ARM_SEQ_PRE_LIFT) { s_fl_release_now = 1u; }
        break;
    case ARM_SEQ_OBSERVE:
        s_seq.th = s_seq.home_th;
        s_seq.tele = ARM_SEQ_SRC_TELE;
        s_seq.src_th = s_seq.th; s_seq.src_tele = s_seq.tele;
        /* 放置链槽侧没有视觉伺服，保持回转高度即可，省掉 5mm 升降 */
        s_seq.lift = s_place_only_mode ? s_seq_swing_lift : ARM_SEQ_LIFT_OBSERVE;
        arm_seq_grip_us(s_seq_slot_open_us);   /* 车/槽位接近开度（现场可调） */
        break;
    case ARM_SEQ_PRE_SERVO:
    case ARM_SEQ_RESERVO:
    case ARM_SEQ_OBSERVE_SERVO:
        (void)JetLink_SendVisionMode(p == ARM_SEQ_PRE_SERVO ? JETLINK_VMODE_RING
                                                            : JETLINK_VMODE_MAT);
        s_seq.t_req_ms = s_seq.t_phase_ms - ARM_SEQ_REQ_GAP_MS;
        s_seq.t_step_ms = s_seq.t_phase_ms - ARM_SEQ_STEP_MS;
        s_seq.t_vision_ms = s_seq.t_phase_ms; s_seq.vision_wait_ms = 0u;
        s_seq.good = 0u; s_seq.req_out = false;
        s_seq.slot_m_warned = 0u;
        s_seq.fine_th_acc = 0;   /* 本次观察基准起算累计θ */
        s_seq.dy_resid_n = 0u;
        /* 识别到环进RESERVO精调：夹爪从全开切环侧下探开度（与槽侧安全开度分离，防折爪且不窄）。 */
        if (p == ARM_SEQ_RESERVO) { arm_seq_grip_us(ARM_SEQ_GRIP_RING_OPEN); }
        break;
    case ARM_SEQ_CHASSIS_ALIGN:
        /* PRE_APPROACH已到位停稳；本段冻结这份实际观察目标，不再改tele。 */
        if (s_fl_place_stack_color >= 1u && s_fl_place_stack_color <= 6u) {
            (void)JetLink_SendVisionMode(JETLINK_VMODE_MAT);
            Dbg_Printf("[SEQ] align L2 mat col=%u\r\n", (unsigned)s_fl_place_stack_color);
        } else {
            (void)JetLink_SendVisionMode(JETLINK_VMODE_RING);
        }
        s_seq.t_req_ms = s_seq.t_phase_ms - ARM_SEQ_REQ_GAP_MS;
        s_seq.t_step_ms = s_seq.t_phase_ms - ARM_SEQ_STEP_MS;
        s_seq.t_servo_ms = s_seq.t_phase_ms;
        s_seq.good = 0u; s_seq.req_out = false;
        s_seq.dy_resid_n = 0u;
        s_seq.chassis_tight = 0u;
        s_seq.align_nb_ring = 0u; s_seq.align_nb_done = 0u;
        s_seq.t_chassis_still_ms = 0u;
        arm_fl_align_damp_reset();
        s_fl_align_ok       = 0u;
        if (s_fl_place_stack_color == 0u) { s_fl_align_latched = 0u; }
        s_fl_align_relaxed  = 0u;
        s_fl_align_hold_ms = 0u;
        s_fl_align_lf_owned = 0u;
        s_fl_srv_log_ms    = 0u;
        break;
    case ARM_SEQ_REF_253:
        (void)JetLink_SendVisionMode(JETLINK_VMODE_RING);
        s_seq.t_req_ms = s_seq.t_phase_ms - ARM_SEQ_REQ_GAP_MS;
        s_seq.t_vision_ms = s_seq.t_phase_ms; s_seq.vision_wait_ms = 0u;
        s_seq.last_tick = 0u;
        s_seq.good = 0u; s_seq.req_out = false;
        s_seq.ref253_valid = 0u;
        break;
    case ARM_SEQ_PLACE_SERVO:
        (void)JetLink_SendVisionMode(JETLINK_VMODE_RING);
        s_seq.t_req_ms = s_seq.t_phase_ms - ARM_SEQ_REQ_GAP_MS;
        s_seq.t_step_ms = s_seq.t_phase_ms - ARM_SEQ_STEP_MS;
        s_seq.t_vision_ms = s_seq.t_phase_ms; s_seq.vision_wait_ms = 0u;
        s_seq.good = 0u; s_seq.req_out = false;
        s_seq.place_m_warned = 0u;
        s_seq.fine_th_acc = 0;   /* 本次观察基准起算累计θ */
        s_fl_still_valid    = 0u;
        s_fl_settled_ms     = 0u;
        s_fl_still_same_cnt = 0u;
        s_fl_still_last_gen = 0u;
        s_fl_servo_relaxed  = 0u;
        s_fl_fit_prev_valid = 0u;
        s_fl_place_prev_dx  = 0;
        s_fl_place_damp     = 1.0f;
        break;
    case ARM_SEQ_PLACE_SAMPLE:
        (void)JetLink_SendVisionMode(JETLINK_VMODE_RING);
        s_seq.t_req_ms = s_seq.t_phase_ms - ARM_SEQ_REQ_GAP_MS;
        s_seq.t_step_ms = s_seq.t_phase_ms - 200u;
        s_seq.req_out = false;
        break;
    case ARM_SEQ_TT_OBSERVE:
        s_seq.lift = s_seq_tt_observe_lift;   /* B观察高度（sq=b；现场观察位29333） */
        s_seq.tt_reason = ARM_SEQ_TT_WAIT_LIFT;
        break;
    case ARM_SEQ_TT_WATCH:
    case ARM_SEQ_TT_ALIGN:
    case ARM_SEQ_TT_WAIT:
        /* 观察窗起点：切物料模式并重置请求/超时账。相机姿态在预降前后变化，
         * 速度窗与稳定/驻停计数一律清空重累计（不同姿态的像素不可比）。 */
        (void)JetLink_SendVisionMode(JETLINK_VMODE_TURNTABLE);
        s_seq.t_req_ms = s_seq.t_phase_ms - ARM_SEQ_REQ_GAP_MS;
        s_seq.t_step_ms = s_seq.t_phase_ms - ARM_SEQ_STEP_MS;
        s_seq.t_vision_ms = s_seq.t_phase_ms; s_seq.vision_wait_ms = 0u;
        s_seq.good = 0u; s_seq.req_out = false;
        s_seq.tt_win_n = 0u; s_seq.tt_win_head = 0u; s_seq.tt_stable = 0u;
        s_seq.tt_frame_class = 0u;
        s_seq.tt_sector_ms = s_seq.t_phase_ms;
        s_seq.tt_reason = ARM_SEQ_TT_WAIT_FRAME;
        if (p == ARM_SEQ_TT_ALIGN) {
            arm_fl_align_damp_reset();
            arm_fl_tt_item_reset();
        } else if (p == ARM_SEQ_TT_WAIT) {
            arm_fl_tt_item_reset();
        }
        break;
    case ARM_SEQ_TT_PREDESC:
        s_seq.lift = s_seq_tt_predesc_lift;   /* 预降高度；通行净空须现场验证后设值 */
        s_seq.tt_reason = ARM_SEQ_TT_WAIT_LIFT;
        s_seq.tt_win_n = 0u; s_seq.tt_win_head = 0u; s_seq.tt_stable = 0u;
        break;
    case ARM_SEQ_TT_GOTO_RAW_PREP:
        /* 槽侧保持当前伸缩半径，先升到回转高度，避免低位横扫已装料。 */
        s_seq.lift = s_seq_swing_lift;
        break;
    case ARM_SEQ_TT_GOTO_RAW: {
        const uint8_t sl = s_seq.tt_leg ? s_seq_tt_slot : s_seq_source_slot;
        s_seq.th = s_seq_tt_station_th;
        s_seq.lift = s_seq_swing_lift;
        s_seq.tele = s_seq_home_tele + s_slot_tele_offset_p[sl - 1u];
        s_seq.swing_ready = 0u;
        s_seq.tt_swing_extend_done = 0u;   /* 回转中外伸的一次性触发复位 */
        if (prev_phase == ARM_SEQ_TT_GOTO_RAW_PREP) { s_fl_release_now = 1u; }
        break;
    }
    case ARM_SEQ_TT_GOTO_RAW_EXTEND:
        /* 回转反馈稳定且升降已恢复持位后，才伸向转盘。 */
        s_seq.tele = s_seq_tt_station_tele;
        break;
    case ARM_SEQ_TT_TOUCH:
        s_seq.lift = s_seq_tt_grab_lift;
        s_seq.tt_reason = ARM_SEQ_TT_WAIT_LIFT;
        /* WAIT已确认两份任务色入窗及机构到位；保留本次准入证据。
         * 下探遮挡不撤销该证据，新看见的目标位置仍可否决本次闭爪。 */
        /* 下探时预收爪，P按该开度的实际通行净空回填。 */
        arm_seq_grip_us(s_seq_slot_open_us);
        break;
    case ARM_SEQ_DESCEND:   s_seq.lift = s_seq_src_contact; break;
    case ARM_SEQ_GRAB: {
        const bool gok = arm_seq_grip_us(s_seq_grip_grab_us);
        s_seq.tt_holding = 1u;   /* 闭爪持料，释放等待完成后再清。 */
        Dbg_Printf("[SEQ] grab=%uus ok=%u\r\n", (unsigned)s_seq_grip_grab_us, (unsigned)gok);
        break;
    }
    case ARM_SEQ_LIFT:
        s_seq.lift = s_seq_swing_lift;
        s_seq_lift_tele_armed = 0u;   /* 槽壁保护：先升 SLOT_CLEAR 再放行外伸（tick 内判） */
        break;
    case ARM_SEQ_OUT_EXTEND: s_seq.tele = s_seq_rot_tele; break;   /* 持料回转外伸位 */
    case ARM_SEQ_SWING:
        s_seq.th = arm_seq_front_swing_to(s_seq.dst_th);
        s_seq.tele = s_seq_rot_tele;     /* 回转前必须外伸 */
        s_seq.lift = s_seq_swing_lift;   /* 回转准备高度（sq=T 覆盖；默认=顶2400） */
        if (s_seq.tt_holding == 0u) {
            /* 空爪回转经过车身必须收夹爪到观察位——全开 900 张最大有磕碰风险；
             * 持料回转保持夹料闭爪不动。 */
            arm_seq_grip_us(s_seq_slot_open_us);
        }
        s_seq.swing_ready = 0u;
        if (prev_phase == ARM_SEQ_LIFT) { s_fl_release_now = 1u; }
        break;
    case ARM_SEQ_WORK_APPROACH:
        s_seq.tele = s_seq.dst_tele;
        s_seq.lift = s_seq_ring_observe_lift;
        break;
    case ARM_SEQ_PLACE_CHECK:
        s_seq.t_req_ms         = s_seq.t_phase_ms - ARM_SEQ_REQ_GAP_MS;
        s_seq.good             = 0u;
        s_seq.req_out          = false;
        s_fl_place_chk_relaxed = 0u;
        s_fl_place_chk_corr    = 0u;
        s_fl_chk_settle_t0_ms  = (s_fl_place_wait == 0u) ? s_seq.t_phase_ms : 0u;
        s_fl_chk_first_ms      = 0u;
        s_fl_chk_skip_cnt      = 0u;
        s_fl_chk_prev_valid    = 0u;
        s_fl_chk_prev_dx       = 0;
        s_fl_chk_prev_dy       = 0;
        s_fl_align_hold_ms     = 0u;
        s_fl_align_lf_owned    = 0u;
        s_fl_srv_log_ms        = 0u;
        (void)JetLink_SendVisionMode(s_fl_place_ref_is_mat ? JETLINK_VMODE_MAT : JETLINK_VMODE_RING);
        break;
    case ARM_SEQ_PLACE_APPROACH:
        /* 到站首件精对后持料等任务层切环（s_fl_place_wait），期间保持当前高度，
         * PLACE_APPROACH 拍内切环停稳再给下放目标 */
        if (s_fl_place_wait == 0u) { s_seq.lift = s_seq_work_contact - ARM_SEQ_PLACE_GAP; }
        break;
    case ARM_SEQ_PLACE:
        s_seq.touched_down = 1u;
        s_seq.lift = s_seq_work_contact;
        break;
    case ARM_SEQ_RELEASE:
        s_place_released_latch = 1u;
        arm_seq_grip_us(ARM_SEQ_GRIP_OPEN);
        break;
    case ARM_SEQ_CLEAR:     s_seq.lift = s_seq_ring_observe_lift; break;
    case ARM_SEQ_REOBSERVE: s_seq.lift = s_seq_ring_observe_lift; break;
    case ARM_SEQ_REDESCEND:
        s_seq.lift = s_seq_work_contact + ARM_SEQ_WORK_PICK_EXTRA;
        if (s_seq.lift > ARM_SEQ_LIFT_MAX) { s_seq.lift = ARM_SEQ_LIFT_MAX; }
        /* 先快降到接触点上方 27mm，到位后再切末段慢档下到接触点 */
        s_seq.lift = s_seq_work_contact - ARM_SEQ_PLACE_GAP;
        s_fl_redesc_fast = 1u;
        break;
    case ARM_SEQ_REGRAB:
        arm_seq_grip_us(s_seq_grip_grab_us);
        s_seq.tt_holding = 1u;
        Dbg_Printf("[SEQ] regrab=%uus\r\n", (unsigned)s_seq_grip_grab_us);
        break;
    case ARM_SEQ_RELIFT:
        s_seq.lift = s_seq_swing_lift;
        if (s_seq.tt_leg) {
            s_seq.tele -= ARM_SEQ_TT_SWING_RETRACT_P;  /* 回缩退出料环，与抬升并行 */
        } else {
            s_seq.tele = s_seq_rot_tele;
            (void)X42_Enable(ARM_ADDR_TELE, 1u);
        }
        break;
    case ARM_SEQ_RETURN: {
        /* 回槽终点是冻结的名义车槽角+已确认补偿；抓取修正只用于抓料。
         * 保持原负向回程弧，
         * 用实际角度选该终点的整圈等价，不按dst正负猜当前物理侧。
         * 环侧254/取回微调会改变当前角度，不能再把旧src-dst增量加到反馈。 */
        if (prev_phase == ARM_SEQ_RELIFT) { s_fl_release_now = 1u; }
        const int32_t base = s_seq.home_th + s_seq.return_offset_th;
        const int32_t current = arm_seq_theta_now();
        if (s_seq.tt_leg) {
            /* 车槽与扫码侧物理相对 ⇒ 电机真转一圈（−36000cdeg =180°物理；
             * RING_TURN=72000 是两圈）。整圈相对量会被 %RING 折成 0——转盘腿绕过取模直接给整圈目标。
             * 槽2−36000，槽1/3在同一原点上分别偏−/+6600 native cdeg。 */
            /* 基准用本批实际转盘工作角 s_seq_tt_station_th（去整圈平移对齐），
             * 防止 wtrim/learn 等工作侧偏置污染第二批回槽角。 */
            const int32_t slot_th = ARM_SEQ_SRC_RAW_TH +
                                    ((int32_t)s_seq_tt_slot - 2) * ARM_SEQ_SLOT_SPACING_CDEG +
                                    s_slot_trim_cdeg[s_seq_tt_slot - 1u] + s_seq_trim_th;
            const int32_t tt_canon = s_seq_tt_station_th -
                                     arm_seq_frame_anchor(s_seq_tt_station_th, ARM_SEQ_DST_RAW_TH);
            const int32_t delta = (slot_th - tt_canon) + s_seq.return_offset_th;
            s_seq.th = current + delta;
            Dbg_Printf("[SEQ] swing from=%ld d=%ld to=%ld (slot=%u color=%u)\r\n",
                       (long)current, (long)delta, (long)s_seq.th,
                       (unsigned)s_seq_tt_slot, (unsigned)s_seq_tt_color);
        } else {
            s_seq.th = arm_seq_front_swing_to(base);
        }
        if (!s_seq.tt_leg) {
            s_seq.tele = s_seq_rot_tele;
            (void)X42_Enable(ARM_ADDR_TELE, 1u);  /* sq=r 可直入 RETURN */
        }
        s_seq.lift = s_seq_swing_lift;   /* 回转准备高度（sq=T 覆盖；默认=顶2400） */
        s_seq.swing_ready = 0u;
        s_seq.ret_overlap_done = 0u;
        s_seq.tt_swing_extend_done = 0u;
        s_seq.tt_swing_start_th = current;   /* 外伸触发角进程基准=回转起始实际角 */
        /* 码垛放置即停空爪回车槽：回转前收爪到观察位（1800），全开1100会打车槽邻料
         * 。持料取回RETURN不在此收爪（保持闭爪持料）。 */
        if (s_place_only_mode && s_seq.tt_holding == 0u) { arm_seq_grip_us(s_seq_slot_open_us); }
        break;
    }
    case ARM_SEQ_HOME_APPROACH: {
        /* 回车上必须"升到顶 → 回缩 → 再下降"，不能边回缩边下降（那样会落到车外）。
         * 转盘腿按本次 s_seq_tt_slot 取偏置。 */
        const uint8_t sl = s_seq.tt_leg ? s_seq_tt_slot : s_seq_source_slot;
        s_seq.tele = s_seq_home_tele + s_slot_tele_offset_p[sl - 1u];
        s_seq.lift = s_seq_swing_lift;
        break;
    }
    case ARM_SEQ_HOME_PLACE: s_seq.lift = s_seq_src_contact; break;
    case ARM_SEQ_HOME_RELEASE:
        if (!arm_seq_grip_us(s_seq_slot_open_us) && s_seq.tt_leg) {
            /* 开爪发送失败仍按持料收尾，不能计已放料或抬臂。 */
            Dbg_Printf("[SEQ] abort tt grip release tx failed\r\n");
            s_seq.phase = ARM_SEQ_IDLE;
            return;
        }
        break;
    case ARM_SEQ_HOME_CLEAR:
        /* 连续闭环提速：批内还有下一色⇒直接升到回转高度就回转，
         * 不冲顶2400再降回21333（省往返+停稳）；末色/单色才泊真顶。 */
        /* 现场流程回槽后一律升到回转高度即可，不冲顶再降回（取回件间同理） */
        s_seq.lift = s_seq_swing_lift;
        /* 取回并行：overlap 在 RELIFT→RETURN 已启动；落槽下探门
         * （HOME_APPROACH）已等其停稳释放，进入本相位时 state 必为 0，此处置零仅幂等。 */
        s_seq.overlap_state = 0u;
        break;
    default: break;
    }
    /* 实测从环侧误重启会得到 91134cdeg；电机表示不了该目标，重发也无效。 */
    if (arm_seq_rotating() && !DM_PositionInRange((float)s_seq.th * 0.01f)) {
        Dbg_Printf("[SEQ] abort theta out of range th=%ld\r\n", (long)s_seq.th);
        s_seq.phase = ARM_SEQ_IDLE;
        return;
    }
    Dbg_Printf("[SEQ] %s\r\n", arm_seq_name(p));
    Dbg_Printf("[SEQ]   th=%ld lift=%ld tele=%ld\r\n",
               (long)s_seq.th, (long)s_seq.lift, (long)s_seq.tele);
    if (p != ARM_SEQ_HOME
        && p != ARM_SEQ_PLACE_SAMPLE
    ) {
        /* 进新相位时按需排第 0ms 立即发目标轴（TELE_PARK 禁升降，必须立刻发伸缩 3600） */
        if (p == ARM_SEQ_TELE_PARK) {
            s_seq.x42_turn = 0u;
        } else if (arm_seq_lift_allowed() && (!s_fl_x42_ack[0] || s_fl_x42_sent[0] != s_seq.lift)) {
            s_seq.x42_turn = 1u;
        }
        arm_seq_send_axes();
    }
}
