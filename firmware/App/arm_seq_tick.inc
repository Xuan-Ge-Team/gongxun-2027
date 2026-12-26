/* ------------------------------------------------------------------
 * 取放主循环：每个相位每一拍做什么
 * arm_seq_tick()，取放流程的主体，一个相位一个 case。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

static void arm_seq_tick(void)
{
    arm_seq_tt_track_tick(); /* IDLE/失败后也必须完成真实停车，才释放底盘owner。 */
    if (s_fl_align_lf_owned != 0u &&
        s_seq.phase != ARM_SEQ_CHASSIS_ALIGN &&
        s_seq.phase != ARM_SEQ_PLACE_CHECK) {
        Motion_LocalFollowTick(HAL_GetTick());
        if (Motion_LocalFollowRelease()) { s_fl_align_lf_owned = 0u; }
    }
    if (s_seq.phase == ARM_SEQ_IDLE && s_seq.tt_track_pause == 2u && arm_seq_send_tele()) {
        s_seq.tt_track_pause = 1u; /* 旧伸缩目标已撤销；新任务仍核真实轴到位/停稳。 */
    }
    if (s_seq.phase == ARM_SEQ_IDLE || s_seq.phase == ARM_SEQ_DONE) {
        arm_fl_x42_invalidate(2u);
        return;
    }
    const uint32_t now = HAL_GetTick();
    arm_seq_thlog();   /* 500ms 输出相位/耗时、θ实际与目标及反馈有效位 */

    switch (s_seq.phase) {
    case ARM_SEQ_HOME:
        /* #6回零是本次槽位伸缩坐标的原点；同一拍只占一笔X42事务。 */
        if (arm_seq_elapsed(ARM_SEQ_HOME_MS)) {
            (void)X42_StopNow(ARM_ADDR_TELE);
            Dbg_Printf("[SEQ] tele home timeout\r\n");
            s_seq.phase = ARM_SEQ_IDLE;
            break;
        }
        if (s_seq.home_step == 0u) {
            if (X42_OriginReturn(ARM_ADDR_TELE, 2u) == MOTOR_BUS_OK) {
                (void)MotorBus_WaitIdle();
                osDelay(10);
                s_fl_tele_poll_ms = now;
                s_seq.home_step = 1u; s_seq.t_step_ms = now;
            }
        } else if (s_seq.home_step == 1u && (uint32_t)(now - s_seq.t_step_ms) >= 300u) {
            /* 限频 80ms 查回零标志，避免补扫底盘运行期(2ms循环)以 500Hz 灌满半双工 USART1 */
            if ((uint32_t)(now - s_fl_tele_poll_ms) >= 80u) {
                s_fl_tele_poll_ms = now;
                uint8_t flag = 0u;
                if (X42_ReadHomeFlag(ARM_ADDR_TELE, &flag) == MOTOR_BUS_OK) {
                    if (flag == 3u) {
                        s03_tele_origin_pulse = 0;
                        s_fl_tele_homed = 1u;
                        s_seq.home_step = 2u;
                    } else if ((flag & 0x08u) != 0u) {
                        Dbg_Printf("[SEQ] tele home flag=0x%02X retry\r\n", (unsigned)flag);
                        (void)X42_ResetClogPro(ARM_ADDR_TELE);
                        (void)MotorBus_WaitIdle();
                        osDelay(10);
                        s_seq.home_step = 0u;
                    }
                }
            }
        } else if (s_seq.home_step == 2u) {
            /* 紧接着就是 PRE_SWING（回转段），那里会立刻释放 #5；
             * 这里不再先使能一次，避免无意义的使能-释放抖动。 */
            s_seq.home_step = 3u;
        } else if (s_seq.home_step == 3u) {
            if (X42_Enable(ARM_ADDR_TELE, 1u) == MOTOR_BUS_OK) {
                (void)MotorBus_WaitIdle();
                osDelay(10);
                arm_fl_x42_invalidate(1u);
                if (s_seq.startup_home) {
                    arm_seq_enter(ARM_SEQ_TELE_PARK);   /* 启动回零后外伸停远，夹爪远离车体 */
                } else {
                    arm_seq_enter(s_seq.home_then_pick ? ARM_SEQ_WORK_PICK_SWING : ARM_SEQ_PRE_SWING);
                }
            }
        }
        return;
    case ARM_SEQ_TELE_PARK:
        /* 内回零已建零点；外伸到最远工作位（rot_tele）停着，θ/升降保持当前。 */
        if (arm_seq_elapsed(ARM_SEQ_HOME_MS)) {
            (void)X42_StopNow(ARM_ADDR_TELE);
            Dbg_Printf("[SEQ] startup park timeout\r\n");
            s_seq.phase = ARM_SEQ_IDLE;
        }
        else if ((uint32_t)(now - s_fl_tele_poll_ms) >= 80u &&
                 (s_fl_tele_poll_ms = now,
                  arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) &&
                  arm_seq_tele_stopped())) {
            s_seq.startup_home = 0u;
            s_seq.phase = ARM_SEQ_IDLE;
            Dbg_Printf("[SEQ] startup tele parked=%ld\r\n", (long)s_seq.tele);
        } else if ((uint32_t)(now - s_seq.t_hold_ms) >= ARM_SEQ_HOLD_MS) {
            /* 本相只动伸缩：按 HOLD_MS 节流直发，不走 send_axes 升降/伸缩轮转——
             * 否则轮到升降拍（本相禁升降）会空拍，入口单发若恰逢空拍则全程无命令致 park 超时。 */
            (void)arm_seq_send_tele();
            s_seq.t_hold_ms = now;
        }
        return;
    case ARM_SEQ_PRE_SWING:
    case ARM_SEQ_WORK_PICK_SWING:
    case ARM_SEQ_SWING:
    case ARM_SEQ_PRE_RETURN:
    case ARM_SEQ_RETURN:
    case ARM_SEQ_TT_GOTO_RAW:
        /* 取回并行：回转送原槽期间驱动底盘走向下一任务环（state0 无操作）。 */
        if (s_seq.phase == ARM_SEQ_RETURN) { arm_seq_overlap_tick(); }
        /* 只在 RETURN 已归顶释放升降、进入实际回转（swing_ready=1）后，θ 反馈进入回程走廊
         * [目标−角度容差, 槽2往车头45°物理] 才一次性提前回缩，与回转尾段并行；只动 tele，
         * 升降仍失能/顶位（互斥不变）。去程/准备相位（PRE_SWING/WORK_PICK_SWING/SWING/PRE_RETURN）
         * 和未释放态不得借此改 tele——否则空爪回程/外伸准备会被提前回缩。触发角与其余目标同帧：
         * frame_base + theta_from_raw(SRC) + 9000cdeg（45°物理×2:1），不按角度正负猜物理位置。 */
        /* 放料回槽(PRE_RETURN)最后单槽走廊 & 取回持料回槽(RETURN)最后45°走廊并行回缩 #6；
         * 并行移车期间(s_fl_x42_quiet!=0)让出 USART1 总线，移车结束后再触发。 */
        if (!s_seq.tt_leg && (s_seq.phase == ARM_SEQ_RETURN || s_seq.phase == ARM_SEQ_PRE_RETURN) &&
            s_seq.swing_ready != 0u && !s_seq.ret_overlap_done &&
            s_seq.dst_th > s_seq.th && s_seq.overlap_state == 0u && s_fl_x42_quiet == 0u) {
            DmFeedbackSnapshot_t ofb;
            if (DM_GetFeedbackSnapshot(&ofb) && ofb.valid && ofb.generation &&
                (uint32_t)(HAL_GetTick() - ofb.sampled_ms) <= ARM_FB_FRESH_MS &&
                isfinite(ofb.theta_deg)) {
                const int32_t th_now = (int32_t)lroundf(ofb.theta_deg * 100.0f);
                const int32_t trig = (s_seq.phase == ARM_SEQ_PRE_RETURN)
                    ? (s_seq.th + 6000)
                    : (s_seq.frame_base + arm_seq_theta_from_raw(arm_seq_src_raw()) +
                       ARM_SEQ_OVERLAP_RET_TRIG_CDEG);
                const int32_t tol_cdeg = (int32_t)lroundf(ARM_THETA_TOL_DEG * 100.0f);
                if (th_now >= s_seq.th - tol_cdeg && th_now <= trig) {
                    s_seq.tele = (s_seq.phase == ARM_SEQ_PRE_RETURN)
                        ? ARM_SEQ_SRC_TELE
                        : (s_seq_home_tele + s_slot_tele_offset_p[s_seq_source_slot - 1u]);
                    s_seq.ret_overlap_done = 1u;
                    Dbg_Printf("[SEQ] ret overlap tele=%d th=%ld\r\n",
                               (int)s_seq.tele, (long)th_now);
                }
            }
        }
        /* 转盘腿回转中外伸：回缩态回转，进程≥触发角一次性外伸+EXTEND_P，防落槽途中物料打车物掉落。
         * 与回转重叠，只动 tele，升降仍失能/顶位（互斥不变）。触发角/外伸量须现场净空实测调。 */
        if (s_seq.tt_leg && s_seq.phase == ARM_SEQ_RETURN &&
            s_seq.swing_ready != 0u && !s_seq.tt_swing_extend_done) {
            DmFeedbackSnapshot_t efb;
            if (DM_GetFeedbackSnapshot(&efb) && efb.valid && efb.generation &&
                (uint32_t)(HAL_GetTick() - efb.sampled_ms) <= ARM_FB_FRESH_MS &&
                isfinite(efb.theta_deg)) {
                const int32_t th_now = (int32_t)lroundf(efb.theta_deg * 100.0f);
                const int32_t prog = labs(s_seq.tt_swing_start_th - th_now);
                if (prog >= ARM_SEQ_TT_SWING_EXTEND_TRIG_CDEG) {
                    s_seq.tele += ARM_SEQ_TT_SWING_EXTEND_P;
                    s_seq.tt_swing_extend_done = 1u;
                    Dbg_Printf("[SEQ] tt swing extend tele=%d prog=%ld\r\n",
                               (int)s_seq.tele, (long)prog);
                }
            }
        }
        /* 同站第 2/3 件空爪回转期间同步外伸到转盘工位伸缩位，转到位即已伸完 */
        if (s_fl_ttq != 0u && s_seq.phase == ARM_SEQ_TT_GOTO_RAW &&
            s_seq.swing_ready != 0u && !s_seq.tt_swing_extend_done) {
            s_seq.tele = s_seq_tt_station_tele;
            s_seq.tt_swing_extend_done = 1u;
            Dbg_Printf("[SEQ] tt goto extend tele=%d\r\n", (int)s_seq.tele);
        }
        /* 先到回转高度与当段伸缩目标。升降失能后发θ，B此时同时开始外伸。 */
        if (s_seq.swing_ready == 0u) {
            if (s_fl_release_now) {
                /* LIFT/RELIFT 退出已核过"升降到位停稳+伸缩到位停稳"，
                 * 这里不再重查四道串口，直接释放升降并当拍发出 CAN 回转命令 */
                if (arm_seq_release_lift()) {
                    s_fl_release_now = 0u;
                    arm_seq_send_axes();
                }
                break;
            }
            /* 保留原分相位准备超时；实际归顶/外伸到位停稳就释放，不等满2.6s。 */
            if (s_seq.phase == ARM_SEQ_PRE_SWING && !s_seq_lift_tele_armed) {
                int64_t lc_clr = 0;
                if (arm_seq_lift_raw(&lc_clr) &&
                    arm_seq_counts_to_pulse(lc_clr) <= ARM_SEQ_LIFT_OBSERVE + 1500) {
                    s_seq_lift_tele_armed = 1u;
                    s_seq.tele = s_seq_rot_tele;
                }
            }
            const uint32_t prep_ms = (s_seq.phase == ARM_SEQ_SWING ||
                                      s_seq.phase == ARM_SEQ_RETURN)
                                   ? 0u : ARM_SEQ_LIFT_MS;
            int64_t lc_pre = 0;
            int32_t lp_last = arm_seq_lift_raw(&lc_pre) ? arm_seq_counts_to_pulse(lc_pre) : 32767;
            if (arm_seq_elapsed(prep_ms + ARM_SEQ_TOP_WAIT_MS)) {
                Dbg_Printf("[SEQ] abort swing prep (lift=%ld)\r\n", (long)lp_last);
                s_seq.phase = ARM_SEQ_IDLE;
            } else {
                /* 释放前读实际升降高度和停稳，回转高度由sq=T配置。 */
                int64_t lc = 0;
                const bool ok = arm_seq_lift_raw(&lc);
                const int32_t lp = ok ? arm_seq_counts_to_pulse(lc) : 32767;
                if (ok && s_seq_lift_tele_armed != 0u &&
                    lp <= s_seq_swing_lift + ARM_SEQ_TOP_RELEASE_TOL_P &&
                    lp >= s_seq_swing_lift - ARM_SEQ_TOP_RELEASE_TOL_P &&
                    arm_seq_lift_stopped() &&
                    arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) &&  /* B腿=回缩目标，A链=rot_tele（入口已设同值） */
                    arm_seq_tele_stopped()) {
                    if (!s_seq_rot_tele_confirmed && !s_seq_rot_tele_warned &&
                        s_seq.tele == s_seq_rot_tele) {
                        s_seq_rot_tele_warned = 1u;
                        Dbg_Printf("[SEQ] WARN rot tele=%ldp NOT field-confirmed (sq=x<pulse>)\r\n",
                                   (long)s_seq_rot_tele);
                    }
                    (void)arm_seq_release_lift();
                }
            }
        } else if (arm_seq_elapsed(ARM_SEQ_SWING_MS + ARM_SEQ_TOP_WAIT_MS)) {
            Dbg_Printf("[SEQ] abort theta timeout\r\n");
            s_seq.phase = ARM_SEQ_IDLE;
        } else if (
                   s_fl_x42_quiet == 0u &&   /* 塔吊先转到位而底盘切环直行还没停时，在目标角静默等底盘停稳 */
                   arm_seq_swing_arrived()) {
            int64_t after_count = 0;
            s_seq.t_swing_done_ms = HAL_GetTick();   /* 真实角度落窗+稳定 */
            /* 必须在发使能命令前读；原顺序先使能再读，现场多次总线忙而失败。 */
            if (!s_seq.lift_marked || !arm_seq_lift_raw(&after_count)) { break; }
            if (!arm_set_lift_enabled(1u)) { break; }
            Dbg_Printf("[SEQ] lift back-drive=%ldc (%ldp) while released\r\n",
                       (long)(after_count - s_seq.lift_mark),
                       (long)arm_seq_counts_to_pulse(after_count - s_seq.lift_mark));
            s_seq.lift_marked = 0u;
            if (s_seq.phase == ARM_SEQ_PRE_SWING)      { arm_seq_enter(ARM_SEQ_PRE_APPROACH); }
            else if (s_seq.phase == ARM_SEQ_WORK_PICK_SWING) { arm_seq_enter(ARM_SEQ_PRE_APPROACH); }
            else if (s_seq.phase == ARM_SEQ_SWING) {
                /* 观察高度==回转高度、伸缩已在目标位 ⇒ 跳过零位移的
                 * WORK_APPROACH，直接进 PLACE_APPROACH 下放 */
                if (s_place_only_mode && s_seq_ring_observe_lift == s_seq_swing_lift &&
                    s_seq.dst_tele == s_seq.tele
                    && !s_seq.ref253_valid
                ) {
                    /* 同站后续件沿用修正角直接下放；首件码垛（无 254）在此等持料切环；下放前复核邻环/邻料 */
                    arm_fl_place_ready(false);
                    arm_seq_enter((s_fl_place_check_en != 0u && s_fl_place_chk_done == 0u)
                                      ? ARM_SEQ_PLACE_CHECK : ARM_SEQ_PLACE_APPROACH);
                } else {
                    arm_seq_enter(ARM_SEQ_WORK_APPROACH);
                }
            }
            else if (s_seq.phase == ARM_SEQ_PRE_RETURN){ arm_seq_enter(ARM_SEQ_OBSERVE); }
            else if (s_seq.phase == ARM_SEQ_TT_GOTO_RAW) {
                if (s_fl_ttq != 0u && s_seq_tt_station_aligned && s_seq_tt_station_anchor_valid &&
                    arm_seq_tele_reached(s_seq_tt_station_tele, ARM_SEQ_TELE_TOL_P) &&
                    arm_seq_tele_stopped()) {
                    /* 底盘未动、对弧已完成 ⇒ 跳过 OBSERVE/WATCH，直接预降等料 */
                    (void)JetLink_SendVisionMode(JETLINK_VMODE_TURNTABLE);
                    arm_seq_enter(ARM_SEQ_TT_PREDESC);
                } else {
                    arm_seq_enter(ARM_SEQ_TT_GOTO_RAW_EXTEND);
                }
            }
            /* 转盘腿：回缩位回转后直接落槽接近，跳过RETURN_EXTEND外伸折返。 */
            else                                       { arm_seq_enter(ARM_SEQ_HOME_APPROACH); }
        }
        break;
    case ARM_SEQ_TT_GOTO_RAW_PREP:
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) {
            s_seq.tt_reason = ARM_SEQ_TT_STOP_TIMEOUT;
            s_seq.phase = ARM_SEQ_IDLE;
        } else if (arm_seq_lift_reached(s_seq_swing_lift, ARM_SEQ_TOP_TOL_P) &&
                   arm_seq_lift_stopped() &&
                   arm_seq_tele_stopped()) {
            arm_seq_enter(ARM_SEQ_TT_GOTO_RAW);
        }
        break;
    case ARM_SEQ_TT_GOTO_RAW_EXTEND:
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) {
            s_seq.tt_reason = ARM_SEQ_TT_STOP_TIMEOUT;
            s_seq.phase = ARM_SEQ_IDLE;
        } else if (arm_seq_tele_reached(s_seq_tt_station_tele, ARM_SEQ_TELE_TOL_P) &&
                   arm_seq_tele_stopped()) {
            arm_seq_enter(ARM_SEQ_TT_OBSERVE);
        }
        break;
    case ARM_SEQ_PRE_APPROACH:
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) { s_seq.phase = ARM_SEQ_IDLE; Dbg_Printf("[SEQ] abort observe timeout\r\n"); }
        else if (arm_seq_lift_reached(s_seq_ring_observe_lift, ARM_SEQ_TOP_TOL_P) &&
                 arm_seq_lift_stopped() &&
                 (!arm_seq_chassis_cfg_valid() ||
                  (arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) &&
                   arm_seq_tele_stopped()))) {
            /* 底盘增益已注入（sq=A）⇒ 先整车对环（伸缩固定、底盘XY）。
             * 工作链（取回/放置）缺底盘配置停报缺项，不回退大幅臂伺服；
             * 旧单件路径保留 PRE_SERVO 旧行为。 */
            if (arm_seq_chassis_cfg_valid()) {
                if (s_fl_align_skip != 0u) {
                    /* 同站已对准过，本件不再做 6s 底盘对环 */
                    Dbg_Printf("[SEQ] align skip\r\n");
                    arm_seq_chassis_align_complete();
                } else
                {
                    arm_seq_enter(ARM_SEQ_CHASSIS_ALIGN);
                }
            } else if (s_seq.home_then_pick || s_place_only_mode) {
                Dbg_Printf("[SEQ] abort chassis config missing (sq=A)\r\n");
                s_seq.phase = ARM_SEQ_IDLE;
            } else {
                arm_seq_enter(ARM_SEQ_PRE_SERVO);
            }
        }
        break;
    case ARM_SEQ_PRE_SERVO: arm_seq_servo(JETLINK_TASK_RING, 1u, s_seq_target_ring, 0u); break;
    case ARM_SEQ_CHASSIS_ALIGN:
        arm_seq_chassis_align();
        return; /* 底盘对环期间臂持有已到位姿态，不走末尾三轴重发。 */
    case ARM_SEQ_REF_253: arm_seq_reference(); break;
    case ARM_SEQ_PRE_LIFT:
        /* 真实到位停稳即接回程，原超时上界保留。 */
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) { Dbg_Printf("[SEQ] abort lift timeout\r\n"); s_seq.phase = ARM_SEQ_IDLE; }
        else if (arm_seq_lift_reached(s_seq_swing_lift, ARM_SEQ_TOP_TOL_P) &&
                 arm_seq_lift_stopped()) { arm_seq_enter(ARM_SEQ_PRE_RETURN); }
        break;
    case ARM_SEQ_OBSERVE:
        /* 进入本相位才下发观察高度，到位停稳后再请求当前姿态的新图像。 */
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) { Dbg_Printf("[SEQ] abort observe timeout\r\n"); s_seq.phase = ARM_SEQ_IDLE; }
        else if (arm_seq_lift_reached(s_seq.lift, ARM_SEQ_TOP_TOL_P) &&
                 arm_seq_lift_stopped()) {
            if (!s_place_only_mode) {
                arm_seq_enter(ARM_SEQ_OBSERVE_SERVO);
            } else if (arm_seq_theta_reached() &&
                       arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) &&
                       arm_seq_tele_stopped()) {
                /* 放置链严格取sq=U名义槽；不让邻槽红料视觉改变源槽。 */
                arm_seq_enter(ARM_SEQ_DESCEND);
            }
        }
        break;
    case ARM_SEQ_OBSERVE_SERVO:
        /* 取料视觉伺服（固定位置抓料等于没有视觉）：
         * 与 RESERVO 同一请求节奏/源端 M/死区判据，修正后记账进 DESCEND。 */
        arm_seq_servo(JETLINK_TASK_MATERIAL, 1u, 1u, 0u);
        break;
    case ARM_SEQ_TT_OBSERVE:
        /* B观察高度到位停稳后进观察窗；驻停+粗窗触发在 WATCH 内判
         * （P>0 先预降再对位，P=0 直接对位，P==b 时预降零行程）。 */
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) { Dbg_Printf("[SEQ] abort observe timeout\r\n"); s_seq.tt_reason = ARM_SEQ_TT_STOP_TIMEOUT; s_seq.phase = ARM_SEQ_IDLE; }
        else if (arm_seq_lift_reached(s_seq_tt_observe_lift, ARM_SEQ_TOP_TOL_P) &&
                 arm_seq_lift_stopped() && arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) &&
                 arm_seq_tele_stopped()) { arm_seq_enter(ARM_SEQ_TT_WATCH); }
        break;
    case ARM_SEQ_TT_WATCH:
        arm_seq_tt_watch(true);
        break; /* 拍尾照常重发冻结目标（θ/tele 保持、当前高度保持），同伺服相位保险。 */
    case ARM_SEQ_TT_PREDESC:
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS + 4000u)) { Dbg_Printf("[SEQ] abort predesc timeout\r\n"); s_seq.tt_reason = ARM_SEQ_TT_STOP_TIMEOUT; s_seq.phase = ARM_SEQ_IDLE; } /* +4s 给 Emm 拒收窗(实测4.5~7s)+重使能探测(2s×3)留足，正常到位即提前推进 */
        else if ((uint32_t)(now - s_fl_lift_poll_ms) >= 80u) {
            s_fl_lift_poll_ms = now;
            if (arm_seq_lift_reached(s_seq_tt_predesc_lift, ARM_SEQ_TOP_TOL_P) &&
                arm_seq_lift_stopped()) {
                arm_seq_enter(s_seq.tt_aligned ? ARM_SEQ_TT_WAIT : ARM_SEQ_TT_ALIGN);
            }
        }
        break;
    case ARM_SEQ_TT_ALIGN:
        arm_seq_tt_align();
        break; /* 对位拍：阻塞底盘步由 Motion_Move 自带；拍尾重发冻结臂目标。 */
    case ARM_SEQ_TT_WAIT:
        arm_seq_tt_watch(false);
        break; /* 抓取门自带机构到位停稳核；冻结目标拍尾照常重发。 */
    case ARM_SEQ_TT_TOUCH:
        if (arm_seq_elapsed(ARM_SEQ_WORK_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) {
            Dbg_Printf("[SEQ] abort touch timeout\r\n");
            s_seq.tt_reason = ARM_SEQ_TT_STOP_TIMEOUT;
            s_seq.phase = ARM_SEQ_IDLE;
        } else {
            /* XAUT 极简抓料：80ms 节流查位不挤占半双工总线，升降到位停稳即立刻闭爪！ */
            if ((uint32_t)(now - s_fl_lift_poll_ms) >= 80u) {
                s_fl_lift_poll_ms = now;
                if (arm_seq_lift_reached(s_seq_tt_grab_lift, ARM_SEQ_TOP_TOL_P) &&
                    arm_seq_lift_stopped()) {
                    s_seq.tt_reason = ARM_SEQ_TT_READY;
                    arm_seq_enter(ARM_SEQ_GRAB);
                }
            }
        }
        break;
    case ARM_SEQ_DESCEND:
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) { Dbg_Printf("[SEQ] abort lift timeout\r\n"); s_seq.phase = ARM_SEQ_IDLE; }
        else if (arm_seq_lift_reached(s_seq_src_contact, ARM_SEQ_TOP_TOL_P) &&
                 arm_seq_lift_stopped()) { arm_seq_enter(ARM_SEQ_GRAB); }
        break;
    case ARM_SEQ_GRAB:
        if (arm_seq_elapsed(s_seq.tt_leg ? ARM_SEQ_TT_GRIP_MS : ARM_SEQ_GRIP_MS) &&
            !s_seq.tt_track_owned) {
            s_seq.t_pick_done_ms = HAL_GetTick();
            /* B腿复用 RELIFT（抬升与回缩并行）；A 的槽壁保护门
             * （LIFT）只对槽内取料有意义，转盘侧上方开放。 */
            arm_seq_enter(s_seq.tt_leg ? ARM_SEQ_RELIFT : ARM_SEQ_LIFT);
        }
        break;
    case ARM_SEQ_LIFT:
        /* 升降/伸缩总线轮转并行；两轴各自到位停稳 ⇒ 直接 SWING。
         * 槽壁保护（直接并行外伸会让持料磕槽壁）：升降先升 ARM_SEQ_LIFT_SLOT_CLEAR_P
         * 建立离壁间隙，之后才放行外伸目标边升边伸；总线轮转/两轴停稳门/超时预算均不变。 */
        if (!s_seq_lift_tele_armed) {
            int64_t lc = 0;
            if (arm_seq_lift_raw(&lc) &&
                arm_seq_counts_to_pulse(lc) <= s_seq_src_contact - ARM_SEQ_LIFT_SLOT_CLEAR_P) {
                s_seq_lift_tele_armed = 1u;
                s_seq.tele = s_seq_rot_tele;
            }
        }
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) { Dbg_Printf("[SEQ] abort lift timeout\r\n"); s_seq.phase = ARM_SEQ_IDLE; }
        else if (arm_seq_lift_reached(s_seq_swing_lift, ARM_SEQ_SWING_GATE_TOL_P) &&
                 arm_seq_lift_stopped() &&
                 arm_seq_tele_reached(s_seq_rot_tele, ARM_SEQ_TELE_TOL_P) &&
                 arm_seq_tele_stopped()) { arm_seq_enter(ARM_SEQ_SWING); }
        break;
    case ARM_SEQ_OUT_EXTEND:
        if (arm_seq_elapsed(ARM_SEQ_TELE_MS)) { arm_seq_enter(ARM_SEQ_SWING); }
        break;
    case ARM_SEQ_WORK_APPROACH:
        /* 观察位真实就绪立即接视觉/下探；不满足则保持持料，原超时保留。 */
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) {
            Dbg_Printf("[SEQ] abort place servo prep\r\n");
            s_seq.phase = ARM_SEQ_IDLE;
        } else if (arm_seq_lift_reached(s_seq_ring_observe_lift, ARM_SEQ_TOP_TOL_P) &&
                   arm_seq_lift_stopped() &&
                   arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) &&
                   (!s_place_only_mode || arm_seq_tele_stopped()) &&
                   arm_seq_theta_reached()) {
            if (!s_place_only_mode || s_seq.ref253_valid) {
                arm_seq_enter(ARM_SEQ_PLACE_SERVO);
            } else {
                arm_fl_place_ready(false);   /* 不走 254 的件（码垛）在此等持料切环；下放前复核 */
                arm_seq_enter((s_fl_place_check_en != 0u && s_fl_place_chk_done == 0u)
                                  ? ARM_SEQ_PLACE_CHECK : ARM_SEQ_PLACE_APPROACH);
            }
        }
        break;
    case ARM_SEQ_PLACE_SERVO:
        /* 254 持料精调传实际持料任务色，不固定红。 */
        arm_seq_servo(JETLINK_TASK_RING, 254u, s_seq_target_ring, s_seq_tt_color);
        break;
    case ARM_SEQ_PLACE_SAMPLE:
        arm_seq_place_sample();
        return; /* 观察期间不重发台架轴目标。 */
    case ARM_SEQ_PLACE_CHECK:
        arm_fl_place_check();
        return;
    case ARM_SEQ_PLACE_APPROACH:
        /* 接近高度实际到位停稳后才下探；400ms不是深行程已经完成的证据。 */
        /* 到站首件精对完→持料等任务层切环停稳再下放；
         * 等待期间不重发轴目标（伸缩总线让给四轮闭环），也不计本相位下放超时。 */
        if (s_fl_place_wait != 0u) {
            if (s_fl_shift_after != 0u) { return; }
            s_fl_place_wait = 0u;
            s_seq.lift      = s_seq_work_contact - ARM_SEQ_PLACE_GAP;
            s_seq.t_phase_ms = now;
        } else
        if (arm_seq_elapsed(ARM_SEQ_WORK_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) {
            Dbg_Printf("[SEQ] abort lift timeout\r\n");
            s_seq.phase = ARM_SEQ_IDLE;
        }
        /* 到接近高度立即下发末段 PLACE，去掉 400ms 死等和完全停死门 */
        else if (arm_seq_lift_reached(s_seq_work_contact - ARM_SEQ_PLACE_GAP,
                                      ARM_SEQ_TOP_TOL_P)) { arm_seq_enter(ARM_SEQ_PLACE); }
        break;
    case ARM_SEQ_PLACE:
        if (arm_seq_elapsed(ARM_SEQ_WORK_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) {
            Dbg_Printf("[SEQ] place lift tmo -> release\r\n");
            arm_seq_enter(ARM_SEQ_RELEASE);
        }
        else if (arm_seq_lift_reached(s_seq_work_contact, ARM_SEQ_TOP_TOL_P) &&
                 arm_seq_lift_stopped()) { s_seq.t_place_contact_ms = HAL_GetTick(); arm_seq_enter(ARM_SEQ_RELEASE); }
        break;
    case ARM_SEQ_RELEASE:
        if (arm_seq_elapsed(ARM_SEQ_RELEASE_MS)) {
            s_seq.tt_holding = 0u;
            /* 放稳松爪即 15 秒窗终点。一段汇总：total=对齐完成→松爪；
             * still=对齐完成时底盘已静止时长（真实静止口径，不重置计时）；
             * pick/swing/obs/contact/drop=五段耗时，和=total（0=该段未走，如非 PRECISION_PLACE）。 */
            s_seq.t_release_done_ms = HAL_GetTick();
            {
                const uint32_t align_ms = (s_seq.t_align_done_ms != 0u) ? s_seq.t_align_done_ms : s_seq.t_phase_ms;
                const uint32_t still_ms = (s_seq.t_chassis_still_ms != 0u) ? s_seq.t_chassis_still_ms : align_ms;
                const uint32_t pick_ms  = (s_seq.t_pick_done_ms != 0u) ? s_seq.t_pick_done_ms : align_ms;
                const uint32_t swing_ms = (s_seq.t_swing_done_ms != 0u) ? s_seq.t_swing_done_ms : pick_ms;
                const uint32_t obs_ms   = (s_seq.t_obs254_ms != 0u) ? s_seq.t_obs254_ms : swing_ms;
                const uint32_t contact_ms = (s_seq.t_place_contact_ms != 0u) ? s_seq.t_place_contact_ms : obs_ms;
                Dbg_Printf("[SEQ] t15 total=%lums still=%lums\r\n",
                           (unsigned long)(s_seq.t_release_done_ms - align_ms),
                           (unsigned long)(align_ms - still_ms));
                Dbg_Printf("[SEQ] t15 seg pick=%lums swing=%lums obs=%lums\r\n",
                           (unsigned long)(pick_ms - align_ms),
                           (unsigned long)(swing_ms - pick_ms),
                           (unsigned long)(obs_ms - swing_ms));
                Dbg_Printf("[SEQ] t15 seg contact=%lums drop=%lums\r\n",
                           (unsigned long)(contact_ms - obs_ms),
                           (unsigned long)(s_seq.t_release_done_ms - contact_ms));
            }
            arm_seq_enter(ARM_SEQ_CLEAR);
        }
        break;
    case ARM_SEQ_CLEAR:
        /* 此处不回转，直接升到既定观察高度，不再先升顶再折返。 */
        if (arm_seq_elapsed(ARM_SEQ_WORK_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) { s_seq.phase = ARM_SEQ_IDLE; Dbg_Printf("[SEQ] abort observe timeout\r\n"); }
        else if (arm_seq_lift_reached(s_seq_ring_observe_lift, ARM_SEQ_TOP_TOL_P)) {
            /* 放置/码垛放完直接衔接下一槽：
             * 跳 RETURN/HOME_APPROACH 回槽，直接 place_only_finish→下一槽 PRE_SWING。
             * 非place_only 单件放取仍 REOBSERVE 取回。 */
            if (s_place_only_mode) { arm_seq_place_only_finish(); }
            else { arm_seq_enter(ARM_SEQ_REOBSERVE); }
        }
        break;
    case ARM_SEQ_REOBSERVE:
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) { s_seq.phase = ARM_SEQ_IDLE; Dbg_Printf("[SEQ] abort observe timeout\r\n"); }
        else if (arm_seq_lift_reached(s_seq_ring_observe_lift, ARM_SEQ_TOP_TOL_P) &&
                 arm_seq_lift_stopped()) { arm_seq_enter(ARM_SEQ_RESERVO); }
        break;
    /* 取回对料颜色跟任务走：用本件任务色 s_seq_tt_color，不固定环色。 */
    case ARM_SEQ_RESERVO: arm_seq_servo(JETLINK_TASK_MATERIAL, 1u,
                                        s_seq_tt_color, 0u); break;
    case ARM_SEQ_REDESCEND:
        if (arm_seq_elapsed(ARM_SEQ_WORK_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) { Dbg_Printf("[SEQ] abort lift timeout\r\n"); s_seq.phase = ARM_SEQ_IDLE; }
        else if (s_fl_redesc_fast) {
            if (arm_seq_lift_reached(s_seq.lift, ARM_SEQ_TOP_TOL_P)) {
                s_fl_redesc_fast = 0u;
                s_seq.lift = s_seq_work_contact + ARM_SEQ_WORK_PICK_EXTRA;   /* 末段 27mm 慢档 */
            }
        }
        else if (arm_seq_lift_reached(s_seq.lift, ARM_SEQ_TOP_TOL_P) &&
                 arm_seq_lift_stopped()) { arm_seq_enter(ARM_SEQ_REGRAB); }
        break;
    case ARM_SEQ_REGRAB:
        if (arm_seq_elapsed(ARM_SEQ_GRIP_MS)) { arm_seq_enter(ARM_SEQ_RELIFT); }
        break;
    case ARM_SEQ_RELIFT:
        /* B回缩、A外伸，均与抬升并行。以当段目标和真实停稳推进。
         * 夹住抬离到回转高度即启动底盘并行走向下一任务环（取回并行）。 */
        if (arm_seq_elapsed(ARM_SEQ_WORK_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) { Dbg_Printf("[SEQ] abort relift timeout\r\n"); s_seq.phase = ARM_SEQ_IDLE; }
        else if (arm_seq_lift_reached(s_seq_swing_lift, ARM_SEQ_SWING_GATE_TOL_P) &&
                 arm_seq_lift_stopped() &&
                 arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) &&
                 arm_seq_tele_stopped()) {
            arm_seq_overlap_begin();
            arm_seq_enter(ARM_SEQ_RETURN);
        }
        break;
    case ARM_SEQ_RETURN_EXTEND:
        /* θ先结束时，升降已恢复持位，伸缩走完外伸才反向回槽。 */
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) {
            Dbg_Printf("[SEQ] abort return extend timeout\r\n");
            s_seq.phase = ARM_SEQ_IDLE;
        } else if (arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) && arm_seq_tele_stopped()) {
            arm_seq_enter(ARM_SEQ_HOME_APPROACH);
        }
        break;
    case ARM_SEQ_HOME_APPROACH:
        /* 落槽前确认伸缩已到槽位停稳，升降处于回转高度；底盘并行移动
         * （取回重叠）未停稳释放前不进落槽下探（X42 落槽运动不与底盘轮并发）。 */
        arm_seq_overlap_tick();
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) {
            Dbg_Printf("[SEQ] abort home approach timeout\r\n");
            if (s_seq.overlap_state != 0u) {
                Motion_LocalFollowStop(true); (void)Motion_LocalFollowRelease();
                s_seq.overlap_state = 0u;
            }
            s_seq.phase = ARM_SEQ_IDLE;
        } else if (s_seq.overlap_state == 0u &&
                   arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) &&
                   arm_seq_tele_stopped() &&
                   arm_seq_lift_reached(s_seq_swing_lift, ARM_SEQ_TOP_TOL_P) &&
                   arm_seq_lift_stopped()) {
            /* 码垛放置即停：空爪回车槽到位即完成/衔接下层，
             * 不做 HOME_PLACE 降爪进槽+HOME_CLEAR 升顶的多余停车升降。 */
            if (s_place_only_mode && s_seq.tt_holding == 0u) { arm_seq_place_only_finish(); }
            else { arm_seq_enter(ARM_SEQ_HOME_PLACE); }
        }
        break;
    case ARM_SEQ_HOME_PLACE:
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) { Dbg_Printf("[SEQ] abort lift timeout\r\n"); s_seq.phase = ARM_SEQ_IDLE; }
        else if (arm_seq_lift_reached(s_seq_src_contact, ARM_SEQ_TOP_TOL_P) &&
                 arm_seq_lift_stopped()) { arm_seq_enter(ARM_SEQ_HOME_RELEASE); }
        break;
    case ARM_SEQ_HOME_RELEASE:
        if (arm_seq_elapsed(ARM_SEQ_RELEASE_MS)) {
            s_seq.tt_holding = 0u;
            if (s_seq.tt_leg) {
                s_seq.tt_placed = 1u;
                /* B腿账：合爪→入槽松爪一段耗时（A 的 t15 五段口径不含 B，不混用）。 */
                Dbg_Printf("[SEQ] B pick->slot=%lums errs=%u\r\n",
                           (unsigned long)(HAL_GetTick() - s_seq.t_pick_done_ms),
                           (unsigned)s_seq.send_errs);
            }
            arm_seq_enter(ARM_SEQ_HOME_CLEAR);
        }
        break;
    case ARM_SEQ_HOME_CLEAR:
        /* 重叠并发移动收尾驱动（正常在 RETURN/HOME_APPROACH 已完成；此处兜底）。 */
        arm_seq_overlap_tick();
        if (arm_seq_elapsed(ARM_SEQ_LIFT_MS + ARM_SEQ_TOP_WAIT_MS)) {
            Dbg_Printf("[SEQ] abort lift timeout\r\n");
            if (s_seq.overlap_state != 0u) {
                Motion_LocalFollowStop(true); (void)Motion_LocalFollowRelease(); s_seq.overlap_state = 0u;
            }
            s_seq.phase = ARM_SEQ_IDLE;
        }
        else if (arm_seq_lift_reached(s_seq.lift, ARM_SEQ_TOP_TOL_P) &&
                 s_seq.overlap_state == 0u) {
            s_seq.phase = ARM_SEQ_DONE;
            /* ovlpfail=1 表示本件并行失败（已退顺序取回）；回槽成功不掩盖并行失败。 */
            Dbg_Printf("[SEQ] done errs=%u ovlpfail=%u\r\n",
                       (unsigned)s_seq.send_errs, (unsigned)s_seq.overlap_failed);
            if (s_seq.home_then_pick &&
                (uint8_t)(s_retrieve_batch_cur + 1u) < s_retrieve_batch_total) {
                /* 批量取回全闭环：环N→槽N 完同拍接环N+1→槽N+1，
                 * 色序来自任务逐件传 s_seq_tt_color，不回idle不释放视觉。 */
                s_retrieve_batch_cur++;
                s_seq_source_slot = (uint8_t)(s_retrieve_batch_cur + 1u);
                s_seq_target_ring = (uint8_t)(s_retrieve_batch_cur + 1u);
                s_seq_tt_color = s_retrieve_colors[s_retrieve_batch_cur];
                s_item_overlap_next_mm = arm_seq_retrieve_overlap_mm();   /* 末件=0不并行 */
                Dbg_Printf("[SEQ] retrieve batch next ring=%u slot=%u color=%u\r\n",
                           (unsigned)s_seq_target_ring, (unsigned)s_seq_source_slot,
                           (unsigned)s_seq_tt_color);
                if (!Arm_BenchSeqStartWorkPick()) {
                    s_retrieve_batch_total = 0u;
                    (void)JetLink_SendVisionMode(JETLINK_VMODE_IDLE);
                    s_seq.phase = ARM_SEQ_IDLE;
                }
            } else if (s_seq_tt_queue_n > 0u &&
                (uint8_t)(s_seq_tt_queue_idx + 1u) < s_seq_tt_queue_n) {
                /* 连续闭环：放完一色同拍立即衔接下一色，不回idle、不释放视觉。 */
                s_seq_tt_queue_idx++;
                Arm_BenchSeqSetTtColor(s_seq_tt_queue[s_seq_tt_queue_idx]);
                if (!Arm_BenchSeqStartTurntable()) {
                    /* 衔接失败兜底：释放视觉回idle清队列，避免卡DONE持claim。 */
                    if (s_seq.tt_leg) { arm_seq_tt_claim_vision(false); }
                    (void)JetLink_SendVisionMode(JETLINK_VMODE_IDLE);
                    s_seq_tt_queue_n = 0u;
                    s_seq.phase = ARM_SEQ_IDLE;
                }
            } else {
                if (s_seq.tt_leg) { arm_seq_tt_claim_vision(false); }
                (void)JetLink_SendVisionMode(JETLINK_VMODE_IDLE);   /* 整批跑完让视觉回 idle */
                s_seq_tt_queue_n = 0u;
                s_retrieve_batch_total = 0u;
            }
        }
        break;
    default:
        return;
    }
    if (s_seq.phase == ARM_SEQ_IDLE) { arm_seq_tt_finish_failed(); }
    const uint32_t send_ms = HAL_GetTick();
    if (s_seq.phase != ARM_SEQ_DONE && s_seq.phase != ARM_SEQ_IDLE &&
        (uint32_t)(send_ms - s_seq.t_hold_ms) >= ARM_SEQ_HOLD_MS) {
        arm_seq_send_axes();       /* XAUT：每拍重发绝对目标，单帧丢了下一拍补 */
        s_seq.t_hold_ms = send_ms;
    }
}
