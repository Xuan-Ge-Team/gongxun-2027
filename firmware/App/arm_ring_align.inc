/* ------------------------------------------------------------------
 * 整车对环与三环参考
 * arm_seq_chassis_align（底盘对环）、arm_seq_reference（253 三环参考）。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/*  整车对环一拍：与 PRE_SERVO 同一请求节奏/新鲜帧门/死区判据；
 * 差异只在执行器——像素误差折算成底盘前后/左右平移（阻塞 Motion_Move，
 * mission.c 同款先例），臂三轴不发任何目标，伸缩保持 PRE_APPROACH 设定的
 * 最远外伸、θ 保持扫码侧。视觉失效（超时/坏帧）与底盘失败（MotionStatus）
 * 都沿原接口中止流程，不绕过互锁。 */
/* 对环完成：记账+冻结环侧姿态+接下一相位。底盘真实静止（Motion_Move 返回即停）。
 * 目标可见直接对正、或遮挡邻环对正后沿环排平移到位，共用此完成口。 */
static void arm_seq_chassis_align_complete(void)
{
    s_seq.t_align_done_ms = HAL_GetTick();
    Dbg_Printf("[SEQ] chassis aligned\r\n");
    if (s_place_only_mode && !s_seq.ring_start) {
        /* 固定环侧姿态供回车/持料返回复用；跳过臂伺服也必须记账。 */
        s_seq.dst_th = s_seq.th;
        s_seq.dst_tele = s_seq.tele;
    }
    /* 对环全靠底盘（CHASSIS_ALIGN，塔吊固定）。简洁复用已验单件时序：
     * place_only 对环后直接 PRE_LIFT→夹料→放置，跳 ref253/254（持料遮环且多余严门）。
     * ring_start(sq=w) 仍 ref253 采参考；非place_only 单件放取走 PRE_SERVO。
     * 取回(home_then_pick)：底盘粗对环料芯后接 REOBSERVE→reservo 塔吊精调夹取。 */
    if (s_seq.home_then_pick) {
        /* 已对准工位的取回件切到位直接下探夹取，不再对料心（RESERVO）。
         * 环侧下探开度原在 RESERVO 入口设置，这里补上防折爪。 */
        if (s_fl_align_skip != 0u) {
            arm_seq_grip_us(ARM_SEQ_GRIP_RING_OPEN);
            arm_seq_enter(ARM_SEQ_REDESCEND);
            return;
        }
        arm_seq_enter(ARM_SEQ_REOBSERVE);
    } else {
        /* 一层放环接入 253 空爪参考→254 持料放置精调；二层码垛目标环被一层料覆盖，直进 PRE_LIFT。
         * 同站已对准的后续件（align_skip）不再 253/254，回槽取料后沿用修正角直接下放 */
        arm_seq_enter((s_fl_align_skip == 0u &&
                       (s_seq.ring_start || (s_place_only_mode && s_fl_place_stack_color == 0u)))
                          ? ARM_SEQ_REF_253
                          : (s_place_only_mode ? ARM_SEQ_PRE_LIFT : ARM_SEQ_PRE_SERVO));
    }
}

/* 码垛到站首件先对环（环好评稳）再对二层料心。环段走完（收敛或 6s 放行）即切
 * 料心段并重开对环窗；环段走完就算本工位"对过一次"（后续件直接切环放）。true=已切段。 */
static bool arm_fl_stack_ring_stage_done(void)
{
    if (s_fl_stack_mat_color == 0u) { return false; }
    s_fl_place_stack_color = s_fl_stack_mat_color;
    s_fl_stack_mat_color   = 0u;
    arm_seq_enter(ARM_SEQ_CHASSIS_ALIGN);
    s_fl_align_ok      = 1u;   /* 必须在重进之后置位：CHASSIS_ALIGN 入口会清本标志 */
    s_fl_align_latched = 1u;
    return true;
}

static void arm_seq_chassis_align(void)
{
    const uint32_t now = HAL_GetTick();
    const bool align_mat = (s_fl_place_stack_color >= 1u && s_fl_place_stack_color <= 6u);
    const int32_t aim_dx = align_mat ? s_fl_aim_stack_dx : s_fl_aim_floor_dx;
    const int32_t aim_dy = align_mat ? s_fl_aim_stack_dy : s_fl_aim_floor_dy;

    /*  先推完连续速度事务的停车与释放，再切换相位/放行 */
    if (s_fl_align_lf_owned >= 2u) {
        Motion_LocalFollowTick(now);
        if (Motion_LocalFollowRelease()) {
            const uint8_t kind = s_fl_align_lf_owned;
            s_fl_align_lf_owned = 0u;
            s_seq.t_chassis_still_ms = now;
            if (kind == 3u) {
                if (arm_fl_stack_ring_stage_done()) { return; }
                arm_seq_chassis_align_complete();
                return;
            }
            if (kind == 2u) {
                arm_seq_chassis_align_complete();
                return;
            }
            s_fl_align_use_step = 1u;
        }
        if (s_fl_align_lf_owned != 0u) { return; }
    }
    if (s_fl_align_lf_owned == 1u) {
        Motion_LocalFollowTick(now);
        MotionLocalFollowSnapshot_t lfs;
        if (Motion_LocalFollowGetSnapshot(&lfs) &&
            lfs.follow.first_error != MOTION_FOLLOW_E_NONE) {
            Dbg_Printf("[SEQ] align lf fe=%d -> step\r\n", (int)lfs.follow.first_error);
            Motion_LocalFollowStop(true);
            s_fl_align_lf_owned = 4u;
            return;
        }
    }

    /*  未收到合格图先短等 1.2s（先切降阈值重试再失败）；收到首帧才启动 6s 计时，超时严禁盲放 */
    if (s_fl_align_first_ms == 0u) {
        if ((uint32_t)(now - s_seq.t_servo_ms) >= FIELD_ALIGN_NOFRAME_MS) {
            if (s_fl_align_relaxed == 0u && !align_mat) {
                s_fl_align_relaxed = 1u;
                s_seq.t_servo_ms   = now;
                s_seq.req_out      = false;
                if (s_fl_align_lf_owned == 1u) {
                    (void)Motion_LocalFollowSetVelocity(0.0f, 0.0f, now + 300u);
                }
                Dbg_Printf("[SEQ] align noframe -> relax p=11\r\n");
            } else {
                arm_fl_fail_place("align_noframe");
                return;
            }
        }
    } else if ((uint32_t)(now - s_fl_align_first_ms) > FIELD_VISION_ALIGN_SOFT_MS) {
        if (s_fl_align_relaxed == 0u && !align_mat) {
            s_fl_align_relaxed  = 1u;
            s_fl_align_first_ms = now - (FIELD_VISION_ALIGN_SOFT_MS - 1500u);
            s_seq.req_out       = false;
            if (s_fl_align_lf_owned == 1u) {
                (void)Motion_LocalFollowSetVelocity(0.0f, 0.0f, now + 300u);
            }
            Dbg_Printf("[SEQ] align cap -> relax p=11\r\n");
            return;
        }
        arm_fl_fail_place("align_cap");
        return;
    }

    if (s_seq.req_out && (uint32_t)(now - s_seq.t_req_ms) > ARM_SEQ_REQ_TTL_MS) {
        s_seq.req_out = false;
    }
    if (!s_seq.req_out && (uint32_t)(now - s_seq.t_req_ms) >= ARM_SEQ_REQ_GAP_MS) {
        JetLinkRequestParams_t rp;
        memset(&rp, 0, sizeof(rp));
        if (align_mat) {
            rp.vision_task  = JETLINK_TASK_MATERIAL;
            rp.target_class = s_fl_place_stack_color;
        } else {
            rp.vision_task  = JETLINK_TASK_RING;
            rp.target_class = s_seq_target_ring;
        }
        rp.target_index = 0u;
        rp.output_frame = JETLINK_FRAME_BODY;
        rp.profile_id   = (!align_mat && s_fl_align_relaxed != 0u) ? 11u : 1u;
        rp.deadline_ms  = 500u;
        if (JetLink_SendRequest(&rp)) {
            s_seq.req_out = true;
            s_seq.req_seq = JetLink_GetPendingReqSeq();
        }
        s_seq.t_req_ms = now;
    }

    /*  死区内静止保持满 500ms 即收敛完成 */
    if (s_fl_align_hold_ms != 0u) {
        if ((uint32_t)(now - s_seq.last_tick) > 350u) {
            s_fl_align_hold_ms = 0u;
        } else if ((uint32_t)(now - s_fl_align_hold_ms) >= FIELD_ALIGN_HOLD_MS) {
            s_fl_align_ok      = 1u;
            s_fl_align_latched = 1u;
            if (s_fl_align_lf_owned == 1u) {
                Motion_LocalFollowStop(false);
                if (Motion_LocalFollowRelease()) {
                    s_fl_align_lf_owned = 0u;
                    s_seq.t_chassis_still_ms = now;
                } else {
                    s_fl_align_lf_owned = (s_fl_stack_mat_color != 0u) ? 3u : 2u;
                    return;
                }
            }
            if (arm_fl_stack_ring_stage_done()) { return; }
            arm_seq_chassis_align_complete();
            return;
        }
    }

    JetLinkVisionResult_t vr;
    uint16_t seq = 0u;
    uint32_t tick = 0u;
    if (!JetLink_GetLastVision(&vr, &seq, &tick) || tick == s_seq.last_tick) {
        if (s_fl_align_lf_owned == 1u && s_seq.last_tick != 0u &&
            (uint32_t)(now - s_seq.last_tick) > 250u) {
            (void)Motion_LocalFollowSetVelocity(0.0f, 0.0f, now + 200u);
        }
        return;
    }
    s_seq.last_tick = tick;

    const uint32_t expose = tick - vr.frame_age_ms;
    if ((int32_t)(expose - s_seq.t_servo_ms) < 0) { return; }
    if (s_fl_align_use_step != 0u && s_fl_align_lf_owned == 0u &&
        s_seq.t_chassis_still_ms != 0u &&
        ((uint32_t)(now - s_seq.t_chassis_still_ms) < 150u ||
         (int32_t)(tick - s_seq.t_chassis_still_ms) < 80)) {
        return;
    }

    FieldVisionObs_t obs;
    if (FieldLink_GetVisionObs(&obs)) { arm_fl_update_ring_calib(obs.ring_pitch_px); }

    const uint32_t now_rx = HAL_GetTick();
    const uint32_t rx_age = (now_rx >= tick) ? (now_rx - tick) : 0u;
    if (rx_age > 500u || vr.frame_age_ms > 500u ||
        vr.status != JETLINK_ST_SUCCESS ||
        vr.coord_mode != JETLINK_COORD_PIXEL_CENTER ||
        vr.align_stage == 253u || vr.align_stage == 254u ||
        (align_mat ? (vr.align_stage != 1u || vr.detected_class != s_fl_place_stack_color)
                   : (vr.detected_class < 1u || vr.detected_class > 3u))) {
        s_seq.good = 0u;
        s_fl_align_hold_ms = 0u;
        if (s_fl_align_lf_owned == 1u) {
            (void)Motion_LocalFollowSetVelocity(0.0f, 0.0f, now + 200u);
        }
        return;
    }

    /*  3环高置信(stage==3)与刚入站未进近区时不按单环距误杀大偏差；入近区后仍防单环误标跳变 */
    const int32_t pitch = (s_seq_ring_pitch_px > 0) ? s_seq_ring_pitch_px : 150;
    const bool high_conf_3ring = (!align_mat && vr.align_stage == 3u);
    if (!align_mat && vr.detected_class == s_seq_target_ring) {
        if (!high_conf_3ring && (s_fl_align_near != 0u || s_fl_align_skip != 0u) &&
            s_seq_ring_pitch_px > 0 && labs(vr.dx - aim_dx) > s_seq_ring_pitch_px) {
            s_seq.good = 0u;
            s_fl_align_hold_ms = 0u;
            return;
        }
        if (labs(vr.dx - aim_dx) < pitch / 2) {
            s_fl_align_near = 1u;
        }
    }

    int32_t raw_dx = vr.dx;
    const int32_t raw_dy = vr.dy;
    const bool target_seen = align_mat ? (vr.detected_class == s_fl_place_stack_color)
                                       : (vr.detected_class == s_seq_target_ring);
    if (!target_seen) {
        if (!align_mat && s_seq_ring_pitch_px > 0 && !s_fl_align_near) {
            raw_dx += ((int32_t)s_seq_target_ring - (int32_t)vr.detected_class) * pitch;
        } else {
            s_seq.good = 0u;
            s_fl_align_hold_ms = 0u;
            if (s_fl_align_lf_owned == 1u) {
                (void)Motion_LocalFollowSetVelocity(0.0f, 0.0f, now + 200u);
            }
            return;
        }
    }

    const int32_t dx = raw_dx - aim_dx;
    const int32_t dy = raw_dy - aim_dy;
    if (s_fl_align_first_ms == 0u) {
        s_fl_align_first_ms = now;
    }

    const int32_t adb = (s_seq.chassis_tight || align_mat)
                            ? ARM_SEQ_DEADBAND_PX_RETRIEVE
                            : FIELD_FLOOR_DEADBAND_PX;
    if (target_seen && dx > -adb && dx < adb && dy > -adb && dy < adb) {
        if (s_fl_align_lf_owned == 1u) {
            (void)Motion_LocalFollowSetVelocity(0.0f, 0.0f, now + 300u);
        }
        if (s_fl_align_hold_ms == 0u) {
            s_fl_align_hold_ms = now;
        }
        if ((uint32_t)(now - s_fl_align_hold_ms) >= FIELD_ALIGN_HOLD_MS) {
            s_fl_align_ok      = 1u;
            s_fl_align_latched = 1u;
            if (s_fl_align_lf_owned == 1u) {
                Motion_LocalFollowStop(false);
                if (Motion_LocalFollowRelease()) {
                    s_fl_align_lf_owned = 0u;
                    s_seq.t_chassis_still_ms = now;
                } else {
                    s_fl_align_lf_owned = (s_fl_stack_mat_color != 0u) ? 3u : 2u;
                    return;
                }
            }
            if (arm_fl_stack_ring_stage_done()) { return; }
            arm_seq_chassis_align_complete();
        }
        return;
    }

    s_fl_align_hold_ms = 0u;
    s_seq.good = 0u;

    /*  XAUT 连续比例速度伺服 v = Kp * err（复用 arm_fl_calc_chassis_vel）+ 2Hz 轨迹日志 */
    float vf = 0.0f, vl = 0.0f;
    arm_fl_calc_chassis_vel(dx, dy, adb, !target_seen, FIELD_ALIGN_SERVO_VMIN_MM_S, &vf, &vl);
    if (s_fl_srv_log_ms == 0u || (uint32_t)(now - s_fl_srv_log_ms) >= 500u) {
        s_fl_srv_log_ms = now;
        Dbg_Printf("[SEQ] servo dx=%ld dy=%ld vf=%ld vl=%ld\r\n",
                   (long)dx, (long)dy, (long)lroundf(vf), (long)lroundf(vl));
    }

    if (s_fl_align_use_step == 0u) {
        if (s_fl_align_lf_owned == 0u && Motion_LocalFollowBegin(now + 15000u)) {
            s_fl_align_lf_owned = 1u;
        }
        if (s_fl_align_lf_owned == 1u) {
            (void)Motion_LocalFollowSetVelocity(vf, vl, now + 350u);
            return;
        }
        s_fl_align_use_step = 1u;
    }

    if ((uint32_t)(now - s_seq.t_step_ms) < ARM_SEQ_STEP_MS) { return; }
    float lat = s_seq_chassis_glat * (float)dy;
    float fwd = s_seq_chassis_gfwd * (float)dx;
    arm_fl_align_damp_apply(dx, dy, &fwd, &lat);
    const float step = ARM_SEQ_CHASSIS_COARSE_MM;
    if (lat >  step) { lat =  step; }
    if (lat < -step) { lat = -step; }
    if (fwd >  step) { fwd =  step; }
    if (fwd < -step) { fwd = -step; }
    if (lat == 0.0f && fwd == 0.0f) { return; }
    const MotionStatus_t st = Motion_Move(fwd, lat, ARM_SEQ_CHASSIS_VEL);
    s_seq.t_step_ms = HAL_GetTick();
    s_seq.req_out   = false;
    if (st != MOTION_OK) {
        Dbg_Printf("[SEQ] chassis move retry st=%d\r\n", (int)st);
    } else {
        s_seq.t_chassis_still_ms = s_seq.t_step_ms;
    }
}

/* 253：空爪同帧三工位建参考。只认本请求序号的新鲜 SUCCESS；失败重发新序号，
 * 超过 ARM_SEQ_REF_MAX_MS 停在观察位，不进入抓取。 */
static void arm_seq_reference(void)
{
    const uint32_t now = HAL_GetTick();
    /* 与 arm_seq_servo 同语义：离线期间不累计 253 重试窗，已耗在线时长保留。 */
    const bool vision_ok = arm_seq_vision_ok(now);
    if (vision_ok) { s_seq.vision_wait_ms += now - s_seq.t_vision_ms; }
    s_seq.t_vision_ms = now;
    if ((uint32_t)(now - s_seq.t_phase_ms) > ARM_SEQ_REF_MAX_MS) {
        if (s_place_only_mode && !s_seq.ring_start && s_fl_align_latched != 0u) {
            /*  底盘对环已真收敛，253 超时不再直接丢料，交后续复核(先修再核)把关 */
            Dbg_Printf("[SEQ] ref253 tmo -> place check (align_ok)\r\n");
            s_seq.ref253_valid = 0u;
            arm_seq_enter(ARM_SEQ_PRE_LIFT);
            return;
        }
        arm_fl_fail_place("ref253_tmo");
        return;
        Dbg_Printf("[SEQ] ref253 timeout, abort\r\n");
        s_seq.phase = ARM_SEQ_IDLE;
        return;
    }
    if (!vision_ok && (uint32_t)(now - s_seq.t_offlog_ms) >= 500u) {
        s_seq.t_offlog_ms = now;
        Dbg_Printf("[SEQ] vision offline, wait\r\n");
    }
    if (s_seq.req_out && (uint32_t)(now - s_seq.t_req_ms) > ARM_SEQ_REQ_TTL_MS) {
        s_seq.req_out = false;
    }
    if (!s_seq.req_out && (uint32_t)(now - s_seq.t_req_ms) >= ARM_SEQ_REQ_GAP_MS) {
        JetLinkRequestParams_t rp;
        memset(&rp, 0, sizeof(rp));
        rp.vision_task  = JETLINK_TASK_RING;
        rp.target_class = s_seq_target_ring;
        rp.target_index = 0u;
        rp.output_frame = JETLINK_FRAME_BODY;
        rp.profile_id   = 253u;
        rp.deadline_ms  = 500u;
        if (JetLink_SendRequest(&rp)) {
            s_seq.req_out = true;
            s_seq.req_seq = JetLink_GetPendingReqSeq();
        }
        s_seq.t_req_ms = now;
    }
    JetLinkVisionResult_t vr;
    uint16_t seq = 0u;
    uint32_t tick = 0u;
    if (!JetLink_GetLastVision(&vr, &seq, &tick) || tick == s_seq.last_tick) { return; }
    s_seq.last_tick = tick;
    Dbg_Printf("[VS] st=%u cls=%u dx=%ld dy=%ld\r\n",
               (unsigned)vr.status, (unsigned)vr.detected_class,
               (long)vr.dx, (long)vr.dy);
    {
        const uint32_t now_rx = HAL_GetTick();
        const uint32_t rx_age = (now_rx >= tick) ? (now_rx - tick) : 0u;
        if (rx_age > 500u || vr.frame_age_ms > 500u ||
            vr.status != JETLINK_ST_SUCCESS ||
            vr.coord_mode != JETLINK_COORD_PIXEL_CENTER ||
            vr.align_stage != 253u ||
            vr.detected_class != s_seq_target_ring) {
            return;
        }
    }
    Dbg_Printf("[SEQ] ref253 ok\r\n");
    s_seq.ref253_valid = 1u;
    if (s_seq.ring_start) {
        /* sq=w 环侧起步：参考到手即停在观察位（lift 已在 24000 且停稳），
         * 253/254/采样全在当前帧坐标系，不回槽、不回转。 */
        s_seq.phase = ARM_SEQ_IDLE;
        Dbg_Printf("[SEQ] ring-start ready: hold at observe, send sq=v\r\n");
        return;
    }
    arm_seq_enter(ARM_SEQ_PRE_LIFT);
}
