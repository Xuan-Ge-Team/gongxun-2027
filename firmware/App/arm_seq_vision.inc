/* ------------------------------------------------------------------
 * 视觉伺服：请求回帧、停稳判定、对中
 * arm_seq_vision_poll / arm_seq_servo 以及回转停稳、读数跟上的判定。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

static bool arm_seq_theta_reached(void);

/* 暂无可用图像：HB 离线，或 HB 在线但相机健康位被清。
 * 相机掉线后 HB 仍可能在线，只看 HB 会漏掉，伺服窗会在守护恢复前耗尽。 */
static bool arm_seq_vision_ok(uint32_t now)
{
    JetLinkHeartbeat_t hb;
    return JetLink_GetHb(&hb) && JetLink_GetHbOnline(now) != 0 &&
           (hb.health_flags & JETLINK_HBFLAG_BUS) != 0u;
}

/* 视觉伺服一拍：发请求 → 拿最新一帧像素误差 → 算增量 → 重发绝对目标。
 * task/profile/target_class/target_index 由相位给定：profile=1 对环/取回，
 * 254 为持料放置（用放置域 M）；253 走独立的 arm_seq_reference()。 */
/* 视觉请求/回帧公共段（PRE_SERVO/OBSERVE_SERVO/RESERVO/254 伺服与转盘观察共用）：
 * 离线不计时、已耗在线时长保留，请求照发恢复即接上；
 * 请求节奏 REQ_GAP/TTL；按**接收时刻**取新帧不按 sequence（按序号去重会把 10Hz
 * 回帧滤成 2Hz）；回帧必须属于当前请求且新于 300ms。
 * 返回 true=本拍有一帧新合格回帧；超时预算由各调用者自判（伺服20s/TT 60s）。 */
static bool arm_seq_vision_poll(uint8_t task, uint8_t profile, uint8_t target_class,
                                uint8_t target_index, uint32_t now,
                                JetLinkVisionResult_t *vr, uint16_t *seq, uint32_t *tick)
{
    const bool vision_ok = arm_seq_vision_ok(now);
    if (vision_ok) { s_seq.vision_wait_ms += now - s_seq.t_vision_ms; }
    s_seq.t_vision_ms = now;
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
        rp.vision_task  = task;
        rp.target_class = target_class;
        rp.target_index = target_index;
        rp.output_frame = JETLINK_FRAME_BODY;
        rp.profile_id   = profile;
        rp.deadline_ms  = 500u;
        if (JetLink_SendRequest(&rp)) {
            s_seq.req_out = true;
            s_seq.req_seq = JetLink_GetPendingReqSeq();
        }
        s_seq.t_req_ms = now;
    }
    if (!JetLink_GetLastVision(vr, seq, tick) || *tick == s_seq.last_tick) { return false; }
    s_seq.last_tick = *tick;
    /* XAUT 极简无锁视觉收帧：砍掉跨时钟 frame_age>=since_ready 拒收门与假 req_seq RPC 锁；
     * 只要 0x02 最新帧新鲜 (<=500ms)、检出目标且颜色匹配即直接消费，移动后仅留 150ms 稳像。 */
    if (profile == ARM_SEQ_TT_PROFILE && s_seq.phase != ARM_SEQ_TT_TOUCH &&
        (uint32_t)(now - s_seq.t_step_ms) < 150u) {
        return false;
    }
    const bool any_material = profile == ARM_SEQ_TT_PROFILE && target_class == 0u;
    const bool class_ok = any_material
        ? (vr->detected_class == 1u || vr->detected_class == 2u || vr->detected_class == 4u)
        : vr->detected_class == target_class;
    const uint32_t now_rx = HAL_GetTick();
    const uint32_t rx_age = (now_rx >= *tick) ? (now_rx - *tick) : 0u;
    const bool stage_ok = (profile == 254u)
        ? (vr->align_stage == 254u)
        : (vr->align_stage != 253u && vr->align_stage != 254u);
    const bool accept = (rx_age <= 500u) && (vr->frame_age_ms <= 500u) &&
        (vr->status == JETLINK_ST_SUCCESS) &&
        (vr->coord_mode == JETLINK_COORD_PIXEL_CENTER) && stage_ok && class_ok;
    if (!accept) {
        s_seq.good = 0u;
        if (profile == ARM_SEQ_TT_PROFILE) {
            if (s_seq.phase != ARM_SEQ_TT_TOUCH) {
                s_seq.tt_win_n = s_seq.tt_stable = 0u;
            }
            s_seq.tt_reason = ARM_SEQ_TT_WAIT_FRAME;
        }
        if ((uint32_t)(now_rx - s_fl_vs_rej_ms) >= 1000u) {
            s_fl_vs_rej_ms = now_rx;
            Dbg_Printf("[VS] rej s=%u c=%u/%u r=%u a=%u\r\n",
                       (unsigned)vr->status, (unsigned)vr->detected_class,
                       (unsigned)target_class, (unsigned)rx_age,
                       (unsigned)vr->frame_age_ms);
        }
        return false;
    }
    if (profile == ARM_SEQ_TT_PROFILE && s_seq.tt_frame_class != 0u &&
        s_seq.tt_frame_class != vr->detected_class) {
        s_seq.good = s_seq.tt_stable = s_seq.tt_win_n = s_seq.tt_win_head = 0u;
    }
    if (profile == ARM_SEQ_TT_PROFILE) { s_seq.tt_frame_class = vr->detected_class; }
    return true;
}

/* 254 每步"停稳后取新图"的滤波拖尾等待：车上视觉是"3帧中值+EMA(0.45)"（field_brain _MedianEMA），
 * 一步 θ 后读数还要拖 3~5 帧才到真值（@2.5fps 约 1.2s）。 */
#define ARM_FL_THETA_STILL_DEG 0.45f  /* 254 单步 ~2° 时必须收窄停稳窗，防未转完即计入停稳 */
#define ARM_FL_FIT_EMA_FLUSH_MS 180u  /* 13Hz 下等 2~3 帧冲刷 _MedianEMA(win=3)，禁复用旧步同一像素 */
#define ARM_FL_FIT_AGREE_PX  3       /* 相邻两停稳帧互差不超过此值 = 读数已跟上 */
#define ARM_FL_FIT_TAIL_MS   1200u   /* 最迟放行，不至于等满 6s 软上限 */

/* 回转落窗并停稳（两份不同反馈都在 ±ARM_FL_THETA_STILL_DEG 窗内且跨 ARM_SEQ_SWING_STABLE_MS）：
 * 仅在首次跨过停稳门槛时锁存 s_fl_settled_ms，确保视觉消费晚于真正停稳后的曝光帧。 */
static bool arm_fl_theta_still(void)
{
    DmFeedbackSnapshot_t fb;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid || !fb.generation ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(fb.theta_deg)) {
        s_fl_still_valid    = 0u;
        s_fl_settled_ms     = 0u;
        s_fl_still_same_cnt = 0u;
        return false;
    }
    const float err = fabsf(fb.theta_deg - (float)s_seq.th / 100.0f);
    /* 在 0.45° 窄窗之外，增加“±2° 粗窗内连续 3 帧反馈角度变化 <0.05°”兜底停稳判定（克服静摩擦卡停）。 */
    bool coarse_still = false;
    if (err <= FIELD_STILL_COARSE_DEG) {
        if (s_fl_still_last_gen != 0u && fb.generation != s_fl_still_last_gen) {
            if (fabsf(fb.theta_deg - s_fl_still_last_th) < 0.05f) {
                if (s_fl_still_same_cnt < FIELD_STILL_SAME_N) { s_fl_still_same_cnt++; }
            } else {
                s_fl_still_same_cnt = 0u;
            }
            s_fl_still_last_th  = fb.theta_deg;
            s_fl_still_last_gen = fb.generation;
        } else if (s_fl_still_last_gen == 0u) {
            s_fl_still_last_th  = fb.theta_deg;
            s_fl_still_last_gen = fb.generation;
        }
        coarse_still = (s_fl_still_same_cnt >= FIELD_STILL_SAME_N);
    } else {
        s_fl_still_same_cnt = 0u;
        s_fl_still_last_gen = 0u;
    }
    if (err > ARM_FL_THETA_STILL_DEG && !coarse_still) {
        s_fl_still_valid = 0u;
        s_fl_settled_ms  = 0u;
        return false;
    }
    if (!s_fl_still_valid) {
        s_fl_still_valid       = 1u;
        s_fl_still_ms          = fb.sampled_ms;
        s_fl_settled_ms        = 0u;
        s_fl_fit_prev_valid    = 0u;
        return false;
    }
    if ((uint32_t)(fb.sampled_ms - s_fl_still_ms) >= ARM_SEQ_SWING_STABLE_MS &&
        (uint32_t)(fb.sampled_ms - s_fl_still_ms) < 0x80000000u) {
        if (s_fl_settled_ms == 0u) { s_fl_settled_ms = fb.sampled_ms; }
        return true;
    }
    return false;
}

/* 停稳并冲刷完车上滤波窗口后的帧互差 ≤ARM_FL_FIT_AGREE_PX 才算读数已跟上；expose=该帧曝光时刻。 */
static bool arm_fl_fit_settled(uint32_t expose, int32_t dx, int32_t dy)
{
    if ((uint32_t)(expose - s_fl_still_ms) >= ARM_FL_FIT_TAIL_MS) { return true; }
    if (s_fl_settled_ms == 0u || (int32_t)(expose - s_fl_settled_ms) < 0 ||
        (uint32_t)(expose - s_fl_settled_ms) < ARM_FL_FIT_EMA_FLUSH_MS) {
        return false;
    }
    const bool ok = (s_fl_fit_prev_valid != 0u) &&
                    labs(dx - s_fl_fit_dx) <= ARM_FL_FIT_AGREE_PX &&
                    labs(dy - s_fl_fit_dy) <= ARM_FL_FIT_AGREE_PX;
    s_fl_fit_dx         = dx;
    s_fl_fit_dy         = dy;
    s_fl_fit_prev_valid = 1u;
    return ok;
}

/* 持料已到工作侧、即将下放：254 收口修正交任务层记入工作侧偏置；任务层若请求"精对完持料
 * 切环"（s_fl_shift_after），进入持料等待，等它切完停稳再下放。 */
static void arm_fl_place_ready(bool via254)
{
    if (via254 || s_fl_shift_after != 0u) {
        s_fl_fine_acc     = via254 ? s_seq.fine_th_acc : 0;
        s_fl_fine_pending = 1u;
    }
    s_fl_place_wait = s_fl_shift_after;
}

static void arm_seq_servo(uint8_t task, uint8_t profile, uint8_t target_class,
                          uint8_t target_index)
{
    const uint32_t now = HAL_GetTick();
    JetLinkVisionResult_t vr;
    uint16_t seq = 0u;
    uint32_t tick = 0u;
    const uint8_t poll_prof = (s_seq.phase == ARM_SEQ_PLACE_SERVO && s_fl_servo_relaxed != 0u) ? 250u : profile;
    const bool got = arm_seq_vision_poll(task, poll_prof, target_class, target_index,
                                         now, &vr, &seq, &tick);
    FieldVisionObs_t obs;
    if (FieldLink_GetVisionObs(&obs)) { arm_fl_update_ring_calib(obs.ring_pitch_px); }
    if (s_seq.phase == ARM_SEQ_PLACE_SERVO && !s_fl_servo_relaxed && !got &&
        (uint32_t)(now - s_seq.t_phase_ms) >= 2500u &&
        (uint32_t)(now - s_seq.t_step_ms) >= 2500u) {
        s_fl_servo_relaxed = 1u;
        s_seq.req_out = false;
        Dbg_Printf("[SEQ] 254 relax profile=250\r\n");
    }
    if ((uint32_t)(now - s_seq.t_phase_ms) >= FIELD_VISION_ALIGN_SOFT_MS) {
        if (s_seq.phase == ARM_SEQ_PLACE_SERVO) {
            if (s_fl_servo_relaxed == 0u) {
                s_fl_servo_relaxed = 1u;
                s_seq.t_phase_ms = now - 3500u;
                s_seq.req_out = false;
                Dbg_Printf("[SEQ] 254 cap -> relax 250\r\n");
                return;
            }
            if (s_place_only_mode && s_fl_align_latched != 0u && s_fl_place_check_en != 0u) {
                /*  底盘对环已真收敛，254 超时恢复对齐时 θ 并交放前复核(含连续纠偏)兜底 */
                s_seq.th         -= s_seq.fine_th_acc;
                s_seq.fine_th_acc = 0;
                arm_fl_place_ready(false);
                Dbg_Printf("[SEQ] 254 cap -> place check (align_ok)\r\n");
                arm_seq_enter(ARM_SEQ_PLACE_CHECK);
                return;
            }
            arm_fl_fail_place("place_servo_cap");
            return;
        }
        if ((uint32_t)(now - s_seq.t_phase_ms) >= FIELD_VISION_ALIGN_SOFT_MS + 2500u) {
            arm_fl_fail_place("servo_hard_tmo");
            return;
        }
        /* 比赛软上限（6s）：取料/回退相待机构已停稳即按当前最准位推进 */
        if (arm_seq_theta_reached() &&
            arm_seq_lift_reached(s_seq.lift, ARM_SEQ_TOP_TOL_P) &&
            arm_seq_lift_stopped()) {
            Dbg_Printf("[SEQ] servo cap -> proceed\r\n");
            if (s_seq.phase == ARM_SEQ_PRE_SERVO) {
                s_seq.dst_th = s_seq.th; s_seq.dst_tele = s_seq.tele;
                s_seq.t_align_done_ms = now;
                arm_seq_enter(ARM_SEQ_REF_253);
            } else if (s_seq.phase == ARM_SEQ_OBSERVE_SERVO) {
                s_seq.src_th = s_seq.th;
                s_seq.src_tele = s_seq.tele + ARM_SEQ_PICK_TELE_BIAS_P;
                arm_seq_enter(ARM_SEQ_DESCEND);
            } else {
                arm_seq_enter(ARM_SEQ_REDESCEND);
            }
        }
        return;
    }
    if (s_seq.phase == ARM_SEQ_PLACE_SERVO) {
        /* 每一步都必须同时满足（臂还在转、图还是旧的就不能算下一步）：
         * (a) 回转落窗并停稳；
         * (b) 只认停稳之后曝光的帧——帧身份=接收 tick：现场链 0x02 无帧号，FieldLink 每收一帧写
         *     rx_tick_ms=当时 HAL tick，经 JetLink_GetLastVision 的 tick 带出，
         *     曝光时刻=tick−frame_age_ms，必晚于上一步所用帧；
         * (c) 读数已走过车上滤波拖尾。
         * 停稳计时每拍维护；未停稳的拍不消费画面（poll 已按接收 tick 去重，同帧不会算第二步）。 */
        const bool still = arm_fl_theta_still();
        if (!still || !got) { return; }
        const uint32_t expose = tick - vr.frame_age_ms;
        if ((int32_t)(expose - s_fl_still_ms) < 0) { return; }
        if (!arm_fl_fit_settled(expose, vr.dx, vr.dy)) { return; }
    }
    if (!got) { return; }
    if (s_seq.phase == ARM_SEQ_RESERVO) {
        vr.dx -= s_fl_aim_floor_dx;   /* 取回对料心：对到夹爪实际所在点 */
        vr.dy -= s_fl_aim_floor_dy;
    }
    if (profile == 254u && s_seq_m_place[0][0] == 0.0f && s_seq_m_place[0][1] == 0.0f &&
        s_seq_m_place[1][0] == 0.0f && s_seq_m_place[1][1] == 0.0f) {
        /* 零矩阵是采样占位，即使一帧碰巧进死区也不能当成精放校准完成。 */
        if (!s_seq.place_m_warned) {
            Dbg_Printf("[SEQ] place M uncalibrated, hold for sampling\r\n");
            s_seq.place_m_warned = 1u;
        }
        s_seq.good = 0u;
        return;
    }
    if ((uint32_t)(now - s_seq.t_step_ms) < ARM_SEQ_STEP_MS) { return; }
    /* 三种完成窗独立，避免调环侧参数同时放宽抓料或持料放置精度。 */
    const int32_t dead_px = (s_seq.phase == ARM_SEQ_RESERVO)
                                ? ARM_SEQ_DEADBAND_PX_RETRIEVE   /* 环侧取回±3px，料心对夹爪心两向都准 */
                                : (s_seq.phase == ARM_SEQ_OBSERVE_SERVO)
                                    ? ARM_SEQ_DEADBAND_PX_PICK   /* 槽侧取料±8px不变 */
                                    : (profile == 254u ? ARM_SEQ_DEADBAND_PX_PLACE
                                                       : ARM_SEQ_DEADBAND_PX_RING);
    const bool pick_window = s_seq.phase == ARM_SEQ_OBSERVE_SERVO ||
                             s_seq.phase == ARM_SEQ_RESERVO;
    /* 取料死区按 <=8px 判定；整像素边界不能因严格<8 在 tele=0 处永久循环。
     * 仅取料放宽，粗对环和 254 精放仍用严格窗口。 */
    /* 254 在 work_fine 冻结伸缩(dtl=0)，仅控 θ 收敛切向 dx；持料高度差造成的恒定径向
     * dy（实测 -15px）无法靠 θ 消除，不能卡死 dy 门槛。 */
    const bool centered = (s_seq.phase == ARM_SEQ_PLACE_SERVO)
        ? (vr.dx > -dead_px && vr.dx < dead_px)
        : (pick_window
            ? (vr.dx >= -dead_px && vr.dx <= dead_px &&
               vr.dy >= -dead_px && vr.dy <= dead_px)
            : (vr.dx > -dead_px && vr.dx < dead_px &&
               vr.dy > -dead_px && vr.dy < dead_px));
    if (centered) {
        if (s_seq.good < ARM_SEQ_GOOD_N) { ++s_seq.good; }
        const bool th_ok = arm_seq_theta_reached() ||
                           (s_seq.phase == ARM_SEQ_PLACE_SERVO && arm_fl_theta_still());
        if (s_seq.good >= ARM_SEQ_GOOD_N && th_ok) {
            /* 位置落入容差窗时轴可能仍在运动；接下降前核实伸缩停稳、升降
             * 仍保持观察位。直接复用现有查询与本段计时，不另加状态或等待窗。 */
            if ((profile == 254u || s_seq.phase == ARM_SEQ_OBSERVE_SERVO ||
                 s_seq.phase == ARM_SEQ_RESERVO) &&
                (!arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) ||
                 !arm_seq_tele_stopped() ||
                 !arm_seq_lift_reached(s_seq.lift, ARM_SEQ_TOP_TOL_P) ||
                 !arm_seq_lift_stopped())) {
                return;
            }
            Dbg_Printf("[SEQ] centered\r\n");
            if (s_seq.phase == ARM_SEQ_PRE_SERVO) {
                s_seq.dst_th = s_seq.th; s_seq.dst_tele = s_seq.tele;
                s_seq.t_align_done_ms = now;   /* 臂路径对齐完成（覆盖底盘路径值=最终确认） */
                arm_seq_enter(ARM_SEQ_REF_253);
            } else if (s_seq.phase == ARM_SEQ_PLACE_SERVO) {
                s_seq.t_obs254_ms = now;       /* 持料 254 对心完成 */
                arm_fl_place_ready(true);      /* 累计修正交任务层沿用 */
                arm_seq_enter((s_fl_place_check_en != 0u && s_fl_place_chk_done == 0u)
                                  ? ARM_SEQ_PLACE_CHECK : ARM_SEQ_PLACE_APPROACH);
            } else if (s_seq.phase == ARM_SEQ_OBSERVE_SERVO) {
                /* 对齐 PRE_SERVO 记 dst 的先例：源端记账 = 已过 θ/tele 到位门的
                 * 修正位，SWING/RETURN 与采样记账以它为基准（取料也要视觉微调；
                 * th/tele 是命令账，门过即反馈已核）。tele 记账加固定外偏置
                 * （机械零位漂移后修正位偏内，取 50p≈1.4mm）。 */
                s_seq.src_th = s_seq.th;
                s_seq.src_tele = s_seq.tele + ARM_SEQ_PICK_TELE_BIAS_P;
                arm_seq_enter(ARM_SEQ_DESCEND);
            } else {
                arm_seq_enter(ARM_SEQ_REDESCEND);
            }
        }
        return;
    }
    s_seq.good = 0u;
    /* 取回料心精对：环心粗对已在 CHASSIS_ALIGN 完成；这里底盘精校准料心两轴短步微调
     * 收到±3px。只对料心不回对环心——料在环里可能偏心，回对环心修不动料dy会乒乓。
     * 单步修正<1mm（底盘分辨率极限）才落下方达妙θ精修。
     * 只走超出死区的余量（瞄准死区边缘而非中心）：全增益整步在小误差时过冲死区形成极限环；
     * 按余量步进对增益失配稳健，落点即在死区邻域。 */
    if (s_seq.phase == ARM_SEQ_RESERVO && arm_seq_chassis_cfg_valid()) {
        const int32_t db = ARM_SEQ_DEADBAND_PX_RETRIEVE;
        const int32_t dx_ex = vr.dx - (vr.dx > db ? db : (vr.dx < -db ? -db : vr.dx));
        const int32_t dy_ex = vr.dy - (vr.dy > db ? db : (vr.dy < -db ? -db : vr.dy));
        float fwd = s_seq_chassis_gfwd * (float)dx_ex;
        float lat = s_seq_chassis_glat * (float)dy_ex;
        if (fwd >  30.0f) { fwd =  30.0f; }
        if (fwd < -30.0f) { fwd = -30.0f; }
        if (lat >  30.0f) { lat =  30.0f; }
        if (lat < -30.0f) { lat = -30.0f; }
        /* 底盘步幅 <1mm（底盘分辨率极限）时交下方达妙 θ 精修；
         * 若 >=1mm 由底盘走；仅纵向单独超死区且 <1mm 时补 1.2mm 最小横移（因 tele 冻结在 3600）。 */
        if (hypotf(fwd, lat) >= 1.0f) {
            const int32_t fwd10 = (int32_t)lroundf(fwd * 10.0f);
            const int32_t lat10 = (int32_t)lroundf(lat * 10.0f);
            Dbg_Printf("[SEQ] reservo fine fwd=%ld.%ld lat=%ld.%ld\r\n",
                       (long)(fwd10 / 10), (long)(fwd10 % 10),
                       (long)(lat10 / 10), (long)(lat10 % 10));
            const MotionStatus_t st = Motion_Move(fwd, lat, ARM_SEQ_CHASSIS_VEL);
            s_seq.t_step_ms = HAL_GetTick();
            if (st != MOTION_OK) {
                Dbg_Printf("[SEQ] reservo fine retry st=%d\r\n", (int)st);
            }
            return;
        }
        if (dx_ex == 0 && dy_ex != 0) {
            const float step_lat = (dy_ex > 0 ? 1.2f : -1.2f) *
                                   (s_seq_chassis_glat >= 0.0f ? 1.0f : -1.0f);
            const MotionStatus_t st = Motion_Move(0.0f, step_lat, ARM_SEQ_CHASSIS_VEL);
            s_seq.t_step_ms = HAL_GetTick();
            if (st != MOTION_OK) {
                Dbg_Printf("[SEQ] reservo fine retry st=%d\r\n", (int)st);
            }
            return;
        }
        /* 单步 <1mm 且存在横向/联合残差：落下方 M 矩阵达妙 θ 精修 */
    }
    const float (*m)[2] = s_seq_m;
    /* 槽侧取料与环侧取回位姿不同：槽侧 M 已标定则 OBSERVE_SERVO 专属消费；
     * 未标定（全零）回退源端 M 并一次性告警，不静默共用。 */
    if (s_seq.phase == ARM_SEQ_OBSERVE_SERVO) {
        if (s_seq_m_slot[0][0] != 0.0f || s_seq_m_slot[0][1] != 0.0f ||
            s_seq_m_slot[1][0] != 0.0f || s_seq_m_slot[1][1] != 0.0f) {
            m = s_seq_m_slot;
        } else if (!s_seq.slot_m_warned) {
            s_seq.slot_m_warned = 1u;
            Dbg_Printf("[SEQ] slot M uncalibrated, using source M\r\n");
        }
    }
    if (profile == 254u) { m = s_seq_m_place; }
    /* 一轴一个钳位：某轴饱和不许压扁另一轴的修正量。
     * （单一 scale 因子会让"dy 饱和"顺带把 θ 修正缩成 1/10，表现为 dx 越调越大。） */

    float th = 100.0f * (m[0][0] * (float)vr.dx + m[0][1] * (float)vr.dy);
    if (profile == 254u) {
        /* work_fine 冻结 dtl=0：只用 m[0][0]*vr.dx 避免不可控径向 dy(-15px) 通过交叉项长期偏置 θ；
         * 并加符号翻转半衰阻尼，2~3 拍收敛而不振荡至 6s 上限。 */
        if ((s_fl_place_prev_dx > 0 && vr.dx < 0) || (s_fl_place_prev_dx < 0 && vr.dx > 0)) {
            s_fl_place_damp *= 0.5f;
            if (s_fl_place_damp < 0.35f) { s_fl_place_damp = 0.35f; }
        }
        s_fl_place_prev_dx = vr.dx;
        th = 100.0f * m[0][0] * (float)vr.dx * (0.80f * s_fl_place_damp);
    }
    float tl = m[1][0] * (float)vr.dx + m[1][1] * (float)vr.dy;
    if (th >  ARM_SEQ_CLAMP_TH_CDEG) { th =  ARM_SEQ_CLAMP_TH_CDEG; }
    if (th < -ARM_SEQ_CLAMP_TH_CDEG) { th = -ARM_SEQ_CLAMP_TH_CDEG; }
    if (tl >  ARM_SEQ_CLAMP_TELE_P)  { tl =  ARM_SEQ_CLAMP_TELE_P; }
    if (tl < -ARM_SEQ_CLAMP_TELE_P)  { tl = -ARM_SEQ_CLAMP_TELE_P; }
    int32_t dth = (int32_t)lroundf(th);
    int32_t dtl = (int32_t)lroundf(tl);
    /* 工作区精调（取回RESERVO/放置254）：伸缩保持最外工作位不动，θ单步钳位之外再限
     * 相对观察基准的累计偏转；超界二维残差交底盘补对，不靠θ连续小步跨环。
     * tele 项在此冻结，θ累计受限，不宣称单θ已闭合二维。 */
    const bool work_fine = (s_seq.phase == ARM_SEQ_RESERVO
                            || s_seq.phase == ARM_SEQ_PLACE_SERVO
                           );
    if (work_fine) {
        dtl = 0;   /* tele 保持最外工作位 */
        if (s_seq_fine_th_limit > 0) {
            const int32_t acc = s_seq.fine_th_acc + dth;
            if (acc >  s_seq_fine_th_limit) { dth =  s_seq_fine_th_limit - s_seq.fine_th_acc; }
            if (acc < -s_seq_fine_th_limit) { dth = -s_seq_fine_th_limit - s_seq.fine_th_acc; }
        }
        s_seq.fine_th_acc += dth;
    }
    s_seq.th   += dth;
    s_seq.tele += dtl;
    if (profile == 254u && dth != 0) {
        s_fl_still_valid = 0u;
        s_fl_settled_ms  = 0u;
        s_fl_fit_prev_valid = 0u;
    }
    /* 本轮伸缩0是内侧回零点，旧上电坐标的−1200不能再用。 */
    if (s_seq.tele < 0) { s_seq.tele = 0; }
    if (s_seq.tele > ARM_SEQ_TELE_MAX) { s_seq.tele = ARM_SEQ_TELE_MAX; }
    s_seq.t_step_ms = now;
    Dbg_Printf("[SEQ] fit dth=%ld dtele=%ld acc=%ld\r\n", (long)dth, (long)dtl,
               (long)s_seq.fine_th_acc);
    Dbg_Printf("[SEQ]   th=%ld tele=%ld\r\n", (long)s_seq.th, (long)s_seq.tele);
}
