/* ------------------------------------------------------------------
 * 放前复核与底盘过冲阻尼
 * arm_fl_place_check（下放前复核）和 arm_fl_align_damp_*（对环步幅的过冲自阻尼）。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

static void arm_seq_tt_push(const JetLinkVisionResult_t *vr, uint32_t tick);

/* 同色连续观测的稳定后缀：至少3帧/200ms、总摆幅≤2px。
 * 600ms修正节拍不是驻停时长；超过既有300ms新鲜界的断帧也不能充作停稳时间。 */
static bool arm_seq_tt_parked(void)
{
    /* XAUT 极简驻停判据：连续 2 帧同色偏移 ≤ FIELD_TT_STABLE_SPAN_PX 即认驻停，
     * 既避开转盘运动中乱追，又永不因相机细微抖动卡死。 */
    if (s_seq.tt_win_n < 2u) { return false; }
    const uint8_t i1 = (uint8_t)((s_seq.tt_win_head + ARM_SEQ_TT_WIN_N - 1u) % ARM_SEQ_TT_WIN_N);
    const uint8_t i0 = (uint8_t)((s_seq.tt_win_head + ARM_SEQ_TT_WIN_N - 2u) % ARM_SEQ_TT_WIN_N);
    if ((uint32_t)(s_tt_win[i1].tick - s_tt_win[i0].tick) > 400u) { return false; }
    return labs((int32_t)s_tt_win[i1].dx - (int32_t)s_tt_win[i0].dx) <= ARM_SEQ_TT_STABLE_SPAN_PX &&
           labs((int32_t)s_tt_win[i1].dy - (int32_t)s_tt_win[i0].dy) <= ARM_SEQ_TT_STABLE_SPAN_PX;
}

/* 间歇转盘只在同料驻停后按当前误差修车；离场轨迹含盘转位移，
 * 不能把缺失半趟的最近点当底盘偏差。 */
/* 跨步对中与底盘增益单轴过冲自阻尼（仅 FIELD_LIGHT：连续两步符号翻转 ⇒ 该轴步幅折半，
 * 无论相机高度/停车距离变化 2 倍，至多 1 次过冲即自衰减收敛，不再形成极限环）。 */
static int32_t  s_fl_align_prev_dx;
static int32_t  s_fl_align_prev_dy;
static float    s_fl_align_fwd_damp = 1.0f;
static float    s_fl_align_lat_damp = 1.0f;
static uint32_t s_fl_align_first_ms;
static uint8_t  s_fl_align_near;
static uint8_t  s_fl_align_use_step;
static int16_t  s_fl_tt_best_dx;
static int16_t  s_fl_tt_best_dy;
static uint8_t  s_fl_tt_best_valid;

static void arm_fl_align_damp_reset(void)
{
    s_fl_align_prev_dx  = 0;
    s_fl_align_prev_dy  = 0;
    s_fl_align_fwd_damp = 1.0f;
    s_fl_align_lat_damp = 1.0f;
    s_fl_align_first_ms = 0u;
    s_fl_align_near     = 0u;
    s_fl_align_use_step = 0u;
    s_fl_tt_best_dx     = 0;
    s_fl_tt_best_dy     = 0;
    s_fl_tt_best_valid  = 0u;
}

static void arm_fl_place_check(void)
{
    const uint32_t now = HAL_GetTick();
    if (s_fl_place_wait != 0u) {
        if (s_fl_shift_after != 0u) { return; }
        s_fl_place_wait       = 0u;
        s_seq.t_phase_ms      = now;
        s_fl_chk_settle_t0_ms = now;
        s_fl_chk_first_ms     = 0u;
        s_fl_chk_skip_cnt     = 0u;
        s_fl_chk_prev_valid   = 0u;
        s_fl_chk_prev_dx      = 0;
        s_fl_chk_prev_dy      = 0;
        s_seq.good            = 0u;
        s_seq.req_out         = false;
        (void)JetLink_SendVisionMode(s_fl_place_ref_is_mat ? JETLINK_VMODE_MAT : JETLINK_VMODE_RING);
    }
    if (s_fl_chk_settle_t0_ms == 0u) { s_fl_chk_settle_t0_ms = s_seq.t_phase_ms; }
    if (!s_fl_place_check_en || s_fl_place_ref_ring < 1u || s_fl_place_ref_ring > 3u) {
        s_fl_place_chk_done = 1u;
        arm_seq_enter(ARM_SEQ_PLACE_APPROACH);
        return;
    }

    /*  推进连续纠偏停车/释放事务后再切 PLACE_APPROACH */
    if (s_fl_align_lf_owned >= 2u) {
        Motion_LocalFollowTick(now);
        if (Motion_LocalFollowRelease()) {
            const uint8_t kind = s_fl_align_lf_owned;
            s_fl_align_lf_owned = 0u;
            s_seq.t_chassis_still_ms = now;
            if (kind == 5u) {
                Dbg_Printf("[SEQ] place check aligned\r\n");
                s_fl_place_chk_done = 1u;
                arm_seq_enter(ARM_SEQ_PLACE_APPROACH);
                return;
            }
            s_fl_place_chk_corr = 2u;   /* follow 异常退回离散步进兜底 */
        }
        if (s_fl_align_lf_owned != 0u) { return; }
    }
    if (s_fl_align_lf_owned == 1u) {
        Motion_LocalFollowTick(now);
        MotionLocalFollowSnapshot_t lfs;
        if (Motion_LocalFollowGetSnapshot(&lfs) &&
            lfs.follow.first_error != MOTION_FOLLOW_E_NONE) {
            Dbg_Printf("[SEQ] chk lf fe=%d -> step\r\n", (int)lfs.follow.first_error);
            Motion_LocalFollowStop(true);
            s_fl_align_lf_owned = 4u;
            return;
        }
    }

    /*  放宽档1.5s从停稳结束后/首有效帧起算；4s无帧兜底仍从进相位起算 */
    const uint32_t t_relax0 = (s_fl_chk_first_ms != 0u)
        ? s_fl_chk_first_ms : (s_fl_chk_settle_t0_ms + FIELD_PLACE_CHECK_SETTLE_MS);
    if ((int32_t)(now - t_relax0) >= 1500 && s_fl_place_chk_relaxed == 0u &&
        s_fl_place_chk_corr == 0u) {
        s_fl_place_chk_relaxed = 1u;
        s_seq.req_out          = false;
        Dbg_Printf("[SEQ] place check relax p=12\r\n");
    }
    const uint32_t t_budget0 = (s_fl_chk_first_ms != 0u) ? s_fl_chk_first_ms : s_fl_chk_settle_t0_ms;
    if ((uint32_t)(now - t_budget0) >= FIELD_PLACE_CHECK_TMO_MS) {
        arm_fl_fail_place(s_fl_chk_first_ms != 0u ? "place_chk_tmo" : "place_chk_noframe");
        return;
    }

    if (s_seq.req_out && (uint32_t)(now - s_seq.t_req_ms) > ARM_SEQ_REQ_TTL_MS) {
        s_seq.req_out = false;
    }
    if (!s_seq.req_out && (uint32_t)(now - s_seq.t_req_ms) >= ARM_SEQ_REQ_GAP_MS) {
        JetLinkRequestParams_t rp;
        memset(&rp, 0, sizeof(rp));
        rp.vision_task  = s_fl_place_ref_is_mat ? JETLINK_TASK_MATERIAL : JETLINK_TASK_RING;
        rp.target_class = s_fl_place_ref_is_mat ? s_fl_place_mat_color : s_seq_target_ring;
        rp.target_index = s_fl_place_ref_is_mat
            ? (uint8_t)(3 + (int)s_fl_place_ref_ring - (int)s_seq_target_ring)
            : s_fl_place_ref_ring;
        rp.output_frame = JETLINK_FRAME_BODY;
        rp.profile_id   = s_fl_place_chk_relaxed ? 12u : 2u;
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
    if (!JetLink_GetLastVision(&vr, &seq, &tick) || tick == s_seq.last_tick) {
        if (s_seq.last_tick != 0u && (uint32_t)(now - s_seq.last_tick) > 350u) {
            s_seq.good         = 0u;
            s_fl_align_hold_ms = 0u;
        }
        if (s_fl_align_lf_owned == 1u && s_seq.last_tick != 0u &&
            (uint32_t)(now - s_seq.last_tick) > 250u) {
            (void)Motion_LocalFollowSetVelocity(0.0f, 0.0f, now + 200u);
        }
        return;
    }
    s_seq.last_tick = tick;
    const uint32_t expose = tick - vr.frame_age_ms;
    if ((int32_t)(expose - (s_fl_chk_settle_t0_ms + FIELD_PLACE_CHECK_SETTLE_MS)) < 0) {
        return;
    }
    const uint32_t rx_age = (now >= tick) ? (now - tick) : 0u;
    if (rx_age > 500u || vr.frame_age_ms > 500u ||
        vr.status != JETLINK_ST_SUCCESS ||
        vr.coord_mode != JETLINK_COORD_PIXEL_CENTER ||
        (s_fl_place_ref_is_mat
             ? (vr.align_stage != 1u || vr.detected_class != s_fl_place_mat_color)
             : (vr.align_stage != 2u || vr.detected_class != s_fl_place_ref_ring))) {
        s_seq.good          = 0u;
        s_fl_align_hold_ms  = 0u;
        s_fl_chk_prev_valid = 0u;
        if (s_fl_align_lf_owned == 1u) {
            (void)Motion_LocalFollowSetVelocity(0.0f, 0.0f, now + 200u);
        }
        return;
    }
    if (s_fl_chk_skip_cnt < FIELD_PLACE_CHECK_SKIP_FRAMES) {
        s_fl_chk_skip_cnt++;
        return;
    }
    if (s_fl_chk_first_ms == 0u) { s_fl_chk_first_ms = now; }

    FieldVisionObs_t obs;
    const int32_t pitch =
        (FieldLink_GetVisionObs(&obs) && obs.valid &&
         obs.ring_pitch_px >= 60u && obs.ring_pitch_px <= 260u)
            ? (int32_t)obs.ring_pitch_px
            : ((s_seq_ring_pitch_px > 0) ? s_seq_ring_pitch_px : 150);
    const int32_t exp_dx = s_fl_aim_floor_dx +
        ((int32_t)s_fl_place_ref_ring - (int32_t)s_seq_target_ring) * pitch;
    const int32_t exp_dy = s_fl_aim_floor_dy;
    const int32_t edx = vr.dx - exp_dx;
    const int32_t edy = vr.dy - exp_dy;

    /* 料顶参照防单帧跳变: 连续两帧互差超 ±10px 直接丢弃并停发纠偏 */
    if (s_fl_place_ref_is_mat != 0u) {
        if (s_fl_chk_prev_valid == 0u) {
            s_fl_chk_prev_dx    = edx;
            s_fl_chk_prev_dy    = edy;
            s_fl_chk_prev_valid = 1u;
            return;
        }
        const int32_t diff_x = labs(edx - s_fl_chk_prev_dx);
        const int32_t diff_y = labs(edy - s_fl_chk_prev_dy);
        s_fl_chk_prev_dx = edx;
        s_fl_chk_prev_dy = edy;
        if (diff_x > FIELD_PLACE_CHECK_MAT_DIFF_PX || diff_y > FIELD_PLACE_CHECK_MAT_DIFF_PX) {
            s_seq.good         = 0u;
            s_fl_align_hold_ms = 0u;
            if (s_fl_align_lf_owned == 1u) {
                (void)Motion_LocalFollowSetVelocity(0.0f, 0.0f, now + 200u);
            }
            return;
        }
    }

    /*  偏差超 ±60px 判参照可疑，不动车直接失败退槽，防邻环误标带车大偏走 */
    if (labs(edx) > FIELD_PLACE_CHECK_MAX_ERR_PX || labs(edy) > FIELD_PLACE_CHECK_MAX_ERR_PX) {
        Dbg_Printf("[SEQ] place check oob dx=%ld dy=%ld\r\n", (long)edx, (long)edy);
        arm_fl_fail_place("place_chk_oob");
        return;
    }

    /*  ±pass_tol 内连续保持 200ms 放行，防高帧率过零两帧误放行 */
    const int32_t pass_tol = s_fl_place_ref_is_mat
        ? FIELD_PLACE_CHECK_MAT_TOL_PX : FIELD_PLACE_CHECK_TOL_PX;
    if (labs(edx) <= pass_tol && labs(edy) <= pass_tol) {
        if (s_fl_align_lf_owned == 1u) {
            (void)Motion_LocalFollowSetVelocity(0.0f, 0.0f, now + 300u);
        }
        if (s_seq.good == 0u) {
            s_seq.good         = 1u;
            s_fl_align_hold_ms = now;
            return;
        }
        if ((uint32_t)(now - s_fl_align_hold_ms) >= FIELD_PLACE_CHECK_HOLD_MS) {
            if (s_fl_align_lf_owned == 1u) {
                Motion_LocalFollowStop(false);
                if (Motion_LocalFollowRelease()) {
                    s_fl_align_lf_owned = 0u;
                    s_seq.t_chassis_still_ms = now;
                } else {
                    s_fl_align_lf_owned = 5u;
                    return;
                }
            }
            Dbg_Printf("[SEQ] place check ok r=%u(%s%u) dx=%ld dy=%ld%s\r\n",
                       (unsigned)s_fl_place_ref_ring, s_fl_place_ref_is_mat ? "m" : "r",
                       (unsigned)(s_fl_place_ref_is_mat ? s_fl_place_mat_color : s_fl_place_ref_ring),
                       (long)edx, (long)edy, s_fl_place_chk_corr ? " corr" : "");
            s_fl_place_chk_done = 1u;
            arm_seq_enter(ARM_SEQ_PLACE_APPROACH);
        }
        return;
    }

    s_seq.good         = 0u;
    s_fl_align_hold_ms = 0u;
    if (s_fl_place_chk_corr == 0u) { s_fl_place_chk_corr = 1u; }
    float vf = 0.0f, vl = 0.0f;
    arm_fl_calc_chassis_vel(edx, edy, pass_tol + 1, false, FIELD_PLACE_CHECK_VMIN_MM_S, &vf, &vl);
    if (s_fl_srv_log_ms == 0u || (uint32_t)(now - s_fl_srv_log_ms) >= 500u) {
        s_fl_srv_log_ms = now;
        Dbg_Printf("[SEQ] chk dx=%ld dy=%ld vf=%ld vl=%ld\r\n",
                   (long)edx, (long)edy, (long)lroundf(vf), (long)lroundf(vl));
    }
    if (s_fl_place_chk_corr == 1u) {
        if (s_fl_align_lf_owned == 0u && Motion_LocalFollowBegin(now + 10000u)) {
            s_fl_align_lf_owned = 1u;
        }
        if (s_fl_align_lf_owned == 1u) {
            (void)Motion_LocalFollowSetVelocity(vf, vl, now + 350u);
            return;
        }
        s_fl_place_chk_corr = 2u;
    }

    if ((uint32_t)(now - s_seq.t_step_ms) < ARM_SEQ_STEP_MS) { return; }
    float lat = s_seq_chassis_glat * (float)edy;
    float fwd = s_seq_chassis_gfwd * (float)edx;
    const float step = ARM_SEQ_CHASSIS_COARSE_MM;
    if (lat >  step) { lat =  step; }
    if (lat < -step) { lat = -step; }
    if (fwd >  step) { fwd =  step; }
    if (fwd < -step) { fwd = -step; }
    if (lat == 0.0f && fwd == 0.0f) { return; }
    if (Motion_Move(fwd, lat, ARM_SEQ_CHASSIS_VEL) == MOTION_OK) {
        s_seq.t_chassis_still_ms = HAL_GetTick();
    }
    s_seq.t_step_ms = HAL_GetTick();
    s_seq.req_out   = false;
}

static void arm_fl_align_damp_apply(int32_t dx, int32_t dy, float *fwd, float *lat)
{
    if (*fwd != 0.0f) {
        if ((s_fl_align_prev_dx > 0 && dx < 0) || (s_fl_align_prev_dx < 0 && dx > 0)) {
            s_fl_align_fwd_damp *= 0.5f;
            if (s_fl_align_fwd_damp < 0.25f) { s_fl_align_fwd_damp = 0.25f; }
        }
        *fwd *= s_fl_align_fwd_damp;
        s_fl_align_prev_dx = dx;
    } else {
        s_fl_align_prev_dx = 0;
    }
    if (*lat != 0.0f) {
        if ((s_fl_align_prev_dy > 0 && dy < 0) || (s_fl_align_prev_dy < 0 && dy > 0)) {
            s_fl_align_lat_damp *= 0.5f;
            if (s_fl_align_lat_damp < 0.25f) { s_fl_align_lat_damp = 0.25f; }
        }
        *lat *= s_fl_align_lat_damp;
        s_fl_align_prev_dy = dy;
    } else {
        s_fl_align_prev_dy = 0;
    }
}
