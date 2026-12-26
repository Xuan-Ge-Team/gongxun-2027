/* ------------------------------------------------------------------
 * 转盘取料：观察、对位、跟随
 * arm_seq_tt_watch / arm_seq_tt_align / arm_seq_tt_track_*。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

static float   s_fl_tt_net_fwd_mm;
static float   s_fl_tt_net_lat_mm;
static int32_t s_fl_tt_prev_dx = 9999;
static int32_t s_fl_tt_prev_dy = 9999;
static uint8_t s_fl_tt_wait_steps;
static uint8_t s_fl_tt_stalled;

static void arm_fl_tt_station_reset(void)
{
    s_fl_tt_net_fwd_mm = 0.0f;
    s_fl_tt_net_lat_mm = 0.0f;
    s_fl_tt_align_ok   = 0u;
}

static void arm_fl_tt_item_reset(void)
{
    s_fl_tt_prev_dx    = 9999;
    s_fl_tt_prev_dy    = 9999;
    s_fl_tt_wait_steps = 0u;
    s_fl_tt_stalled    = 0u;
}

static void arm_fl_tt_clamp_step(int32_t px, int32_t py, float *io_fwd, float *io_lat)
{
    if (s_fl_tt_prev_dx != 9999 &&
        labs(px - s_fl_tt_prev_dx) <= 3 &&
        labs(py - s_fl_tt_prev_dy) <= 3) {
        if (s_fl_tt_stalled < 255u) { s_fl_tt_stalled++; }
        if (s_fl_tt_stalled >= 1u) {
            /* 挪车一步后目标像素仍未变化（连续两帧同一不变像素），立即停挪不继续往同方向空走 */
            *io_fwd = 0.0f;
            *io_lat = 0.0f;
        }
    } else {
        s_fl_tt_stalled = 0u;
    }

    const float lat_hi = FIELD_TT_NET_LAT_POS_MAX_MM - s_fl_tt_net_lat_mm;
    const float lat_lo = -FIELD_TT_NET_LAT_NEG_MAX_MM - s_fl_tt_net_lat_mm;
    if (*io_lat > lat_hi) { *io_lat = (lat_hi > 0.0f) ? lat_hi : 0.0f; }
    if (*io_lat < lat_lo) { *io_lat = (lat_lo < 0.0f) ? lat_lo : 0.0f; }

    const float fwd_hi = FIELD_TT_NET_FWD_MAX_MM - s_fl_tt_net_fwd_mm;
    const float fwd_lo = -FIELD_TT_NET_FWD_MAX_MM - s_fl_tt_net_fwd_mm;
    if (*io_fwd > fwd_hi) { *io_fwd = (fwd_hi > 0.0f) ? fwd_hi : 0.0f; }
    if (*io_fwd < fwd_lo) { *io_fwd = (fwd_lo < 0.0f) ? fwd_lo : 0.0f; }
}

static void arm_seq_tt_align(void)
{
    const uint32_t now = HAL_GetTick();
    /* 比赛软上限（自首帧起算 6s，或单轴 180mm）：不误扣等转盘转入视野的正常空窗；
     * 一旦见料后 6s/180mm 未压进细窗，直接锁当前最准位进 TT_WAIT 并打印末帧偏差。 */
    if ((s_fl_align_first_ms != 0u &&
         (uint32_t)(now - s_fl_align_first_ms) >= FIELD_VISION_ALIGN_SOFT_MS) ||
        s_seq.tt_lat_used >= FIELD_TT_ALIGN_SOFT_MM ||
        s_seq.tt_fwd_used >= FIELD_TT_ALIGN_SOFT_MM) {
        int32_t ldx = 0, ldy = 0;
        if (s_seq.tt_win_n > 0u) {
            const uint8_t li = (uint8_t)((s_seq.tt_win_head + ARM_SEQ_TT_WIN_N - 1u) % ARM_SEQ_TT_WIN_N);
            ldx = s_tt_win[li].dx;
            ldy = s_tt_win[li].dy;
        }
        s_seq.tt_aligned = 1u;
        s_seq_tt_station_aligned = true;
        s_seq.t_align_done_ms = now;
        Dbg_Printf("[SEQ] tt align cap dx=%ld dy=%ld\r\n", (long)ldx, (long)ldy);
        arm_seq_enter(ARM_SEQ_TT_WAIT);
        return;
    }
    /* 对位超时=扇区失联计时（按 6s/圈）：盘转一圈必有近站
     * 经过（间隙≤6s），等待转回不是异常；连续20s无任何扇区内帧=盘停/料
     * 不可达/视觉失效才整轮放弃。 */
    if ((uint32_t)(now - s_seq.tt_sector_ms) > ARM_SEQ_TT_ALIGN_SECTOR_TIMEOUT_MS) {
        Dbg_Printf("[SEQ] tt align sector lost, abort\r\n");
        s_seq.tt_reason = ARM_SEQ_TT_STOP_SECTOR;
        s_seq.phase = ARM_SEQ_IDLE;
        return;
    }
    JetLinkVisionResult_t vr;
    uint16_t seq = 0u;
    uint32_t tick = 0u;
    /* 转盘对位只接收当前任务目标色，禁止用 0 误收他色物体 */
    const uint8_t align_cls = s_seq_tt_color;
    if (!arm_seq_vision_poll(JETLINK_TASK_MATERIAL, ARM_SEQ_TT_PROFILE, align_cls, 0u,
                             now, &vr, &seq, &tick)) { return; }
    if (s_fl_align_first_ms == 0u) { s_fl_align_first_ms = (now != 0u) ? now : 1u; }
    /* 全幅允许靠近（dy up to ±230px），不因预降竖向偏移而卡出 140px 窗口 */
    const bool in_band = labs(vr.dx) <= ARM_SEQ_TT_ALIGN_PX &&
                         labs(vr.dy) <= FIELD_TT_COARSE_BAND_PX;
    arm_seq_tt_push(&vr, tick);
    if (in_band) {
        s_seq.tt_sector_ms = now;
        if (!s_fl_tt_best_valid || labs(vr.dx) <= labs(s_fl_tt_best_dx)) {
            s_fl_tt_best_dx    = (int16_t)vr.dx;
            s_fl_tt_best_dy    = (int16_t)vr.dy;
            s_fl_tt_best_valid = 1u;
        }
    }
    /* 对弧用同一物料的连续中心帧；下探所需运动/驻停证据由WAIT独立建立。 */
    if (labs(vr.dx) <= ARM_SEQ_TT_ALIGN_FINE_PX && labs(vr.dy) <= ARM_SEQ_TT_ALIGN_FINE_PX) {
        s_seq.tt_reason = ARM_SEQ_TT_WAIT_COUNT;
        /* ARC_ALIGN 收敛闭环：须迭代底盘微调
         * 到细窗 FINE_PX 才 latch 对齐，而非入夹持窗20px就停（20px物理仍错位）。
         * 细窗外（含20px夹持窗内）须真实驻停才微调；抓取转动门在WAIT判。 */
        if (s_seq.good < ARM_SEQ_GOOD_N) { ++s_seq.good; }
        if (s_seq.good >= ARM_SEQ_GOOD_N) {
            s_seq.tt_aligned = 1u;
            s_seq_tt_station_aligned = true;
            s_fl_tt_align_ok = 1u;
            s_seq.t_align_done_ms = HAL_GetTick();   /* 同字段，B 行账复用 */
            Dbg_Printf("[SEQ] tt aligned dx=%ld dy=%ld\r\n", (long)vr.dx, (long)vr.dy);
            /* 对弧可用其他颜色；待抓重新发任务色请求并重建该料的运动/驻停窗。 */
            arm_seq_enter(ARM_SEQ_TT_WAIT);
            return;
        }
        return;
    }
    s_seq.good = 0u;
    s_seq.tt_reason = ARM_SEQ_TT_WAIT_WINDOW;
    const bool parked_now = arm_seq_tt_parked();
    const bool cont_pass = !parked_now && s_fl_tt_best_valid &&
        labs(s_fl_tt_best_dx) <= 65 &&
        (uint32_t)(now - s_seq.t_step_ms) >= 2000u &&
        s_fl_align_first_ms != 0u &&
        (uint32_t)(now - s_fl_align_first_ms) >= 2000u;
    if (!in_band || (!parked_now && !cont_pass) ||
        (uint32_t)(now - s_seq.t_step_ms) < ARM_SEQ_STEP_MS) {
        if ((uint32_t)(now - s_seq.tt_log_ms) >= 1000u) {
            s_seq.tt_log_ms = now;
            Dbg_Printf("[TT] aln c=%u x=%d y=%d p=%u\r\n",
                       (unsigned)vr.detected_class, (int)vr.dx, (int)vr.dy,
                       (unsigned)parked_now);
        }
        return;
    }
    const int32_t px = parked_now ? vr.dx : (int32_t)s_fl_tt_best_dx;
    const int32_t py = parked_now ? vr.dy : (int32_t)s_fl_tt_best_dy;
    Dbg_Printf("[TT] fit cls=%u dx=%ld dy=%ld parked=%u\r\n",
               (unsigned)vr.detected_class, (long)px, (long)py,
               (unsigned)parked_now);
    /* 轴配对：dx沿环排由前后修正、dy为深度由横移修正；
     * 单步钳 ARM_SEQ_TT_ALIGN_STEP_MM，单轴累计预算=ARM_SEQ_CHASSIS_STEP_MM。 */
    const float lat_rem = ARM_SEQ_CHASSIS_STEP_MM - s_seq.tt_lat_used;
    const float fwd_rem = ARM_SEQ_CHASSIS_STEP_MM - s_seq.tt_fwd_used;
    /* 细窗驱动：误差>FINE_PX 即微调（含夹持窗20px内的残余偏差），迭代到物理收敛。 */
    float lat = labs(py) > ARM_SEQ_TT_ALIGN_FINE_PX ? s_seq_tt_glat * (float)py : 0.0f;
    float fwd = labs(px) > ARM_SEQ_TT_ALIGN_FINE_PX ? s_seq_tt_gfwd * (float)px : 0.0f;
    /* XAUT 风格：单步远端放宽至 45mm 粗靠近，近端保持 25mm+过冲阻尼，叠转盘净行程/顶死防护 */
    arm_fl_align_damp_apply(px, py, &fwd, &lat);
    const float step_lim = (labs(px) > 80 || labs(py) > 80)
                         ? FIELD_TT_COARSE_STEP_MM : ARM_SEQ_TT_ALIGN_STEP_MM;
    if (lat >  step_lim) { lat =  step_lim; }
    if (lat < -step_lim) { lat = -step_lim; }
    if (fwd >  step_lim) { fwd =  step_lim; }
    if (fwd < -step_lim) { fwd = -step_lim; }
    if (labs(px) > 70 && lat > 15.0f) { lat = 15.0f; }   /* 先沿 fwd 收 X 居中，避免圆弧斜边误往转盘墙推 */
    arm_fl_tt_clamp_step(px, py, &fwd, &lat);
    if (lat == 0.0f && fwd == 0.0f) {
        if ((labs(px) <= 35 && labs(py) <= 35) || s_fl_tt_stalled >= 1u) {
            s_seq.tt_aligned = 1u;
            if (s_fl_tt_stalled == 0u) { s_seq_tt_station_aligned = true; }
            s_seq.t_align_done_ms = now;
            Dbg_Printf("[SEQ] tt align %s dx=%ld dy=%ld\r\n",
                       s_fl_tt_stalled >= 1u ? "stall" : "cap", (long)px, (long)py);
            arm_seq_enter(ARM_SEQ_TT_WAIT);
        }
        return;
    }
    (void)lat_rem; (void)fwd_rem;
    if (lat == 0.0f && fwd == 0.0f) { return; }
    const int32_t lat10 = (int32_t)lroundf(lat * 10.0f);
    const int32_t fwd10 = (int32_t)lroundf(fwd * 10.0f);
    Dbg_Printf("[SEQ] tt chassis fwd=%ld.%01ld lat=%ld.%01ld mm\r\n",
               (long)(fwd10 / 10), (long)(fwd10 % 10),
               (long)(lat10 / 10), (long)(lat10 % 10));
    s_seq.tt_lat_used += fabsf(lat);
    s_seq.tt_fwd_used += fabsf(fwd);
    const MotionStatus_t st = Motion_Move(fwd, lat, ARM_SEQ_CHASSIS_VEL);
    s_seq.t_step_ms = HAL_GetTick();
    s_seq.good = s_seq.tt_stable = 0u;
    s_seq.tt_win_n = s_seq.tt_win_head = 0u;
    s_fl_tt_best_valid = 0u;
    if (st != MOTION_OK) {
        /* 对位底盘单次返回忙/瞬时失败下拍重试（受 6s 软上限封顶） */
        Dbg_Printf("[SEQ] tt chassis retry st=%d\r\n", (int)st);
    }
    else {
        s_fl_tt_net_fwd_mm += fwd;
        s_fl_tt_net_lat_mm += lat;
        s_fl_tt_prev_dx = px;
        s_fl_tt_prev_dy = py;
    }
}

/* 最新有效同色样本入窗；不把旧帧/无框当跟随输入。 */
static void arm_seq_tt_push(const JetLinkVisionResult_t *vr, uint32_t tick)
{
    s_tt_win[s_seq.tt_win_head].tick = tick;
    s_tt_win[s_seq.tt_win_head].dx = (int16_t)vr->dx;
    s_tt_win[s_seq.tt_win_head].dy = (int16_t)vr->dy;
    s_seq.tt_win_head = (uint8_t)((s_seq.tt_win_head + 1u) % ARM_SEQ_TT_WIN_N);
    if (s_seq.tt_win_n < ARM_SEQ_TT_WIN_N) { ++s_seq.tt_win_n; }
}

/* 固定扫码侧局部跟随：dx只交底盘fwd；dy在同向tele/lat之间分配。
 * K沿现用标定，35.09沿机械比例，不套槽位M、不引入通用RAW姿态配置。
 * 仅新鲜同色图更新目标；Motion唯一owner负责连续交付和真实停车。 */
static void arm_seq_tt_track_stop(bool failed)
{
    if (s_seq.tt_track_owned) { Motion_LocalFollowStop(failed); }
}

static bool arm_seq_tt_track_snapshot(MotionLocalFollowSnapshot_t *out)
{
    if (!s_seq.tt_track_owned || !Motion_LocalFollowGetSnapshot(out)) { return false; }
    s_seq.tt_fwd_used += fmaxf(0.0f, out->fwd_used_mm - s_seq.tt_track_fwd_used);
    s_seq.tt_lat_used += fmaxf(0.0f, out->lat_used_mm - s_seq.tt_track_lat_used);
    s_seq.tt_track_fwd_used = out->fwd_used_mm;
    s_seq.tt_track_lat_used = out->lat_used_mm;
    return true;
}

static void arm_seq_tt_track_tick(void)
{
    if (!s_seq.tt_track_owned) { return; }
    MotionLocalFollowSnapshot_t snap;
    if (arm_seq_tt_track_snapshot(&snap) &&
        (s_seq.tt_fwd_used >= ARM_SEQ_CHASSIS_STEP_MM ||
         s_seq.tt_lat_used >= ARM_SEQ_CHASSIS_STEP_MM) &&
        snap.follow.phase == MOTION_FOLLOW_CLAIMED) {
        s_seq.tt_reason = ARM_SEQ_TT_STOP_BUDGET;
        s_seq.phase = ARM_SEQ_IDLE;
        arm_seq_tt_finish_failed();
    }
    Motion_LocalFollowTick(HAL_GetTick());
    if (!arm_seq_tt_track_snapshot(&snap)) { return; }
    if ((s_seq.tt_fwd_used >= ARM_SEQ_CHASSIS_STEP_MM ||
         s_seq.tt_lat_used >= ARM_SEQ_CHASSIS_STEP_MM) &&
        snap.follow.phase == MOTION_FOLLOW_CLAIMED) {
        s_seq.tt_reason = ARM_SEQ_TT_STOP_BUDGET;
        s_seq.phase = ARM_SEQ_IDLE;
        arm_seq_tt_finish_failed();
    }
    if (snap.follow.first_error != MOTION_FOLLOW_E_NONE &&
        s_seq.phase != ARM_SEQ_IDLE) {
        /* follow 证据/发送失败只停底盘（LocalFollowStop 已发起真实停车），下方 release 清 owner、
         * 保留相位；下探继续由视觉驻停+真实 lift/tele/θ 停稳门准入，不把整条抓取静默退 IDLE。
         * 留取首因（fe=5证据/4发送；rdy=0未建立ready）供实测核根因。 */
        Dbg_Printf("[TT] follow stop fe=%d rdy=%d ph=%d f=%d l=%d\r\n",
                   (int)snap.follow.first_error, (int)snap.ready,
                   (int)snap.follow.phase, (int)s_seq.tt_fwd_used, (int)s_seq.tt_lat_used);
        s_seq.tt_reason = ARM_SEQ_TT_STOP_MOTION;
    }
    if (snap.follow.physical_stopped && !snap.follow.stop_pending &&
        Motion_LocalFollowRelease()) {
        s_seq.tt_track_owned = 0u;
    }
}

/* 无框立即撤销速度，伸缩只冻结一次到真实读数；不拿最后好帧继续走。
 * 夹爪遮挡仍保留R5同次准入，和运动目标的有效期分开。 */
static void arm_seq_tt_track_pause(void)
{
    if (!s_seq.tt_track_owned) { return; }
    (void)Motion_LocalFollowSetVelocity(0.0f, 0.0f, HAL_GetTick() + ARM_SEQ_TT_FRAME_MS);
    if (s_seq.tt_track_pause != 1u) {
        int64_t raw;
        if (arm_seq_tele_read(&raw)) {
            s_seq.tele = arm_seq_counts_to_pulse(raw) - s03_tele_origin_pulse;
            s_seq.tt_track_pause = 1u;
        } else {
            /* 无实际位置不能继续旧图的伸缩目标；拍尾沿同一发送者重试停车。 */
            s_seq.tt_track_pause = 2u;
        }
    }
}

static float arm_seq_tt_limit(float value, float limit)
{
    return fmaxf(-limit, fminf(limit, value));
}


static void arm_seq_tt_watch(bool predesc_armed)
{
    const uint32_t now = HAL_GetTick();
    /* TT_WAIT 等窗墙钟硬上限：不被"目标仍在画面内"刷新（t_phase_ms 在 TT_WAIT 内不被改写）。 */
    if (!predesc_armed &&
        (uint32_t)(now - s_seq.t_phase_ms) > ARM_SEQ_TT_WAIT_HARD_MS) {
        Dbg_Printf("[SEQ] tt wait hard tmo\r\n");
        s_seq.tt_reason = ARM_SEQ_TT_STOP_TIMEOUT;
        s_seq.phase = ARM_SEQ_IDLE;
        return;
    }
    if ((uint32_t)(now - s_seq.tt_sector_ms) > ARM_SEQ_TT_ALIGN_SECTOR_TIMEOUT_MS) {
        Dbg_Printf("[SEQ] tt follow sector lost, abort\r\n");
        s_seq.tt_reason = ARM_SEQ_TT_STOP_SECTOR;
        s_seq.phase = ARM_SEQ_IDLE;
        return;
    }
    JetLinkVisionResult_t vr;
    uint16_t seq = 0u;
    uint32_t tick = 0u;
    const uint8_t observe_class = s_seq_tt_color;
    const uint32_t last_tick = s_seq.last_tick;
    if (!arm_seq_vision_poll(JETLINK_TASK_MATERIAL, ARM_SEQ_TT_PROFILE, observe_class, 0u,
                             now, &vr, &seq, &tick)) {
        if (s_seq.last_tick != last_tick ||
            (uint32_t)(now - s_seq.tt_track_frame_ms) >= ARM_SEQ_TT_FRAME_MS) {
            arm_seq_tt_track_pause();
        }
        return;
    }
    arm_seq_tt_push(&vr, tick);
    const bool in_view = labs(vr.dx) <= ARM_SEQ_TT_ALIGN_PX &&
                         labs(vr.dy) <= FIELD_TT_COARSE_BAND_PX;
    if (in_view) { s_seq.tt_sector_ms = now; }
    if (predesc_armed) {
        if (labs(vr.dx) <= 185 && labs(vr.dy) <= 145) {
            Dbg_Printf("[TT] align trig dx=%ld dy=%ld\r\n", (long)vr.dx, (long)vr.dy);
            arm_seq_enter(s_seq_tt_predesc_lift > 0 ? ARM_SEQ_TT_PREDESC :
                          (s_seq.tt_aligned ? ARM_SEQ_TT_WAIT : ARM_SEQ_TT_ALIGN));
            return;
        }
        if (in_view) {
            const bool parked_now = arm_seq_tt_parked();
            const bool allow_move = parked_now ||
                ((uint32_t)(now - s_seq.t_phase_ms) >= 3200u && labs(vr.dx) <= 220);
            if ((uint32_t)(now - s_seq.t_phase_ms) >= 1200u && allow_move &&
                arm_seq_lift_reached(s_seq.lift, ARM_SEQ_TOP_TOL_P) && arm_seq_lift_stopped() &&
                arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) && arm_seq_tele_stopped() &&
                (uint32_t)(now - s_seq.t_step_ms) >= ARM_SEQ_STEP_MS) {
                float lat = s_seq_tt_glat * (float)vr.dy;
                float fwd = s_seq_tt_gfwd * (float)vr.dx;
                if (lat >  FIELD_TT_COARSE_STEP_MM) { lat =  FIELD_TT_COARSE_STEP_MM; }
                if (lat < -FIELD_TT_COARSE_STEP_MM) { lat = -FIELD_TT_COARSE_STEP_MM; }
                if (fwd >  FIELD_TT_COARSE_STEP_MM) { fwd =  FIELD_TT_COARSE_STEP_MM; }
                if (fwd < -FIELD_TT_COARSE_STEP_MM) { fwd = -FIELD_TT_COARSE_STEP_MM; }
                if (labs(vr.dx) > 90 && lat > 20.0f) { lat = 20.0f; }
                arm_fl_tt_clamp_step(vr.dx, vr.dy, &fwd, &lat);
                if (lat != 0.0f || fwd != 0.0f) {
                    Dbg_Printf("[TT] coarse f=%ld l=%ld\r\n",
                               (long)lroundf(fwd), (long)lroundf(lat));
                    if (Motion_Move(fwd, lat, ARM_SEQ_CHASSIS_VEL) == MOTION_OK) {
                        s_fl_tt_net_fwd_mm += fwd;
                        s_fl_tt_net_lat_mm += lat;
                        s_fl_tt_prev_dx = vr.dx;
                        s_fl_tt_prev_dy = vr.dy;
                    }
                    s_seq.t_step_ms = HAL_GetTick();
                    s_seq.good = s_seq.tt_stable = 0u;
                    s_seq.tt_win_n = s_seq.tt_win_head = 0u;
                    return;
                }
            }
        }
        if ((uint32_t)(now - s_seq.tt_log_ms) >= 1000u) {
            s_seq.tt_log_ms = now;
            Dbg_Printf("[TT] w=1 c=%u x=%d y=%d p=%u\r\n",
                       (unsigned)vr.detected_class, (int)vr.dx, (int)vr.dy,
                       (unsigned)arm_seq_tt_parked());
        }
        return;
    }
    /* 回退时先回到已确认P；不在回升过程中又启动下一次下降。 */
    if (!arm_seq_lift_reached(s_seq.lift, ARM_SEQ_TOP_TOL_P) || !arm_seq_lift_stopped()) {
        s_seq.tt_stable = 0u;
        s_seq.tt_reason = ARM_SEQ_TT_WAIT_LIFT;
        return;
    }
    if (!arm_seq_tele_reached(s_seq.tele, ARM_SEQ_TELE_TOL_P) || !arm_seq_tele_stopped()) {
        s_seq.tt_stable = 0u;
        s_seq.tt_reason = ARM_SEQ_TT_WAIT_TELE;
        return;
    }
    const bool centered = labs(vr.dx) <= s_seq_tt_grip_px && labs(vr.dy) <= s_seq_tt_grip_px;
    if (centered) {
        if (s_seq.tt_stable < 2u) { ++s_seq.tt_stable; }
    } else {
        s_seq.tt_stable = 0u;
        if (in_view && s_fl_tt_wait_steps < 2u && arm_seq_tt_parked() &&
            (uint32_t)(now - s_seq.t_step_ms) >= ARM_SEQ_STEP_MS) {
            float lat = labs(vr.dy) > ARM_SEQ_TT_ALIGN_FINE_PX ? s_seq_tt_glat * (float)vr.dy : 0.0f;
            float fwd = labs(vr.dx) > ARM_SEQ_TT_ALIGN_FINE_PX ? s_seq_tt_gfwd * (float)vr.dx : 0.0f;
            arm_fl_align_damp_apply(vr.dx, vr.dy, &fwd, &lat);
            if (lat >  ARM_SEQ_TT_ALIGN_STEP_MM) { lat =  ARM_SEQ_TT_ALIGN_STEP_MM; }
            if (lat < -ARM_SEQ_TT_ALIGN_STEP_MM) { lat = -ARM_SEQ_TT_ALIGN_STEP_MM; }
            if (fwd >  ARM_SEQ_TT_ALIGN_STEP_MM) { fwd =  ARM_SEQ_TT_ALIGN_STEP_MM; }
            if (fwd < -ARM_SEQ_TT_ALIGN_STEP_MM) { fwd = -ARM_SEQ_TT_ALIGN_STEP_MM; }
            arm_fl_tt_clamp_step(vr.dx, vr.dy, &fwd, &lat);
            if (lat != 0.0f || fwd != 0.0f) {
                Dbg_Printf("[TT] wait step f=%ld l=%ld\r\n",
                           (long)lroundf(fwd), (long)lroundf(lat));
                if (Motion_Move(fwd, lat, ARM_SEQ_CHASSIS_VEL) == MOTION_OK) {
                    s_fl_tt_wait_steps++;
                    s_fl_tt_net_fwd_mm += fwd;
                    s_fl_tt_net_lat_mm += lat;
                    s_fl_tt_prev_dx = vr.dx;
                    s_fl_tt_prev_dy = vr.dy;
                }
                s_seq.t_step_ms = HAL_GetTick();
                s_seq.good = s_seq.tt_stable = 0u;
                s_seq.tt_win_n = s_seq.tt_win_head = 0u;
                return;
            }
        }
        if ((uint32_t)(now - s_seq.tt_log_ms) >= 1000u) {
            s_seq.tt_log_ms = now;
            Dbg_Printf("[TT] w=0 c=%u x=%d y=%d p=%u\r\n",
                       (unsigned)vr.detected_class, (int)vr.dx, (int)vr.dy,
                       (unsigned)arm_seq_tt_parked());
        }
    }
    s_seq.tt_reason = centered ? ARM_SEQ_TT_WAIT_COUNT : ARM_SEQ_TT_WAIT_WINDOW;
    /* 两份新同色图入实际夹持窗即可下探；不要求先见转动、低速或五帧驻停。
     * 已有对弧ALIGN仍独立执行R4驻停小步，未改变它的收敛口径。 */
    if (s_seq.tt_stable >= 2u && arm_seq_theta_reached() && arm_seq_tt_parked()) {
        /* 下探深度补偿——料心不在同一圆弧时按 dy 把伸缩收敛到料心半径（底盘静止深度全交伸缩；
         * 真实 tele 反馈、钳±15mm 防坏帧、行程上下界保留回缩余量）。 */
        if (labs(vr.dy) > ARM_SEQ_TT_ALIGN_FINE_PX) {
            int64_t raw;
            if (arm_seq_tele_read(&raw)) {
                const int32_t actual = arm_seq_counts_to_pulse(raw) - s03_tele_origin_pulse;
                const float depth_mm = arm_seq_tt_limit(s_seq_tt_glat * (float)vr.dy, 15.0f);
                int32_t target = actual + (int32_t)lroundf(depth_mm * ARM_SEQ_TT_TELE_P_MM);
                const int32_t lo = s03_config.axis[ARM03_TELE].lo + ARM_SEQ_TT_SWING_RETRACT_P;
                const int32_t hi = s03_config.axis[ARM03_TELE].hi;
                if (target < lo) { target = lo; }
                if (target > hi) { target = hi; }
                s_seq.tele = target;
            }
        }
        Dbg_Printf("[TT] descend dx=%ld dy=%ld tele=%ld\r\n",
                   (long)vr.dx, (long)vr.dy, (long)s_seq.tele);
        s_fl_tt_align_ok = 1u;
        arm_seq_enter(ARM_SEQ_TT_TOUCH);
    }
}
