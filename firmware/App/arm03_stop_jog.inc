/* ------------------------------------------------------------------
 * 启动展开引擎（下）：停机保持与单轴点动
 * arm03_request_stop / arm03_stop_step（停车并确认停稳的事务）、arm03_task_diag（单轴点动）。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* θ目标=原300ms合同内的真实反馈+增量；禁止用命令目标/过期角推算。
 * 已由IRQ/其他读者发布的同一真实帧可以复用，不要求再来一帧才能点动。 */
static bool arm03_theta_jog_target(int32_t delta, int32_t *out_cdeg)
{
    float fb = 0.0f;
    uint32_t theta_ms;
    if (!arm03_read_theta(&fb, &theta_ms)) { return false; }
    s_theta_fb_last = fb;
    s_theta_fb_ms   = theta_ms;
    s_theta_fb_ever = true;
    int64_t t = (int64_t)lroundf(fb * 100.0f) + (int64_t)delta;
    if (t > INT32_MAX) { t = INT32_MAX; }
    if (t < INT32_MIN) { t = INT32_MIN; }
    *out_cdeg = (int32_t)t;
    return true;
}

bool Arm03_ConfirmThetaFrame(int32_t turns)
{
    (void)turns; return false;
}

/* ---- 停止/保持事务（03 自有；与 arm_core.inc 里的 s_stop_pending 是两套独立闩锁，互不污染） ---- */

static void arm03_request_stop(void)
{
    s03_stop_pending = 0x03u;      /* bit0=#5 bit1=#6：停车已请求、尚未由新鲜零转速确认 */
    s03_stop_try[0] = 0u;
    s03_stop_try[1] = 0u;
    s03_stop_sent_mask = 0u;       /* 发送成功才认停稳——事务起点一笔都没发 */
    s03_stop_base_gen[0] = s03_ev[0].gen;   /* 事务前的旧停转缓存不得证明本事务 */
    s03_stop_base_gen[1] = s03_ev[1].gen;
    /* θ：有**当次新鲜**反馈 ⇒ 就地伺服保持；从未有/已过期 ⇒ 不擅自失能承重轴，
     * 也**绝不重发过期角度**（运动中的机构不得被要求返回旧角）。
     * 保持帧没送出去就记"未确证"，由 arm03_stop_step 有界补发，绝不谎报守住。 */
    s03_theta_hold_try = 0u;
    s03_theta_hold_pend = false;
    if (theta_fb_fresh()) {
        float speed = (float)s03_config.axis[ARM03_THETA].speed * 0.01f;
        if (speed <= 0.0f) { speed = ARM_THETA_STOP_SPEED; }
        if (!DM_SetPosDeg(s_theta_fb_last, speed)) {
            s03_theta_hold_pend = true;      /* 交给确认机补发 */
        }
    } else {
        s03_theta_hold_pend = true;          /* 无新鲜 θ 保持依据 ⇒ 保持未确证 */
    }
}

/* 本事务内某轴是否具备"确认停稳"资格——
 * ① 本事务至少一笔 StopNow 已成功发出（发送失败不认停稳）；
 * ② 事务开始之后完成过新取证代次（旧停转缓存不算）；
 * ③ 该最新代次的证据是停转且新鲜。 */
static bool arm03_stop_confirmed(uint8_t idx)
{
    const Arm03Ev_t *e = &s03_ev[idx];
    if ((s03_stop_sent_mask & (uint8_t)(1u << idx)) == 0u) { return false; }
    if (e->gen <= s03_stop_base_gen[idx])    { return false; }
    return e->stopped && (e->stopped_gen == e->gen)
        && (arm03_axis_age_ms(idx) <= ARM03_FB_MAX_AGE_MS);
}

/* 停车确认推进：每拍跑，**不受** FAULT 限制（故障态仍须服务停车事务）。
 * 一拍最多发**一笔** X42 事务（轮转公平），确认检查本身不发帧可同拍两轴。
 * 取消收尾 = X42 停稳 **且** θ 保持已确证，两样齐了才回
 * WAIT/DONE；保持未决 ⇒ 停在 FAULT_HOLD/ACCEPTED，不算完全空闲。 */
static void arm03_stop_step(void)
{
    /* θ 保持补发（有界；只补发**当次新鲜**角度，过期宁可不发——
     * 耗尽/缺依据都保持 pending 并计入 fault_mask bit1，绝不谎报守住） */
    if (s03_theta_hold_pend && s03_theta_hold_try < ARM03_HOLD_RETRY_MAX && theta_fb_fresh()) {
        float speed = (float)s03_config.axis[ARM03_THETA].speed * 0.01f;
        if (speed <= 0.0f) { speed = ARM_THETA_STOP_SPEED; }
        if (DM_SetPosDeg(s_theta_fb_last, speed)) { s03_theta_hold_pend = false; }
        else { s03_theta_hold_try++; }
    }

    /* 取消收尾——停止与保持**统一未决**，都了结才回 WAIT/DONE */
    if (s03_cancel_pending && s03_stop_pending == 0u && !s03_theta_hold_pend) {
        s03_cancel_pending = false;
        s03_state   = ARM03_WAIT;
        s03_receipt = ARM03_DONE;
        s03_error   = ARM03_E_CANCELED;
        s03_generation++;
        if (s03_last_valid) { s03_last_receipt = s03_receipt; s03_last_error = s03_error; }
        Dbg_Printf("[ARM03] stop confirmed\r\n");
    }

    if (s03_stop_pending == 0u) { return; }

    bool sent_this_tick = false;             /* 本拍已发的 X42 帧数（≤1） */
    for (uint8_t k = 0u; k < 2u; k++) {
        uint8_t i = (uint8_t)((s03_stop_rr + k) & 1u);   /* 轮转起笔：上拍发过的这拍靠后 */
        uint8_t bit = (uint8_t)(1u << i);
        if ((s03_stop_pending & bit) == 0u) { continue; }
        if (arm03_stop_confirmed(i)) {
            s03_stop_pending &= (uint8_t)~bit;
            continue;
        }
        if (sent_this_tick) { continue; }               /* 一拍一笔：另一轴下拍再发 */
        if (s03_stop_try[i] < ARM03_STOP_RETRY_MAX) {
            uint8_t addr = (i == 0u) ? (uint8_t)ARM_ADDR_LIFT : (uint8_t)ARM_ADDR_TELE;
            s03_bus_used = true;
            if (X42_StopNow(addr) == MOTOR_BUS_OK) {
                s03_stop_sent_mask |= bit;              /* 只有发成功才记"已发送" */
            }
            s03_stop_try[i]++;
            sent_this_tick = true;
            s03_stop_rr = (uint8_t)(i ^ 1u);            /* 下拍换轴 */
        }
    }
}

/* DIAG：单轴点动。受理即锁定一条请求，按配置的增量上限/超时推进，完成后清槽。 */
static void arm03_task_diag(void)
{
    if (!s03_active_valid) { return; }
    Arm03Request_t *r = &s03_active;
    const Arm03JogCfg_t *jg = &s03_config.jog[r->axis];
    uint32_t now = HAL_GetTick();
    bool is_grip = (r->axis == ARM03_GRIP);

    if (s03_phase == 0u) {
        /* 受理拍：配置/增量上限/反馈条件全部**当场**复核（JOG 只要求其使用配置有效） */
        if (r->source == ARM03_INTERNAL && !s03_telehome_token) {
            arm03_reject_active(ARM03_E_MODE); return;
        }
        if (!s03_config_valid || !jg->valid) { arm03_reject_active(ARM03_E_CONFIG); return; }
        int64_t mag = (r->delta < 0) ? -(int64_t)r->delta : (int64_t)r->delta;
        if (mag > (int64_t)jg->max_abs_delta) { arm03_reject_active(ARM03_E_RANGE); return; }

        if (is_grip) {
            /* 夹爪：显式使能后写脉宽；只报告 PWM 请求完成，不声称抓到物料 */
            int32_t us = (int32_t)s_grip_cmd_us + r->delta;
            if (us < (int32_t)jg->grip_lo_us) { us = (int32_t)jg->grip_lo_us; }
            if (us > (int32_t)jg->grip_hi_us) { us = (int32_t)jg->grip_hi_us; }
            if (!Servo_IsEnabled()) {
                if (!Servo_EnableUs((uint16_t)us)) { arm03_fail(ARM03_E_SEND); return; }
            } else {
                Servo_SetUs((uint16_t)us);
            }
            s_grip_cmd_us = (uint16_t)us;
            s_sent.grip_us = (uint16_t)us;
            s03_active_mask = 0x08u;
        } else if (r->axis == ARM03_THETA) {
            if (!s03_config.axis[ARM03_THETA].valid) { arm03_reject_active(ARM03_E_CONFIG); return; }
            int32_t tgt = 0;
            if (!arm03_theta_jog_target(r->delta, &tgt)) {
                /* 冷启动 FIFO 空（达妙应答式：无命令即无反馈）。发一帧使能探针
                 * 激发反馈，下拍重试；有界 3 次，耗尽才是真断链。 */
                if (s03_jog_probe < 3u) {
                    s03_jog_probe++;
                    (void)DM_ClearErr();
                    (void)DM_Enable();
                    s03_dm_ready = true;
                    return;
                }
                arm03_fail(ARM03_E_FEEDBACK); return;
            }
            const Arm03AxisCfg_t *ax = &s03_config.axis[ARM03_THETA];
            if (tgt < ax->lo || tgt > ax->hi) { arm03_reject_active(ARM03_E_RANGE); return; }
            if (!arm03_send_theta(tgt)) { arm03_fail(ARM03_E_SEND); return; }
            s_target.theta_deg = (float)tgt * 0.01f;
            s_sent.theta_deg   = s_target.theta_deg;
            s03_theta_target_cdeg = tgt;
            s03_active_mask = 0x01u;
        } else {
            uint8_t idx = (r->axis == ARM03_LIFT) ? 0u : 1u;
            Arm03Axis_t ax_id = (idx == 0u) ? ARM03_LIFT : ARM03_TELE;
            if (!s03_config.axis[ax_id].valid) { arm03_reject_active(ARM03_E_CONFIG); return; }
            /* 绝对基准未知 ⇒ 只按"当前已下发缓存 + delta"推进，不伪装 POSITION_OK */
            int32_t base = (idx == 0u) ? s_sent.lift_pulse : s_sent.tele_pulse;
            int64_t t = (int64_t)base + (int64_t)r->delta;
            if (t > INT32_MAX) { t = INT32_MAX; }
            if (t < INT32_MIN) { t = INT32_MIN; }
            int32_t tgt = (int32_t)t;
            const Arm03AxisCfg_t *ax = &s03_config.axis[ax_id];
            if (tgt < ax->lo || tgt > ax->hi) { arm03_reject_active(ARM03_E_RANGE); return; }
            /* 内部伸缩增量与 TELE_CALIB 台架增量明确用驱动器相对模式。
             * MCU 复位不等于电机清零；缓存目标不能当电机绝对坐标。
             * 普通位置原语仍走原绝对接口，不改变其坐标契约。 */
            bool relative_tele = r->axis == ARM03_TELE && r->source == ARM03_INTERNAL;
            if (relative_tele) {
                s03_bus_used = true;
                if (X42_SetPosition(ARM_ADDR_TELE, r->delta < 0 ? 1u : 0u,
                                    ax->speed, ax->acc, (uint32_t)mag, 0u, 0u) != MOTOR_BUS_OK) {
                    arm03_fail(ARM03_E_SEND); return;
                }
            } else if (!arm03_send_lift_tele(idx, tgt)) { arm03_fail(ARM03_E_SEND); return; }
            if (idx == 0u) { s_sent.lift_pulse = tgt; s03_lift_target = tgt; }
            else           { s_sent.tele_pulse = tgt; s03_tele_target = tgt; }
            s_target_valid = true;
            s03_active_mask = (uint8_t)((idx == 0u) ? 0x02u : 0x04u);
        }
        s03_phase = 1u;
        s03_t0 = (now == 0u) ? 1u : now;
        s03_receipt = ARM03_ACCEPTED;
        s03_generation++;
        Dbg_Printf("[ARM03] JOG ax=%u sent\r\n", (unsigned)r->axis);
        return;
    }

    /* 推进拍：总超时按**真实毫秒**判（不按循环次数当毫秒） */
    if ((now - s03_t0) > jg->timeout_ms) { arm03_fail(ARM03_E_TIMEOUT); return; }

    if (is_grip) { arm03_finish(0x08u); return; }   /* 开环：写即完成，不声称已抓到 */

    if (r->axis == ARM03_THETA) {
        /* 达妙应答式：每拍重发同一目标——既持续推进，也激发一帧反馈供到位判定
         * （单发一帧后电机静默到达，无新反馈可判）。重发同目标对位置模式无害。 */
        (void)arm03_send_theta(s03_theta_target_cdeg);
        /* DM_PollPosDeg 用全局代次，先行读者会把新帧消费掉，jog 可能永远看不到"新帧"而超时
         * （轴其实已到位）。改用同一 300ms 快照；无新鲜帧时主动索一帧，不刷新样本时刻/代次。 */
        float fb = 0.0f;
        uint32_t fb_ms = 0u;
        if (!arm03_read_theta(&fb, &fb_ms)) {
            (void)DM_RequestFeedback();
            return;
        }
        s_theta_fb_last = fb;
        s_theta_fb_ms   = fb_ms;
        s_theta_fb_ever = true;
        int32_t d = (int32_t)lroundf(fb * 100.0f) - s03_theta_target_cdeg;
        if (d < 0) { d = -d; }
        /* 只报"电机侧停到窗内"，**不升级** POSITION_OK（未知绝对基准） */
        if (d <= (int32_t)s03_config.axis[ARM03_THETA].tol) { arm03_finish(0x01u); }
        return;
    }
    {
        uint8_t idx = (r->axis == ARM03_LIFT) ? 0u : 1u;
        if (arm03_axis_stopped(idx)) { arm03_finish((uint8_t)((idx == 0u) ? 0x02u : 0x04u)); }
    }
}
