/* ------------------------------------------------------------------
 * 现场任务入口、回槽收尾与调试参数
 * Arm_SeqStartPlaceItem / Arm_SeqStartRetrieveItem（任务层真正调用的入口）、中止回槽、各调试参数的设置函数。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* ══ 单件工作区动作入口（任务计划逐件传参）══ */

bool Arm_SeqItemBusy(void) { return Arm_BenchSeqBusy(); }

bool Arm_SeqItemSucceeded(void) { return s_seq.phase == ARM_SEQ_DONE; }

/* 同站下一件不再回环侧对环。上一件放完停在环侧（空爪、回转高度、最外
 * 伸缩位），这里直接进 PRE_RETURN：空爪预转回下一槽（底盘同时闭环直行切环，由
 * field_mission 在回转开始后下发），到位后 OBSERVE 回缩 → DESCEND 取料 → 转回环侧下放。 */
static bool arm_fl_place_next_to_slot(void)
{
    const int32_t fb = s_seq.frame_base;
    const int32_t ro = s_seq.return_offset_th;
    const uint32_t now = HAL_GetTick();
    memset(&s_seq, 0, sizeof(s_seq));
    s_seq.frame_base       = fb;
    s_seq.return_offset_th = ro;
    s_seq.t_chassis_still_ms = now;
    s_seq.t_align_done_ms    = now;
    s_seq.home_th  = fb + arm_seq_theta_from_raw(arm_seq_src_raw()) + s_seq_trim_th;
    s_seq.src_th   = s_seq.home_th;
    s_seq.th       = s_seq.home_th;
    s_seq.dst_th   = fb + arm_seq_theta_from_raw(arm_seq_dst_raw());
    s_seq.dst_tele = s_seq_rot_tele;
    s_seq.src_tele = ARM_SEQ_SRC_TELE;
    s_seq.tele     = s_seq_rot_tele;
    s_seq.lift     = s_seq_swing_lift;
    Dbg_Printf("[SEQ] place next slot=%u\r\n", (unsigned)s_seq_source_slot);
    arm_seq_enter(ARM_SEQ_PRE_RETURN);
    return s_seq.phase == ARM_SEQ_PRE_RETURN;
}

bool Arm_SeqStartPlaceItem(uint8_t vehicle_slot, uint8_t target_ring, uint8_t layer)
{
    s_place_released_latch = 0u;
    if (vehicle_slot < 1u || vehicle_slot > 3u || target_ring < 1u || target_ring > 3u ||
        layer < 1u || layer > 2u) { return false; }
    if (Arm_BenchSeqBusy()) { return false; }
    s_seq_source_slot = vehicle_slot;    /* 槽侧取料=本件车槽（逐槽θ/tele偏置同源） */
    s_seq_target_ring = target_ring;     /* 环侧对环=本件任务环 */
    /* 层N接触=单层基准-(N-1)×料高80mm=42640p；每件显式回
     * 基准防上一件层偏置残留。 */
    if (layer < 2u) { s_fl_place_stack_color = 0u; }
    s_seq_work_contact = s_fl_work_contact_base - (int32_t)(layer - 1u) * FIELD_STACK_LAYER_HEIGHT_P;
    /* 码垛到站首件（任务层 fm=once 首件）先对环再对料心——环段期间料心色暂存 */
    s_fl_stack_mat_color = (s_fl_stack_ring_first != 0u && layer == 2u &&
                            s_fl_place_stack_color >= 1u && s_fl_place_stack_color <= 6u)
                               ? s_fl_place_stack_color : 0u;
    s_fl_stack_ring_first = 0u;
    if (s_fl_stack_mat_color != 0u) { s_fl_place_stack_color = 0u; }
    s_item_overlap_next_mm = 0.0f;       /* 放置件无回转段并行（先对下一环再回槽） */
    s_place_only_mode = 1u;
    s_stack_total = 1u; s_stack_cur = 0u;
    s_place_batch_total = 1u; s_place_batch_cur = 0u;
    if (s_item_place_ended) {            /* 同区连续件：已验批内衔接（复用帧锚直接对下一环） */
        s_item_place_ended = 0u;
        if (s_fl_align_skip != 0u && arm_fl_place_next_to_slot()) { return true; }
        if (arm_seq_place_batch_next()) { return true; }
        s_place_only_mode = 0u; s_place_batch_total = 0u; s_stack_total = 0u;
        return false;
    }
    if (!Arm_BenchSeqStart()) {
        s_place_only_mode = 0u; s_place_batch_total = 0u; s_stack_total = 0u;
        return false;
    }
    Dbg_Printf("[SEQ] place item slot=%u ring=%u layer=%u\r\n",
               (unsigned)vehicle_slot, (unsigned)target_ring, (unsigned)layer);
    return true;
}

bool Arm_SeqStartRetrieveItem(uint8_t target_ring, uint8_t vehicle_slot, uint8_t color,
                              float overlap_next_fwd_mm)
{
    if (target_ring < 1u || target_ring > 3u || vehicle_slot < 1u || vehicle_slot > 3u ||
        color < 1u || color > 6u || !isfinite(overlap_next_fwd_mm)) { return false; }
    if (Arm_BenchSeqBusy()) { return false; }
    s_seq_target_ring = target_ring;     /* 环侧对料=本件任务环 */
    s_seq_source_slot = vehicle_slot;    /* 回原槽=本件车槽（非环号，位置码非对角时分离） */
    s_seq_tt_color = color;              /* 料心识别=本件任务色 */
    s_fl_place_stack_color = 0u;
    s_fl_stack_mat_color   = 0u;     /* 取回件不走码垛两段式，清掉上一件可能残留的暂存色 */
    s_fl_stack_ring_first  = 0u;
    s_seq_work_contact = s_fl_work_contact_base; /* 取回接触=单层基准（保留现场 sq=d 微调） */
    s_item_overlap_next_mm = overlap_next_fwd_mm;
    s_place_only_mode = 0u;
    s_item_place_ended = 0u;
    if (!Arm_BenchSeqStartWorkPick()) { return false; }
    Dbg_Printf("[SEQ] retrieve item ring=%u slot=%u color=%u overlap=%ldmm\r\n",
               (unsigned)target_ring, (unsigned)vehicle_slot, (unsigned)color,
               (long)lroundf(overlap_next_fwd_mm));
    return true;
}

static void arm_seq_place_only_finish(void)
{
    s_seq.phase = ARM_SEQ_DONE;
    s_seq.tt_holding = 0u;   /* 跳过 HOME_RELEASE，手动清持料标志 */
    s_item_place_ended = 1u; /* 放置件完成停环侧观察位（正式链下一件跳回零衔接） */
    Dbg_Printf("[SEQ] done errs=%u\r\n", (unsigned)s_seq.send_errs);
    if ((uint8_t)(s_stack_cur + 1u) < s_stack_total) {
        s_stack_cur++;
        s_seq_work_contact = s_stack_base_contact -
                             (int32_t)s_stack_cur * s_stack_height_p;
        Dbg_Printf("[SEQ] stack layer %u contact=%ld\r\n",
                   (unsigned)(s_stack_cur + 1u), (long)s_seq_work_contact);
        if (!arm_seq_stack_next()) {
            s_place_only_mode = 0u; s_stack_total = 0u;
            (void)JetLink_SendVisionMode(JETLINK_VMODE_IDLE);
            s_seq.phase = ARM_SEQ_IDLE;
        }
    } else if ((uint8_t)(s_place_batch_cur + 1u) < s_place_batch_total) {
        /* 批量三色：放完环N 复用帧锚移槽N+1 放环N+1，一次连放。 */
        s_place_batch_cur++;
        s_seq_source_slot++;
        s_seq_target_ring++;
        if (!arm_seq_place_batch_next()) {
            s_place_only_mode = 0u; s_place_batch_total = 0u;
            (void)JetLink_SendVisionMode(JETLINK_VMODE_IDLE);
            s_seq.phase = ARM_SEQ_IDLE;
        }
    } else {
        (void)JetLink_SendVisionMode(JETLINK_VMODE_IDLE);
        s_stack_total = 0u;
        s_place_only_mode = 0u;
        s_place_batch_total = 0u;
    }
}

bool Arm_BenchThetaTo(int32_t cdeg)
{
    if (cdeg < -70000 || cdeg > 70000) { return false; }
    if (Arm_BenchSeqBusy()) { return false; }
    return arm03_send_theta(cdeg);
}

bool Arm_FieldPreSwingTheta(int32_t cdeg, float speed_dps)
{
    if (cdeg < -70000 || cdeg > 70000) { return false; }
    if (Arm_BenchSeqBusy()) { return false; }
    if (!isfinite(speed_dps) || speed_dps < 30.0f) { speed_dps = 30.0f; }
    if (speed_dps > ARM_SEQ_SWING_SPEED_MAX) { speed_dps = ARM_SEQ_SWING_SPEED_MAX; }
    /* 严守机械互锁：大角预摆前先释放 #5 升降，防倒置丝杆硬掰堵转/漂零；到 RAW 启动即重使能 */
    (void)arm_set_lift_enabled(0u);
    s_fl_need_theta_stop = 0u;
    s_fl_stop_gen        = 0u;
    return arm03_send_theta_speed(cdeg, speed_dps);
}

/* θ 相对单发（sq=R<cdeg>）：与 RETURN 同语义的有向回转。
 * 负=车头侧（机械约束：从车头一侧回转，不得自动选最短）。绝对 sq=z 走 DM
 * 最短路径会绕车尾，且车头侧整圈回程的应用目标超 ±70000 绝对限幅；相对增量
 * 按 DM 内部行程（±12.5rad）校验，映射后在行程内即放行。不推进序列。 */
bool Arm_BenchThetaRel(int32_t delta_cdeg)
{
    if (Arm_BenchSeqBusy()) { return false; }
    if (delta_cdeg < -72000 || delta_cdeg > 72000) { return false; }
    DmFeedbackSnapshot_t fb;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid || !fb.generation ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(fb.theta_deg)) { return false; }
    const int32_t target = (int32_t)lroundf(fb.theta_deg * 100.0f) + delta_cdeg;
    if (!DM_PositionInRange((float)target * 0.01f)) { return false; }
    return arm03_send_theta(target);
}

void Arm_BenchGripSetUs(uint16_t us)
{
    if (us < 500u || us > 2500u) { return; }
    if (!Servo_IsEnabled()) { (void)Servo_EnableUs(us); }
    else                   { Servo_SetUs(us); }
    Dbg_Printf("[SEQ] grip=%uus\r\n", (unsigned)us);
}

void Arm_BenchSeqSetSrcContact(int32_t pulse)
{
    if (pulse > 0 && pulse <= ARM_SEQ_LIFT_MAX) { s_seq_src_contact = pulse; }
}

void Arm_BenchSeqSetSlotOpen(uint16_t us)
{
    if (us >= 500u && us <= 2500u) { s_seq_slot_open_us = us; }
}

void Arm_BenchSeqTrimTheta(int32_t cdeg)
{
    s_seq_trim_th = cdeg;
}

/* 只改变下轮回车放料角，保留车上取料角及原回转方向。 */
bool Arm_BenchSeqSetReturnOffset(int32_t cdeg)
{
    if (cdeg < -8000 || cdeg > 8000) { return false; }
    if (Arm_BenchSeqBusy()) { return false; }
    s_seq_return_offset_th = cdeg;
    return true;
}

/* 只开放向外约 5mm 的候选窗；忙时拒绝，回程回缩和入槽共用同一目标。 */
bool Arm_BenchSeqSetHomeTele(int32_t pulse)
{
    if (pulse < ARM_SEQ_HOME_TELE || pulse > ARM_SEQ_HOME_TELE_ADJUST_MAX) { return false; }
    if (Arm_BenchSeqBusy()) { return false; }
    s_seq_home_tele = pulse;
    return true;
}

/* 单轴升降绝对定位（`sq=l<pulse>`）：现场专项验证用。
 * 绝对模式（raF=1）⇒ 发 lift=0 就是从当前位置回到顶，不关心中间走了多少。
 * 不走相位机、不推进序列，只发一帧。 */
bool Arm_BenchSeqLiftTo(int32_t pulse)
{
    if (Arm_BenchSeqBusy() || s_fl_need_theta_stop != 0u || s_seq.swing_ready != 0u) return false;
    if (pulse < 0) { pulse = 0; }
    if (pulse > ARM_SEQ_LIFT_MAX) { return false; }        /* 机械上限同 ARM_SEQ_LIFT_MAX */
    /* 一次性 sq=l 在首动之后偶发"驱动器ACK但不动"（Emm42 拒收位置命令，
     * 保护态清除=重新使能）。发送前幂等重使能，清保护态后再发位置命令。 */
    (void)X42_Enable(ARM_ADDR_LIFT, 1u);
    const bool ok = arm03_send_lift_tele(0u, pulse);
    Dbg_Printf("[LIFT] goto=%ldp send=%u\r\n", (long)pulse, (unsigned)ok);
    return ok;
}

/* 现场调工作区放置/取回深度（`sq=d<pulse>`）：PLACE 与 REDESCEND 共用。
 * 爪离环面还有高度就松爪＝扔下去，取回同理必须到深度。
 * 默认 98200（103.5mm），现场按目视逐次加深，找到贴面释放值后登记。 */
void Arm_BenchSeqSetWorkContact(int32_t pulse)
{
    if (pulse < 0) { pulse = 0; }
    if (pulse > ARM_SEQ_LIFT_MAX) { pulse = ARM_SEQ_LIFT_MAX; }
    s_seq_work_contact = pulse;
    s_fl_work_contact_base = pulse;
    Dbg_Printf("[SEQ] work contact=%ldp (%ld.%02ldmm)\r\n", (long)pulse,
               (long)(pulse * 6 / 3200), (long)((pulse * 600 % 3200) / 32));
}

/* 回转准备升降高度现场覆盖（`sq=T<pulse>`）：作用于 LIFT/SWING/PRE_LIFT/PRE_RETURN/
 * RELIFT/PRE_SWING/HOME_APPROACH 的归顶目标与各自到位门；观察位/接触位/终点泊位
 * （HOME_CLEAR 仍回真顶）不受影响。默认=顶2400，现场手动验证顶下3~5cm回转后再议固化。 */
void Arm_BenchSeqSetSwingLift(int32_t pulse)
{
    if (pulse < 0) { pulse = 0; }
    if (pulse > ARM_SEQ_LIFT_MAX) { pulse = ARM_SEQ_LIFT_MAX; }
    s_seq_swing_lift = pulse;
    Dbg_Printf("[SEQ] swing lift=%ldp\r\n", (long)pulse);
}

/* 环侧观察高度现场覆盖（`sq=O<pulse>`）：PRE_APPROACH/WORK_APPROACH/CLEAR/
 * REOBSERVE 及 sq=w/sq=v 入口的高度与到位门。环侧观察=回转高度，现场与 sq=T 设同值即可。
 * 槽侧 OBSERVE 固定 24000 不跟随（槽侧M标定域）。 */
void Arm_BenchSeqSetRingObserveLift(int32_t pulse)
{
    if (pulse < 0) { pulse = 0; }
    if (pulse > ARM_SEQ_LIFT_MAX) { pulse = ARM_SEQ_LIFT_MAX; }
    s_seq_ring_observe_lift = pulse;
    Dbg_Printf("[SEQ] ring observe lift=%ldp\r\n", (long)pulse);
}

/* 回转 θ 速度现场覆盖（`sq=S<deg/s>`）：30..150（90=3×已验证，150=5×梯上限）。
 * 只改回转段派发速度；观察/微调速度与到位门不变。 */
void Arm_BenchSeqSetSwingSpeed(float deg_per_s)
{
    if (!(deg_per_s >= 30.0f) || !(deg_per_s <= ARM_SEQ_SWING_SPEED_MAX)) { deg_per_s = ARM_SEQ_SWING_SPEED; }
    s_seq_swing_speed = deg_per_s;
    Dbg_Printf("[SEQ] swing speed=%ld deg/s\r\n", (long)lroundf(s_seq_swing_speed));
}

/* ---- B 转盘工位现场回填口（sq=b/P/Q/W；同 T/O/c/d 族，只设目标不立即动作）---- */
void Arm_BenchSeqSetTtObserveLift(int32_t pulse)
{
    if (pulse < 0) { pulse = 0; }
    if (pulse > ARM_SEQ_LIFT_MAX) { pulse = ARM_SEQ_LIFT_MAX; }
    s_seq_tt_observe_lift = pulse;
    Dbg_Printf("[SEQ] tt observe lift=%ldp\r\n", (long)pulse);
}

void Arm_BenchSeqSetTtPredescLift(int32_t pulse)
{
    if (pulse < 0) { pulse = 0; }
    if (pulse > ARM_SEQ_LIFT_MAX) { pulse = ARM_SEQ_LIFT_MAX; }
    s_seq_tt_predesc_lift = pulse;
    Dbg_Printf("[SEQ] tt predesc lift=%ldp (%s)\r\n", (long)pulse,
               pulse > 0 ? "armed" : "off");
}

void Arm_BenchSeqSetTtGrabLift(int32_t pulse)
{
    if (pulse < 0) { pulse = 0; }
    if (pulse > ARM_SEQ_LIFT_MAX) { pulse = ARM_SEQ_LIFT_MAX; }
    s_seq_tt_grab_lift = pulse;
    Dbg_Printf("[SEQ] tt grab lift=%ldp\r\n", (long)pulse);
}

void Arm_BenchSeqSetTtColor(uint8_t color)
{
    s_seq_tt_color = color;
    s_seq_tt_slot = (color == 2u) ? 1u : (color == 4u) ? 3u : 2u;
    Dbg_Printf("[SEQ] tt color=%u\r\n", (unsigned)color);
}

bool Arm_BenchSeqSetTtSlot(uint8_t slot)
{
    if (slot < 1u || slot > 3u) { return false; }
    s_seq_tt_slot = slot;
    return true;
}

void Arm_BenchSeqTtArcReset(void)
{
    s_seq_tt_station_aligned = false;
    s_seq_tt_station_anchor_valid = false;
    arm_fl_tt_station_reset();
}

bool Arm_BenchSeqSetTtGripPx(int32_t px)
{
    if (px < 10 || px > 80) { return false; }
    s_seq_tt_grip_px = px;
    Dbg_Printf("[SEQ] tt grip px=%ld\r\n", (long)px);
    return true;
}

bool Arm_BenchSeqSetGripGrab(int32_t us)
{
    if (us < 900 || us > 2500) { return false; }   /* 下限放宽以适配夹爪零漂 */
    s_seq_grip_grab_us = us;
    Dbg_Printf("[SEQ] grip grab=%ldus\r\n", (long)us);
    return true;
}

/* 转盘对位增益配置：轴配对 dy×lat=深度、dx×fwd=环排向；单轴累计预算固定 ARM_SEQ_CHASSIS_STEP_MM。 */
bool Arm_BenchSeqSetTtAlign(float lat_gain, float fwd_gain)
{
    if ((s_seq.phase != ARM_SEQ_IDLE && s_seq.phase != ARM_SEQ_DONE) ||
        !isfinite(lat_gain) || lat_gain == 0.0f || fabsf(lat_gain) > 10.0f ||
        !isfinite(fwd_gain) || fwd_gain == 0.0f || fabsf(fwd_gain) > 10.0f) { return false; }
    s_seq_tt_glat = lat_gain;
    s_seq_tt_gfwd = fwd_gain;
    return true;
}

/* B 转盘抓取腿入口（`sq=B`）。
 * 前提（现场确认，入口只核能核的）：底盘对位停稳、θ/tele 已在本工作位、
 * 抓取高度已 sq=Q 配置。θ/tele 冻结为当前实际（本次确认工作位），升降由
 * 相位机驱动：观察位→(进扇区)预降位→(停稳+入窗)抓取位→合爪→RELIFT→
 * RETURN→回槽链→DONE。同站后件回到首件轴锚后再观察。 */
bool Arm_BenchSeqStartTurntable(void)
{
    if (Arm_BenchSeqBusy()) { return false; }
    s_place_only_mode = 0u;
    s_item_place_ended = 0u;
    s_place_released_latch = 0u;
    /* 互斥：生产起步后 s03=READY（非 WAIT），两态都许；
     * 其余执行体持轴/在途请求/升降伸缩未停稳时拒，防双执行体同时持轴（单 owner 环）。 */
    if ((s03_state != ARM03_WAIT && s03_state != ARM03_READY) ||
        s03_active_valid || s03_slot.occupied || s03_stop_pending ||
        s03_theta_hold_pend || armwork_busy() ||
        !arm_seq_lift_stopped() || !arm_seq_tele_stopped()) { return false; }
    if (s_seq_tt_grab_lift <= 0) {
        Dbg_Printf("[SEQ] B needs sq=Q<pulse> grab lift\r\n");
        return false;
    }
    if (s_seq_tt_glat == 0.0f || s_seq_tt_gfwd == 0.0f) {
        Dbg_Printf("[SEQ] B needs sq=K<lat_gain>,<fwd_gain>\r\n");
        return false;
    }
    DmFeedbackSnapshot_t fb;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid || !fb.generation ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(fb.theta_deg)) {
        Dbg_Printf("[SEQ] B theta feedback unavailable\r\n");
        return false;
    }
    int64_t tc = 0;
    if (!arm_seq_tele_read(&tc)) {
        Dbg_Printf("[SEQ] B tele feedback unavailable\r\n");
        return false;
    }
    const int32_t tele_now = arm_seq_counts_to_pulse(tc) - s03_tele_origin_pulse;
    const bool reuse_station = s_seq_tt_station_anchor_valid;
    const int32_t work_tele = reuse_station ? s_seq_tt_station_tele : s_seq_rot_tele;
    /* 按抓取工作位核回缩行程，上件结束时可能仍在槽位半径。 */
    if (work_tele - ARM_SEQ_TT_SWING_RETRACT_P < s03_config.axis[ARM03_TELE].lo) {
        Dbg_Printf("[SEQ] B retract out of range rot=%ld\r\n", (long)work_tele);
        return false;
    }
    /* X42发送异步，同一总线先发完升降使能，再发伸缩使能。 */
    if (!arm_fl_theta_stopped_ready(&fb)) { return false; }
    if (X42_Enable(ARM_ADDR_LIFT, 1u) != MOTOR_BUS_OK || MotorBus_WaitIdle() != MOTOR_BUS_OK) {
        Dbg_Printf("[SEQ] B axis enable tx failed\r\n");
        return false;
    }
    osDelay(10);
    if (X42_Enable(ARM_ADDR_TELE, 1u) != MOTOR_BUS_OK || MotorBus_WaitIdle() != MOTOR_BUS_OK) {
        Dbg_Printf("[SEQ] B axis enable tx failed\r\n");
        return false;
    }
    osDelay(10);
    arm_fl_x42_invalidate(2u);
    memset(&s_seq, 0, sizeof(s_seq));
    s_item_place_ended = 0u;             /* 离环切转盘后清除环侧连续标志，确保下批粗加工从车槽起步 */
    s_seq.return_offset_th = s_seq_return_offset_th;
    /* 回槽锚与 sq=1 同源：帧锚按名义槽角取整圈差，home_th=锚+槽位常量+trim。
     * 当前 θ（任意转盘工作角）不进锚——RETURN 只消费 home_th+当前角。 */
    s_seq.frame_base = arm_seq_frame_anchor((int32_t)lroundf(fb.theta_deg * 100.0f),
                                            arm_seq_src_raw());
    /* 车槽与扫码侧物理相对（180°；2:1 ⇒ 电机相对整圈 −36000cdeg）。
     * 回转=抓料角−整圈的固定相对量，不走多转帧锚——帧锚"最近等价"在 θ 多转域
     * 漂移后会选中抓料姿态自身（表现为"没回转"，料落在转盘边）。 */
    s_seq.home_th = (int32_t)lroundf(fb.theta_deg * 100.0f) - ARM_SEQ_RING_TURN_CDEG;
    s_seq.th   = (int32_t)lroundf(fb.theta_deg * 100.0f);   /* θ保持=冻结当前实际角 */
    /* 取料前伸缩先伸到最外工作位（sq=x，现场3600）——
     * 碰撞回零后 0=真内限位，冻结当前位置够不到料环；对位/夹取半径=x3600，
     * WAIT 门原有 tele 到位停稳核会等它伸完。 */
    s_seq.tele = work_tele;
    s_seq.lift = s_seq_tt_observe_lift;
    s_seq.tt_leg = 1u;
    s_seq_source_slot = s_seq_tt_slot;  /*  同步槽号到转盘目标槽，防落槽半径沿用旧序列槽号 */
    s_seq.tt_aligned = s_seq_tt_station_aligned;
    if (!reuse_station) {
        s_seq_tt_station_th = s_seq.th;
        s_seq_tt_station_tele = work_tele;
        s_seq_tt_station_anchor_valid = true;
    }
    s_seq_tt_started = 1u;   /* tt 收据闩锁 */
    arm_seq_tt_claim_vision(true);
    Dbg_Printf("[SEQ] B armed th=%ld tele=%ld pre=%ld grab=%ld\r\n",
               (long)s_seq.th, (long)s_seq.tele,
               (long)s_seq_tt_predesc_lift, (long)s_seq_tt_grab_lift);
    /* 槽侧硬约束：B 链全程爪开度不超观察开合度 slot_open——入口即开
     * slot_open（2300），防从槽侧起步时全开碰相邻料。 */
    arm_seq_grip_us(s_seq_slot_open_us);
    if (reuse_station &&
        (labs(s_seq.th - s_seq_tt_station_th) > (int32_t)lroundf(ARM_THETA_TOL_DEG * 100.0f) ||
         labs(tele_now - work_tele) > ARM_SEQ_TELE_TOL_P)) {
        s_seq.tele = tele_now;
        int64_t lc_now = 0;
        if (s_fl_ttq != 0u && arm_seq_lift_raw(&lc_now) &&
            labs(arm_seq_counts_to_pulse(lc_now) - s_seq_swing_lift) <= ARM_SEQ_TOP_RELEASE_TOL_P) {
            arm_seq_enter(ARM_SEQ_TT_GOTO_RAW);
            s_fl_release_now = 1u;
        } else {
            arm_seq_enter(ARM_SEQ_TT_GOTO_RAW_PREP);
        }
    } else {
        s_seq.th = s_seq_tt_station_th;
        arm_seq_enter(ARM_SEQ_TT_OBSERVE);
    }
    return true;
}

/* 三色连续闭环批次入口（`sq=B214`）：一次派发整批色序，放完一色
 * 固件内部同拍衔接下一色（HOME_CLEAR→DONE 消费队列），不回idle等命令。
 * 单色 sq=B2 等价 n=1 批次。队列存独立静态，StartTurntable 的 memset 不清它。 */
bool Arm_BenchSeqStartTtBatch(const uint8_t *colors, uint8_t n)
{
    if (n == 0u || n > 3u || Arm_BenchSeqBusy()) { return false; }
    for (uint8_t i = 0u; i < n; i++) {
        if (colors[i] != 1u && colors[i] != 2u && colors[i] != 4u) { return false; }
    }
    for (uint8_t i = 0u; i < n; i++) { s_seq_tt_queue[i] = colors[i]; }
    s_seq_tt_queue_n = n;
    s_seq_tt_queue_idx = 0u;
    Arm_BenchSeqSetTtColor(s_seq_tt_queue[0]);
    if (!Arm_BenchSeqStartTurntable()) { s_seq_tt_queue_n = 0u; return false; }
    return true;
}

/* 现场确认回转外伸工作位（`sq=x<pulse>`）。空闲时改本台架序列用的常量并置已确认，
 * 不写生产标定表；确认后每次回转前都伸到这个位置再转，直到断电。 */
bool Arm_BenchSeqSetRotTele(int32_t pulse)
{
    if (pulse < 0 || pulse > ARM_SEQ_TELE_MAX || Arm_BenchSeqBusy()) { return false; }
    s_seq_rot_tele = pulse;
    s_seq_rot_tele_confirmed = 1u;
    return true;
}

/* 标定直接复用底盘运动内核，不依赖未测的视觉增益，不启动抓放序列。 */
bool Arm_BenchChassisStep(float fwd_mm, float lat_mm)
{
    if (!isfinite(fwd_mm) || !isfinite(lat_mm) ||
        fabsf(fwd_mm) > ARM_SEQ_CHASSIS_STEP_MM ||
        fabsf(lat_mm) > ARM_SEQ_CHASSIS_STEP_MM ||
        (fwd_mm == 0.0f) == (lat_mm == 0.0f)) { return false; }
    if ((s_seq.phase != ARM_SEQ_IDLE && s_seq.phase != ARM_SEQ_DONE) ||
        s03_state != ARM03_WAIT || s03_active_valid || s03_slot.occupied ||
        s03_stop_pending || s03_theta_hold_pend || armwork_busy() ||
        !arm_seq_lift_stopped() || !arm_seq_tele_stopped()) { return false; }
    const MotionStatus_t st = Motion_Move(fwd_mm, lat_mm, ARM_SEQ_CHASSIS_VEL);
    Dbg_Printf("[CAL] chassis fwd=%.1f lat=%.1f st=%u\r\n",
               (double)fwd_mm, (double)lat_mm, (unsigned)st);
    if (st != MOTION_OK) { return false; }
    s_seq.t_chassis_still_ms = HAL_GetTick();
    return true;
}

/* 手动失能后的显式恢复口：只发使能，不重锚、不清故障、不重放旧位置。 */
/* sq=Z 被拒的原因码（相位/停稳/反馈快照/motor_status/使能帧），供控制台打印。 */
static uint8_t s_theta_enable_why;
uint8_t Arm_BenchThetaEnableWhy(void) { return s_theta_enable_why; }

bool Arm_BenchThetaEnable(void)
{
    if ((s_seq.phase != ARM_SEQ_IDLE && s_seq.phase != ARM_SEQ_DONE) ||
        s03_state != ARM03_WAIT || s03_active_valid || s03_slot.occupied ||
        s03_stop_pending || s03_theta_hold_pend || armwork_busy()) {
        s_theta_enable_why = 1u; return false;    /* 忙/相位 */
    }
    if (!arm_seq_lift_stopped() || !arm_seq_tele_stopped()) {
        s_theta_enable_why = 2u; return false;    /* 升降/伸缩未停稳或反馈陈旧 */
    }
    DmFeedbackSnapshot_t fb;
    if (!DM_GetFeedbackSnapshot(&fb) || !fb.valid || !fb.generation ||
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) > ARM_FB_FRESH_MS ||
        !isfinite(fb.theta_deg)) {
        (void)DM_RequestFeedback();
        s_theta_enable_why = 3u; return false;    /* θ 反馈快照无效/陈旧 */
    }
    /* θ 使能在 DM 驱动器侧跨 MCU 复位存活（motor_status>1 使本入口 NAK）时，
     * 帧绑定（theta_anchor_restore→DM_BindPositionFrame）必须先于使能判定执行
     * （帧已绑则 no-op），否则装配恒卡 ARM_FEEDBACK_CONFIG。sq=Z 的 NAK/受理语义不变。 */
    (void)theta_anchor_restore();   /* 与首次 θ 派发同口径恢复车头零点圈数（幂等） */
    if (fb.motor_status > 1u) { s_theta_enable_why = 4u; return false; } /* 已使能态 */
    if (!DM_Enable()) { s_theta_enable_why = 5u; return false; }         /* 使能帧 TX 失败 */
    s03_dm_ready = true;
    return true; /* TX受理；实际使能状态仍由后续真实反馈确认。 */
}

bool Arm_BenchSeqBusy(void)
{
    return s_seq.tt_track_owned || s_seq.tt_track_pause == 2u ||
           !(s_seq.phase == ARM_SEQ_IDLE || s_seq.phase == ARM_SEQ_DONE);
}

/* tt 腿忙（持轴运行中）：反向互斥用——ArmWork/Arm03 受理前拒 tt 忙。
 * 仅 tt_leg 且非终态算忙；台架 sq=1 等非 tt 序列不据此拒（沿原 armwork_busy 骨架）。 */

/* 一次性终态收据：ok 表示整段完成，holding 覆盖持料及释放未决，
 * placed 表示释放等待已结束（清臂失败仍保留入槽事实）。 */
bool Arm_BenchSeqTtPoll(uint8_t *ok, uint8_t *holding, uint8_t *placed)
{
    if (!s_seq_tt_started || s_seq.tt_track_owned || s_seq.tt_track_pause == 2u) { return false; }
    if (Arm_BenchSeqBusy()) { return false; }
    const uint8_t done = (s_seq.phase == ARM_SEQ_DONE) && s_seq.tt_placed;
    if (ok != NULL)      { *ok = done; }
    if (holding != NULL) { *holding = s_seq.tt_holding; }
    if (placed != NULL)  { *placed = s_seq.tt_placed; }
    s_seq_tt_started = 0u;
    s_seq.tt_leg = 0u;
    return true;
}

void Arm_BenchSeqAbort(void)
{
    s_place_only_mode = 0u;
    s_place_released_latch = 0u;
    s_item_place_ended = 0u;
    if (s_seq_mat_sample_jog &&
        (s03_active_valid || s03_slot.occupied || s03_stop_pending || s03_theta_hold_pend)) {
        Dbg_Printf("[SEQ] mat sample jog busy; wait\r\n");
        return;
    }
    s_seq_mat_sample_jog = 0u;
    if (s_seq.tt_track_owned) {
        arm_seq_tt_track_pause();
        s_seq.tt_track_pause = 2u; /* 读到实际位置不等于已撤销驱动器的在途目标。 */
        arm_seq_tt_track_stop(true);
    }
    if (s_seq.overlap_state != 0u) {   /* 重叠并发移动中止：停稳并释放底盘 owner */
        Motion_LocalFollowStop(true);
        (void)Motion_LocalFollowRelease();
        s_seq.overlap_state = 0u;
    }
    s_item_overlap_next_mm = 0.0f;
    s_item_place_ended = 0u;           /* 中止后帧锚/位置不可信，下一件走完整起步 */
    arm_fl_lf_release_if_owned(true);
    s_fl_place_stack_color = 0u;
    s_fl_stack_mat_color   = 0u;
    s_fl_place_wait        = 0u;
    s_fl_place_check_en    = 0u;
    if (s_seq.phase == ARM_SEQ_IDLE || s_seq.phase == ARM_SEQ_DONE) {
        arm_fl_x42_invalidate(2u);
        return;
    }
    if (arm_seq_place_sample_active() &&
        (s03_active_valid || s03_slot.occupied || s03_stop_pending || s03_theta_hold_pend)) {
        Dbg_Printf("[SEQ] sample jog busy; wait\r\n");
        return;
    }
    Dbg_Printf("[SEQ] abort %s\r\n", arm_seq_name(s_seq.phase));
    if (arm_seq_rotating() && s_seq.swing_ready != 0u) {
        DmFeedbackSnapshot_t fb;
        s_fl_need_theta_stop = 1u;
        s_fl_stop_gen        = 0u;
        if (DM_GetFeedbackSnapshot(&fb) && fb.valid && fb.generation &&
            (uint32_t)(HAL_GetTick() - fb.sampled_ms) <= ARM_FB_FRESH_MS &&
            isfinite(fb.theta_deg)) {
            s_fl_stop_gen = fb.generation;
            s_fl_stop_th  = fb.theta_deg;
            (void)arm03_send_theta((int32_t)lroundf(fb.theta_deg * 100.0f));
            (void)DM_RequestFeedback();
        }
    }
    if (s_seq.tt_leg) { s_seq.tt_reason = ARM_SEQ_TT_STOP_USER; arm_seq_tt_finish_failed(); }
    s_seq.phase = ARM_SEQ_IDLE;
}

bool Arm_SeqTakePlaceReleased(void)
{
    if (s_place_released_latch == 0u) { return false; }
    s_place_released_latch = 0u;
    return true;
}

bool Arm_FieldEmergencyReleaseGrip(void)
{
    return arm_seq_grip_us(s_seq_slot_open_us);
}

bool Arm_FieldIsPlaceTouchdown(void)
{
    return s_seq.touched_down != 0u;
}
