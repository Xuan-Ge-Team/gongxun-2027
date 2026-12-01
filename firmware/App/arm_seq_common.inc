/* ------------------------------------------------------------------
 * 取放公共函数：帧锚定、轴下发、互锁闸门、夹爪、日志
 * arm_seq_send_lift/tele/axes、升降与回转的互锁闸门、回转帧锚定、夹爪开度保护。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

static void arm_seq_tt_claim_vision(bool claimed)
{
    (void)claimed;
}

static void arm_seq_tt_finish_failed(void)
{
    if (!s_seq.tt_leg) { return; }
    if (s_seq.tt_track_owned) { s_seq.tt_track_pause = 2u; }
    arm_seq_tt_track_stop(true);
    s_seq.tt_aligned = 0u;
    s_seq_tt_station_aligned = false;
    arm_seq_tt_claim_vision(false);
}

/* B同色观测窗：ALIGN判驻停，TOUCH保留本次最后可见位置。 */
typedef struct { uint32_t tick; int16_t dx, dy; } ArmSeqTtSample_t;
static ArmSeqTtSample_t s_tt_win[ARM_SEQ_TT_WIN_N];

static int32_t arm_seq_theta_from_raw(int32_t raw_cdeg)
{
    /* DM驱动统一对命令加、对反馈减整圈偏移；不改变达妙已存的车头零点。 */
    return raw_cdeg - DM_PositionFrameTurns() * 36000;
}

/* 帧锚定：DM 断电重上电后多圈帧可能平移整圈（同一姿态三次读数 +17867/−17880/−17666）。
 * 起步时把"本帧实际反馈 − 起步侧名义常量"取最近整圈差记为帧基准；全部绝对目标 = 基准+常量，
 * 与反馈同帧。trim/return_offset 仍单独叠加。nominal 取起步**物理侧**常量：
 * 槽侧起步用 SRC_RAW_TH；环侧起步（sq=2/r/w）用**路径一致环位**
 * DST_RAW_TH+RING_TURN_CDEG（=54000，去程正路径到达环的别名）——主链去程走
 * 车头侧 +36633 到环，环侧实际反馈在 54000 等价帧；用裸 DST(−18000) 会多算
 * 72000 基准、槽侧目标超驱动域。反馈残差（<半圈）由 trim 吸收，不进基准。 */
static int32_t arm_seq_frame_anchor(int32_t fb_cdeg, int32_t nominal_raw_th)
{
    const int32_t d = fb_cdeg - arm_seq_theta_from_raw(nominal_raw_th);
    int32_t turns = d / 36000;
    if (d - turns * 36000 > 18000)  { turns++; }
    if (d - turns * 36000 < -18000) { turns--; }
    return turns * 36000;
}

static const char *arm_seq_name(ArmSeqPhase_t p)
{
    switch (p) {
    case ARM_SEQ_HOME:      return "home";
    case ARM_SEQ_PRE_SWING: return "pre_swing";
    case ARM_SEQ_WORK_PICK_SWING: return "work_pick_swing";
    case ARM_SEQ_PRE_APPROACH: return "pre_approach";
    case ARM_SEQ_PRE_SERVO: return "pre_servo";
    case ARM_SEQ_CHASSIS_ALIGN: return "chassis_align";
    case ARM_SEQ_PRE_LIFT:  return "pre_lift";
    case ARM_SEQ_PRE_RETURN: return "pre_return";
    case ARM_SEQ_OBSERVE:   return "observe";
    case ARM_SEQ_OBSERVE_SERVO: return "observe_servo";
    case ARM_SEQ_DESCEND:   return "descend";
    case ARM_SEQ_GRAB:      return "grab";
    case ARM_SEQ_LIFT:      return "lift";
    case ARM_SEQ_OUT_EXTEND: return "out_extend";
    case ARM_SEQ_SWING:     return "swing";
    case ARM_SEQ_WORK_APPROACH: return "work_approach";
    case ARM_SEQ_PLACE_CHECK: return "place_check";
    case ARM_SEQ_PLACE_APPROACH: return "place_approach";
    case ARM_SEQ_PLACE:     return "place";
    case ARM_SEQ_RELEASE:   return "release";
    case ARM_SEQ_CLEAR:     return "clear";
    case ARM_SEQ_REOBSERVE: return "reobserve";
    case ARM_SEQ_RESERVO:   return "reservo";
    case ARM_SEQ_REDESCEND: return "redescend";
    case ARM_SEQ_REGRAB:    return "regrab";
    case ARM_SEQ_RELIFT:    return "relift";
    case ARM_SEQ_RETURN_EXTEND: return "return_extend";
    case ARM_SEQ_RETURN:    return "return";
    case ARM_SEQ_HOME_APPROACH: return "home_approach";
    case ARM_SEQ_HOME_PLACE: return "home_place";
    case ARM_SEQ_HOME_RELEASE: return "home_release";
    case ARM_SEQ_TELE_PARK: return "tele_park";
    case ARM_SEQ_HOME_CLEAR: return "home_clear";
    case ARM_SEQ_TT_OBSERVE: return "tt_observe";
    case ARM_SEQ_TT_WATCH:   return "tt_watch";
    case ARM_SEQ_TT_PREDESC: return "tt_predesc";
    case ARM_SEQ_TT_ALIGN:  return "tt_align";
    case ARM_SEQ_TT_WAIT:    return "tt_wait";
    case ARM_SEQ_TT_TOUCH:   return "tt_touch";
    case ARM_SEQ_TT_GOTO_RAW_PREP: return "tt_goto_raw_prep";
    case ARM_SEQ_TT_GOTO_RAW: return "tt_goto_raw";
    case ARM_SEQ_TT_GOTO_RAW_EXTEND: return "tt_goto_raw_extend";
    case ARM_SEQ_REF_253:   return "ref253";
    case ARM_SEQ_PLACE_SERVO: return "place_servo";
    case ARM_SEQ_PLACE_SAMPLE: return "place_sample";
    default:                return "idle";
    }
}

/* 回升转期间必须释放升降电机。
 * 机械：丝杆倒置、升降电机固定在底盘 ⇒ 塔吊一回转，丝杆轴相对电机跟转，
 * 等于硬掰一个正在位置保持的电机 ⇒ 驱动器 Clog_Pro 直接堵转保护。
 * ⇒ pre_swing / swing / return 这三段内：① 不向 #5 发位置帧；② 先发一次失能让丝杆自由随转；
 *   转到位后重新使能再恢复位置保持。丝杆自锁（失电不下坠）。 */
static bool arm_seq_rotating(void)
{
    return s_seq.phase == ARM_SEQ_PRE_SWING || s_seq.phase == ARM_SEQ_WORK_PICK_SWING || s_seq.phase == ARM_SEQ_SWING ||
           s_seq.phase == ARM_SEQ_PRE_RETURN || s_seq.phase == ARM_SEQ_RETURN ||
           s_seq.phase == ARM_SEQ_TT_GOTO_RAW;
}

/* 读 #5 升降的有符号多圈计数（厂商 32 位无界值，取 position diag 原值）。
 * 释放期间不能用单圈相位：塔吊转 180° 就可能跨圈。 */
static bool arm_seq_lift_raw(int64_t *count_out)
{
    uint16_t single_turn = 0u;
    if (X42_ReadPositionRaw(ARM_ADDR_LIFT, &single_turn) != MOTOR_BUS_OK) { return false; }
    const volatile X42PositionDiag_t *d = &g_x42_position_diag[0];   /* addr5 ⇒ index0 */
    if (!d->valid) { return false; }
    *count_out = d->sign ? -(int64_t)d->magnitude : (int64_t)d->magnitude;
    return true;
}

/* 计数差 → 脉冲（与 Arm03Position_Convert 同一 25/512 比例、就近取整）。 */
static int32_t arm_seq_counts_to_pulse(int64_t c)
{
    const int64_t num = c * 25;
    return (int32_t)((num >= 0) ? ((num + 256) / 512) : ((num - 256) / 512));
}

static bool arm_seq_lift_reached(int32_t target_pulse, int32_t tol)
{
    int64_t lc = 0;
    if (!arm_seq_lift_raw(&lc)) { return false; }   /* 事务被挤忙：下一拍再试 */
    const int32_t lp = arm_seq_counts_to_pulse(lc);
    return lp <= target_pulse + tol && lp >= target_pulse - tol;
}

/* 视觉微调只在升降已停时开始；失能仍仅用于大角度转运。 */
static bool arm_seq_lift_stopped(void)
{
    int16_t rpm = 0;
    return X42_ReadSpeed(ARM_ADDR_LIFT, &rpm) == MOTOR_BUS_OK && rpm == 0;
}

static bool arm_seq_tele_read(int64_t *count_out)
{
    uint16_t single_turn = 0u;
    if (X42_ReadPositionRaw(ARM_ADDR_TELE, &single_turn) != MOTOR_BUS_OK) { return false; }
    const volatile X42PositionDiag_t *d = &g_x42_position_diag[1];   /* addr6 ⇒ index1 */
    if (!d->valid) { return false; }
    *count_out = d->sign ? -(int64_t)d->magnitude : (int64_t)d->magnitude;
    return true;
}

static bool arm_seq_tele_reached(int32_t target_pulse, int32_t tol)
{
    int64_t tc = 0;
    if (!arm_seq_tele_read(&tc)) { return false; }
    const int32_t tp = arm_seq_counts_to_pulse(tc) - s03_tele_origin_pulse;
    return tp <= target_pulse + tol && tp >= target_pulse - tol;
}

static bool arm_seq_tele_stopped(void)
{
    int16_t rpm = 0;
    return X42_ReadSpeed(ARM_ADDR_TELE, &rpm) == MOTOR_BUS_OK && rpm == 0;
}


/* 升降/回转互斥闸门（机械约束）：
 * 回转段分两段，两段的允许轴**互补**：
 *   段1（swing_ready==0）：升降到回转高度，伸缩可并行，θ保持。
 *   段2（swing_ready==1）：升降失能后回转，伸缩可与θ并行。 */
static bool arm_seq_lift_allowed(void)
{
    /* 视觉伺服允许 θ 小角微调，但不再同时重发升降位置命令。
     * 观察位由进入相位前已到位且停稳的 X42 持有，电机不失能。 */
    if (s_seq.phase == ARM_SEQ_PRE_SERVO || s_seq.phase == ARM_SEQ_RESERVO ||
        s_seq.phase == ARM_SEQ_OBSERVE_SERVO ||
        s_seq.phase == ARM_SEQ_TELE_PARK   /* 启动停远只动伸缩，升降使能持位不重发，免占总线 */
        || s_seq.phase == ARM_SEQ_PLACE_SERVO
    ) {
        return false;
    }
    return !arm_seq_rotating() || s_seq.swing_ready == 0u;
}

static bool arm_seq_theta_allowed(void)
{
    if (arm_seq_rotating()) { return s_seq.swing_ready != 0u; }
    return s_seq.phase == ARM_SEQ_PRE_SERVO || s_seq.phase == ARM_SEQ_RESERVO ||
           s_seq.phase == ARM_SEQ_OBSERVE_SERVO
        || s_seq.phase == ARM_SEQ_PLACE_SERVO
    ;
}

/* 升降按动作语义选档：下列四相位都以升降到位且停稳为退出条件，且只从升降已
 * 到位的相位进入（前有 800ms 夹爪动作或接近位停稳门），一段运动中途不换档；
 * 其余相位沿 Arm03 默认配置。 */
static bool arm_seq_send_lift(void)
{
    uint16_t vel = s03_config.axis[ARM03_LIFT].speed;
    uint8_t  acc = s03_config.axis[ARM03_LIFT].acc;
    /* 行程类升降（槽内下探取料/观察/放置接近/放后抬起）用 fm=lspd 速度档
     * 和快加速度 250。最后接触段（PLACE/HOME_PLACE）和取回末段
     * 仍走下面 switch 的慢档；转盘观察位只提加速度不改速度。 */
    switch (s_seq.phase) {
    case ARM_SEQ_DESCEND:
    case ARM_SEQ_OBSERVE:
    case ARM_SEQ_PLACE_APPROACH:
    case ARM_SEQ_CLEAR:
        vel = s_fl_lift_speed_rpm;
        acc = 250u;
        break;
    case ARM_SEQ_TT_OBSERVE:
        acc = 250u;
        break;
    default:
        break;
    }
    switch (s_seq.phase) {
    case ARM_SEQ_LIFT:
    case ARM_SEQ_RELIFT:     vel = ARM_SEQ_HELD_LIFT_RPM; acc = ARM_SEQ_HELD_ACC; break;
    case ARM_SEQ_PLACE:
    case ARM_SEQ_HOME_PLACE:
    case ARM_SEQ_REDESCEND:  /* 取回末段走慢档 */
                              vel = ARM_SEQ_NEAR_DESC_RPM; acc = ARM_SEQ_HELD_ACC; break;
    case ARM_SEQ_TT_PREDESC:
    case ARM_SEQ_TT_TOUCH:   vel = ARM_SEQ_TT_DESCEND_RPM; acc = ARM_SEQ_TT_DESCEND_ACC; break;
    case ARM_SEQ_HOME_CLEAR: vel = ARM_SEQ_TT_DESCEND_RPM; acc = ARM_SEQ_TT_DESCEND_ACC; break; /* 空爪归顶快升 */
    default: break;
    }
    if (s_seq.phase == ARM_SEQ_REDESCEND && s_fl_redesc_fast) {
        vel = s_fl_lift_speed_rpm;   /* 取回下探前段快降，末段 27mm 才切慢档 */
        acc = 250u;
    }
    return arm03_send_lift_tele_va(0u, s_seq.lift, vel, acc);
}

static bool arm_seq_send_tele(void)
{
    if (s_seq.tt_track_pause == 2u) {
        return X42_StopNow(ARM_ADDR_TELE) == MOTOR_BUS_OK;
    }
    uint16_t vel = s03_config.axis[ARM03_TELE].speed;
    uint8_t acc = s03_config.axis[ARM03_TELE].acc;
    switch (s_seq.phase) {
    case ARM_SEQ_RELIFT:
        /* B夹后回缩用快档（ inward 安全），与抬升同步完成；A链沿原转运档。 */
        if (s_seq.tt_leg) { vel = ARM_SEQ_TT_RETRACT_RPM; acc = ARM_SEQ_TRAVEL_TELE_ACC; break; }
        /* fall through */
    case ARM_SEQ_RETURN:
        /* B回转中并行外伸避让用快档；A链沿原转运档。 */
        if (s_seq.tt_leg) { vel = ARM_SEQ_TT_EXTEND_RPM; acc = ARM_SEQ_TRAVEL_TELE_ACC; break; }
        if (!s_seq.tt_leg) { acc = ARM_SEQ_TRAVEL_TELE_ACC; break; }
        break;
    case ARM_SEQ_RETURN_EXTEND:
        if (s_seq.tt_leg) { vel = ARM_SEQ_TT_EXTEND_RPM; acc = ARM_SEQ_TRAVEL_TELE_ACC; }
        break;
    case ARM_SEQ_HOME_APPROACH:
        /* B落槽接近：回缩位→H263 inward 与回缩同向，快档抢时间；
         * A链沿原转运档。 */
        if (s_seq.tt_leg) { vel = ARM_SEQ_TT_RETRACT_RPM; acc = ARM_SEQ_TRAVEL_TELE_ACC; }
        else              { acc = ARM_SEQ_TRAVEL_TELE_ACC; }
        break;
    case ARM_SEQ_GRAB:
    case ARM_SEQ_HOME_PLACE:
    case ARM_SEQ_HOME_RELEASE:
        if (s_seq.tt_leg) { vel = ARM_SEQ_TT_HELD_TELE_RPM; }
        break;
    case ARM_SEQ_PRE_SWING:
    case ARM_SEQ_WORK_PICK_SWING:
    case ARM_SEQ_TT_GOTO_RAW_PREP:
    case ARM_SEQ_TT_GOTO_RAW:
    case ARM_SEQ_TT_GOTO_RAW_EXTEND:
    case ARM_SEQ_PRE_APPROACH:
    case ARM_SEQ_PRE_RETURN:
    case ARM_SEQ_OBSERVE:
    case ARM_SEQ_LIFT:
    case ARM_SEQ_OUT_EXTEND:
    case ARM_SEQ_SWING:
    case ARM_SEQ_WORK_APPROACH:
    case ARM_SEQ_REOBSERVE:
        acc = ARM_SEQ_TRAVEL_TELE_ACC;
        break;
    default: break;
    }
    return arm03_send_lift_tele_va(1u, s_seq.tele, vel, acc);
}

/* 重使能启动确认：release→停稳→0.4s→重使能→立即大差值位置命令时，X42 驱动器可能拒收
 * 4.5~7s 后才突然受理（期间零 txerr、位置命令重发全 OK——固件发送链无失败，
 * 属驱动器侧使能受理/保护恢复窗）。处置=未动探测：每 2s 读实际 lp，未离开出发基准
 * 则重发使能帧（幂等；Emm42 保护态清除=重新使能），一旦启动即退出。 */

/* 发三轴绝对目标；失败只记账（下一拍重发自动补上，XAUT 同款）。 */
static void arm_seq_send_axes(void)
{
    uint8_t errs = 0u;
    /* θ：回转段段1 内绝不下发：进入回转相位就发 θ 会早于升降失能
     * → 一边归顶一边转，正是要禁的组合。 */
    if (arm_seq_theta_allowed()) {
        /* 回转段用提速档（sq=S 现场覆盖 30..150）；微调/其余相位原速。
         * 旋转时 theta_allowed 已含 swing_ready 门，互锁次序不变。 */
        const bool ok = arm_seq_rotating()
            ? arm03_send_theta_speed(s_seq.th, s_seq_swing_speed)
            : arm03_send_theta(s_seq.th);
        if (!ok) { errs++; }   /* CAN，不占 X42 总线 */
        else if (arm_seq_rotating() && !s_seq.swing_cmd_sent) {
            s_seq.swing_cmd_sent = 1u;
            s_seq.swing_cmd_ms = HAL_GetTick();
        }
    }
    /* MotorBus 是异步单事务：同一拍连发两帧时第二帧直接 MOTOR_BUS_BUSY 被拒。
     * ⇒ 一拍只发一轴，升降/伸缩按拍轮转，两轴各 10Hz。 */
    s_seq.x42_turn ^= 1u;
    if (s_seq.x42_turn == 0u) {
        if (arm_seq_lift_allowed()) {
            if (!arm_seq_send_lift()) { errs++; }
        }
    } else if (s_fl_x42_quiet != 0u) {
        /* 底盘并行直行切环期间伸缩目标已锁定持位，不重发，让出半双工总线 */
    } else if (s_seq.overlap_state != 0u && s_seq.phase == ARM_SEQ_RETURN) {
        /* 取回并行：回转送原槽期间底盘轮 I/O 占用 X42 单总线。tele 已在 rot_tele
         * 持位（位置模式 latch），暂停冗余重发让出总线，避免轮反馈读被挤忙致新鲜度
         * 失效、LocalFollow 早停。 */
    } else {
        if (!arm_seq_send_tele()) { errs++; }
    }
    if (errs != 0u) {
        s_seq.send_errs++;
        const uint32_t t = HAL_GetTick();
        if ((uint32_t)(t - s_seq.t_txlog_ms) >= 1000u) {
            s_seq.t_txlog_ms = t;
            Dbg_Printf("[SEQ] txerr tele=%u th=%ld lt=%ld origin=%ld\r\n",
                       (unsigned)s_seq_tele_tx, (long)s_seq.th,
                       (long)s_seq.lift, (long)s03_tele_origin_pulse);
        }
    }
}

/* 500ms 一行：p/ms=当前相位及耗时，a/c=实际/目标 native cdeg，
 * f=角反馈有效且在原300ms内，s=达妙状态码（0失能/1使能/8-E保护，255无快照）；
 * 卡住时区分电机侧因素与链路/视觉因素。串口重连后也能区分准备段与视觉段。
 * lp/tp=升降/伸缩实际脉冲（-1=该拍读数无效。行尾追加，原字段顺序不变）。 */
static void arm_seq_thlog(void)
{
    const uint32_t t = HAL_GetTick();
    if ((uint32_t)(t - s_seq.t_thlog_ms) < 500u) { return; }
    s_seq.t_thlog_ms = t;
    DmFeedbackSnapshot_t snap;
    float fb = 0.0f;
    const bool have = DM_GetFeedbackSnapshot(&snap);
    const bool ok = have && snap.valid && snap.generation &&
        (uint32_t)(t - snap.sampled_ms) <= ARM_FB_FRESH_MS && isfinite(snap.theta_deg);
    if (ok) { fb = snap.theta_deg; }
    int64_t raw = 0;
    long lp = -1, tp = -1;
    /* 500ms 诊断日志只读内存缓存，不抢发阻塞 USART1 事务，为四轮闭环让出总线 */
    (void)raw;
    const volatile X42PositionDiag_t *dl = &g_x42_position_diag[0];
    const volatile X42PositionDiag_t *dt = &g_x42_position_diag[1];
    if (dl->valid) {
        const int64_t lc = dl->sign ? -(int64_t)dl->magnitude : (int64_t)dl->magnitude;
        lp = (long)arm_seq_counts_to_pulse(lc);
    }
    if (dt->valid) {
        const int64_t tc = dt->sign ? -(int64_t)dt->magnitude : (int64_t)dt->magnitude;
        tp = (long)(arm_seq_counts_to_pulse(tc) - s03_tele_origin_pulse);
    }
    Dbg_Printf("[TH] p=%s ms=%lu a=%ld c=%ld f=%u s=%u lp=%ld tp=%ld\r\n",
               arm_seq_name(s_seq.phase), (unsigned long)(t - s_seq.t_phase_ms),
               (long)lroundf(fb * 100.0f), (long)s_seq.th, (unsigned)ok,
               (unsigned)(have ? snap.motor_status : 0xFFu), lp, tp);
}

static bool arm_seq_release_lift(void)
{
    int64_t mark = 0;
    /* 失能前记实测位置，供回转后、重新使能前核对倒拖量。 */
    if (!arm_seq_lift_raw(&mark)) { return false; }
    s_seq.lift_mark = mark;
    if (!arm_set_lift_enabled(0u)) { return false; }
    s_seq.lift_marked = 1u;
    s_seq.swing_ready = 1u;          /* 从这一刻起：回转与升降互斥生效 */
    s_seq.swing_cmd_sent = 0u;
    s_seq.swing_near_valid = 0u;
    /* 计时从"真正开始转"起算，不含前面的归顶时间。 */
    s_seq.t_phase_ms = HAL_GetTick();
    s_seq.t_hold_ms  = s_seq.t_phase_ms;
    Dbg_Printf("[SEQ] lift released (mark=%ld ok=%u) -> swing\r\n",
               (long)mark, (unsigned)s_seq.lift_marked);
    /* 转盘腿：回缩位（grab−40mm）直接回转并保持到落槽，不再外伸折返——该距离磕不到车上物件，
     * 省整段外伸、落槽行程更短。 */
    return true;
}

/* 回转方向固定：去环、回槽都走车头侧（负方向）；回程再退一整圈（-72000 = 360 机械度，
 * 绕线方向不变）。以**当前实际 θ**为起点，只加固定的机械相对角 —— 整圈帧翻转不会改变物理侧。 */
static int32_t arm_seq_theta_now(void)
{
    int32_t current = s_seq.th;
    DmFeedbackSnapshot_t fb;
    if (DM_GetFeedbackSnapshot(&fb) && fb.valid && fb.generation &&
        (uint32_t)(HAL_GetTick() - fb.sampled_ms) <= ARM_FB_FRESH_MS &&
        isfinite(fb.theta_deg)) {
        current = (int32_t)lroundf(fb.theta_deg * 100.0f);
    }
    return current;
}

/* 统一规范车头半圆弧：始终把目标映射到与当前姿态同一 72000 机械圈的前侧半圆
 * （[-36000, +36000) 相对车头 0°），任意槽↔工作区往返必然经车头(0)通过，
 * 绝不因槽1(-25011)→工作区(+18426) 跨度 +43437 > 半圈而被最短角反绕进车尾±36000拉断线束。
 * 就近取圈+锚定帧即为正确语义（多圈漂移时保持当前圈等价，不强制归一规范窗——
 * 那会命令跨圈大旋转绕尾）。 */
static int32_t arm_seq_front_swing_to(int32_t target)
{
    const int32_t current = arm_seq_theta_now();
    const int32_t front = s_seq.frame_base + arm_seq_theta_from_raw(0);
    const int32_t dc = current - front;
    int32_t kc = dc / ARM_SEQ_RING_TURN_CDEG;
    if (dc - kc * ARM_SEQ_RING_TURN_CDEG > ARM_SEQ_RING_TURN_CDEG / 2)  { kc++; }
    if (dc - kc * ARM_SEQ_RING_TURN_CDEG < -ARM_SEQ_RING_TURN_CDEG / 2) { kc--; }
    const int32_t dt = target - front;
    int32_t kt = dt / ARM_SEQ_RING_TURN_CDEG;
    if (dt - kt * ARM_SEQ_RING_TURN_CDEG > ARM_SEQ_RING_TURN_CDEG / 2)  { kt++; }
    if (dt - kt * ARM_SEQ_RING_TURN_CDEG < -ARM_SEQ_RING_TURN_CDEG / 2) { kt--; }
    const int32_t to = target + (kc - kt) * ARM_SEQ_RING_TURN_CDEG;
    Dbg_Printf("[SEQ] swing from=%ld d=%ld to=%ld\r\n",
               (long)current, (long)(to - current), (long)to);
    return to;
}

/* 序列爪写统一入口：上电后舵机通道可能从未使能，裸 Servo_SetUs 静默无效而日志照打
 * ——整链下探合爪无动作。与台架路径（Arm_BenchGripSetUs 等）同款 enable-aware。 */
static bool arm_seq_grip_us(uint16_t us)
{
    /* 槽侧硬约束：物料槽侧爪开度永不超观察开合度 slot_open
     * （us 越小越开；钳 us>=slot_open），防碰相邻料/槽壁。回转后/落槽链相位强制。 */
    switch (s_seq.phase) {
    case ARM_SEQ_RETURN:
    case ARM_SEQ_HOME_APPROACH:
    case ARM_SEQ_HOME_PLACE:
    case ARM_SEQ_HOME_RELEASE:
    case ARM_SEQ_HOME_CLEAR:
        if (us < s_seq_slot_open_us) { us = s_seq_slot_open_us; }
        break;
    default: break;
    }
    if (!Servo_IsEnabled()) { return Servo_EnableUs(us); }
    Servo_SetUs(us);
    return true;
}

static void arm_fl_align_damp_reset(void);
/* 地面深度对准点（像素）：底盘把目标对到夹爪实际所在点，而不是画面中心。fm=aim 现场可改。 */
static int32_t s_fl_aim_floor_dx = FIELD_FLOOR_AIM_DX_PX;
static int32_t s_fl_aim_floor_dy = FIELD_FLOOR_AIM_DY_PX;
static int32_t s_fl_aim_stack_dx = FIELD_STACK_AIM_DX_PX;
static int32_t s_fl_aim_stack_dy = FIELD_STACK_AIM_DY_PX;
void Arm_FieldSetAim(int32_t floor_dx, int32_t floor_dy)
{
    s_fl_aim_floor_dx = floor_dx;
    s_fl_aim_floor_dy = floor_dy;
}
void Arm_FieldGetAim(int32_t *floor_dx, int32_t *floor_dy)
{
    *floor_dx = s_fl_aim_floor_dx;
    *floor_dy = s_fl_aim_floor_dy;
}
