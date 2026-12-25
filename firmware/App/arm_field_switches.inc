/* ------------------------------------------------------------------
 * 现场开关：任务层与臂层之间传递的开关和参数
 * Arm_Field* / Arm_Seq* 的读写函数和小工具，整车任务（field_mission.c）通过它们下指令、取状态。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

static bool arm_seq_place_sample_active(void)
{
    return s_seq.phase == ARM_SEQ_PLACE_SAMPLE;
}

static uint16_t s_seq_slot_open_us = ARM_SEQ_GRIP_SLOT_OPEN;   /* 现场 sq=g<us> 调 */
static int32_t s_seq_trim_th = 500; /* 源端 θ 微调（cdeg） */
static int32_t s_seq_return_offset_th = -200; /* 仅回槽放料修正：往车尾物理1°=电机-200cdeg（+向走车头侧去环） */
/* 只调回车放料半径；默认88不变，sq=H仅在空闲时修改，取料视觉及内侧0边界保持。 */
static int32_t s_seq_home_tele = ARM_SEQ_HOME_TELE;
/* 回转前的外伸工作位 */
static int32_t s_seq_rot_tele = FIELD_TT_ROT_TELE_P;
/* 1=现场已确认：编译期不再是占位默认值 3600p，或运行期用 sq=x 实测确认。 */
static uint8_t s_seq_rot_tele_confirmed = (FIELD_TT_ROT_TELE_P != ARM_SEQ_ROT_TELE_DEF) ? 1u : 0u;
static uint8_t s_seq_rot_tele_warned = 0u;      /* 未确认只告警一次，防每个回转相位刷屏 */
static uint8_t s_seq_lift_tele_armed;      /* 槽壁保护：LIFT 相位升降升过离壁间隙后置 1 才放行外伸 */
/* 回转准备升降高度（sq=T<pulse> 覆盖） */
static int32_t s_seq_swing_lift = 21333;
/* 环侧观察/CLEAR/REOBSERVE 高度（sq=O<pulse> 覆盖）；槽侧 OBSERVE 固定 24000 不跟随（槽侧M标定域）。 */
static int32_t s_seq_ring_observe_lift = 26650;
/* 回转 θ 速度现场覆盖（sq=S<电机°/s>）。范围钳 [30,150]。观察到位/到位门不变，只改回转段速度。 */
static float s_seq_swing_speed = ARM_SEQ_SWING_SPEED;
/* 工作区放置/取回深度（PLACE 与 REDESCEND 共用）；现场用 `sq=d<pulse>` 调，不重烧。 */
static int32_t s_seq_work_contact = ARM_SEQ_WORK_CONTACT;
static bool arm_seq_rotating(void);
static int32_t s_fl_work_contact_base = FIELD_WORK_CONTACT_LIFT_P;
static int32_t s_seq_work_trim_th     = FIELD_ARM_WORK_TRIM_CDEG;

void Arm_BenchSeqTrimWorkTheta(int32_t cdeg)
{
    s_seq_work_trim_th = cdeg;
}

bool Arm_SeqOverlapFailed(void)
{
    return s_seq.overlap_failed != 0u;
}

/* ---- 流程参数（fm= 可调） ---- */
static uint16_t s_fl_lift_speed_rpm = FIELD_LIFT_TRAVEL_RPM;   /* fm=lspd */
static uint8_t  s_fl_redesc_fast;      /* 取回下探前段（快档）进行中 */
static uint8_t  s_fl_release_now;      /* 进回转相位时直接释放升降，不重查四道串口 */
static uint8_t  s_fl_align_skip;       /* 本件免底盘对环（同站已对准过，field_mission 每件前设置） */
static uint8_t  s_fl_align_ok;         /* 最近一次底盘对环是收敛完成（非 6s 上限放行） */
static uint8_t  s_fl_align_latched;    /*  同工位持效收敛标志（不被 TakeAlignOk 消费清零） */
static uint8_t  s_fl_tt_align_ok;      /* 最近一次转盘对弧是真收敛完成（供 RAW 位姿重锚定） */
static uint8_t  s_fl_x42_quiet;        /* 底盘并行直行期间臂不占 X42 总线 */
static uint8_t  s_fl_ttq;              /* 转盘第 2/3 件：回转中外伸 + 跳过观察直接预降 */
static uint32_t s_fl_vs_rej_ms;        /* 视觉拒收诊断日志节流 */

bool Arm_FieldSetLiftSpeed(uint16_t rpm)
{
    if (rpm < FIELD_LIFT_SPEED_MIN_RPM || rpm > FIELD_LIFT_SPEED_MAX_RPM) { return false; }
    s_fl_lift_speed_rpm = rpm;
    return true;
}
uint16_t Arm_FieldGetLiftSpeed(void) { return s_fl_lift_speed_rpm; }

void Arm_FieldSetAlignSkip(bool skip) { s_fl_align_skip = skip ? 1u : 0u; }

/* 读走"本次对环收敛"标志：true 之后自动清零，下一件重新累计。 */
bool Arm_FieldTakeAlignOk(void)
{
    const bool ok = s_fl_align_ok != 0u;
    s_fl_align_ok = 0u;
    return ok;
}

void Arm_FieldSetAlignLatched(bool latched) { s_fl_align_latched = latched ? 1u : 0u; }

/* 空爪回转是否已真正开始（回转相位且升降已释放）。field_mission 用它决定何时发底盘并行直行。 */
bool Arm_FieldSwingStarted(void)
{
    return arm_seq_rotating() && s_seq.swing_ready != 0u;
}

bool Arm_FieldPreReturnStarted(void)
{
    return s_seq.phase == ARM_SEQ_PRE_RETURN && s_seq.swing_ready != 0u;
}

bool Arm_FieldReturnStarted(void)
{
    return s_seq.phase == ARM_SEQ_RETURN && !s_seq.tt_leg && s_seq.swing_ready != 0u;
}

bool Arm_FieldTakeTtAlignOk(void)
{
    const bool ok = s_fl_tt_align_ok != 0u;
    s_fl_tt_align_ok = 0u;
    return ok;
}

void Arm_FieldSetX42Quiet(bool quiet) { s_fl_x42_quiet = quiet ? 1u : 0u; }

void Arm_FieldSetTtQuick(bool enable) { s_fl_ttq = enable ? 1u : 0u; }

bool Arm_FieldIsPreGrab(void)
{
    return !s_seq.tt_holding &&
           (s_seq.phase == ARM_SEQ_PRE_RETURN ||
            s_seq.phase == ARM_SEQ_OBSERVE ||
            s_seq.phase == ARM_SEQ_DESCEND);
}

/* ---- 一工位只对一次 ---- */
static uint8_t  s_fl_stack_ring_first;  /* 任务层请求：码垛到站首件先对环再对料心（每件放置前重设） */
static uint8_t  s_fl_stack_mat_color;   /* 环段期间暂存的料心色 1..6，环段走完切料心段时取回 */
static uint8_t  s_fl_shift_after;       /* 任务层请求：精对完持料切环，切完停稳才下放（field_mission 置/清） */
static uint8_t  s_fl_place_wait;        /* 臂侧正持料等待上述切环；请求撤销后补发下放目标 */
static uint8_t  s_fl_fine_pending;      /* 254 收口修正待任务层读走 */
static int32_t  s_fl_fine_acc;
static uint8_t  s_fl_still_valid;       /* 254 回转落窗标记：两份不同反馈跨 60ms 仍在窗内 = 停稳 */
static uint32_t s_fl_still_ms;
static uint32_t s_fl_settled_ms;        /* 254 真正满足停稳时长(60ms)的时刻 */
static uint8_t  s_fl_fit_prev_valid;    /* 停稳后上一帧读数（等车上滤波拖尾过去） */
static int32_t  s_fl_fit_dx, s_fl_fit_dy;
static int32_t  s_fl_place_prev_dx;     /* 254 符号翻转阻尼 */
static float    s_fl_place_damp = 1.0f;
static uint8_t  s_fl_align_relaxed;     /* 对环已切降阈值重试一次 (profile=11) */
static uint8_t  s_fl_align_lf_owned;    /* 对环期间持有 Motion_LocalFollow 事务 */
static uint32_t s_fl_align_hold_ms;     /* ±3px 死区内连续静止计时起点 */
static uint8_t  s_fl_still_same_cnt;    /* DM 反馈连续不变次数 */
static float    s_fl_still_last_th;     /* 上一帧反馈角度 */
static uint16_t s_fl_still_last_gen;    /* 上一帧反馈代次 */
static uint8_t  s_fl_servo_relaxed;     /* 254 精对已降阈值重试一次 (profile=250) */
static uint8_t  s_fl_place_check_en;    /* 下放前视觉确认开关 */
static uint8_t  s_fl_place_ref_ring;    /* 校验参考环号 (1..3) */
static uint8_t  s_fl_place_ref_is_mat;  /* 0=空环(mode=2), 1=邻位已放料(mode=1) */
static uint8_t  s_fl_place_mat_color;   /* 参考物料色号 1..6 */
static uint8_t  s_fl_place_chk_relaxed; /* 下放前确认已切降阈值重试一次 (profile=12/251) */
static uint8_t  s_fl_place_chk_done;    /* 本件下放前确认已通过 */
static uint8_t  s_fl_place_chk_corr;    /* 复核正在连续速度纠偏 */
static uint32_t s_fl_chk_settle_t0_ms;  /*  进复核/切环停稳基准时刻 */
static uint32_t s_fl_chk_first_ms;      /*  跳过静置/首2帧后的计时起点 */
static uint8_t  s_fl_chk_skip_cnt;      /*  已丢弃进入后有效输出帧计数 */
static uint8_t  s_fl_chk_prev_valid;    /*  料顶上一帧差值已锁定 */
static int32_t  s_fl_chk_prev_dx;       /*  料顶上一帧 edx */
static int32_t  s_fl_chk_prev_dy;       /*  料顶上一帧 edy */
static uint32_t s_fl_srv_log_ms;        /*  2Hz 对环/复核轨迹日志节流 */

void Arm_FieldSetStackRingFirst(bool first) { s_fl_stack_ring_first = first ? 1u : 0u; }
void Arm_FieldSetShiftAfterPlace(bool enable) { s_fl_shift_after = enable ? 1u : 0u; }

void Arm_FieldSetPlaceCheck(bool enable, uint8_t ref_ring, bool ref_is_mat, uint8_t mat_color)
{
    s_fl_place_check_en    = enable ? 1u : 0u;
    s_fl_place_ref_ring    = ref_ring;
    s_fl_place_ref_is_mat  = ref_is_mat ? 1u : 0u;
    s_fl_place_mat_color   = mat_color;
    s_fl_place_chk_relaxed = 0u;
    s_fl_place_chk_done    = 0u;
    s_fl_place_chk_corr    = 0u;
    s_fl_chk_settle_t0_ms  = 0u;
    s_fl_chk_first_ms      = 0u;
    s_fl_chk_skip_cnt      = 0u;
    s_fl_chk_prev_valid    = 0u;
    s_fl_chk_prev_dx       = 0;
    s_fl_chk_prev_dy       = 0;
}

bool Arm_FieldFastLoop(void)
{
    return s_seq.phase == ARM_SEQ_CHASSIS_ALIGN || s_seq.phase == ARM_SEQ_PLACE_CHECK;
}

static void arm_fl_lf_release_if_owned(bool failed)
{
    if (s_fl_align_lf_owned != 0u) {
        Motion_LocalFollowStop(failed);
        s_fl_align_lf_owned = Motion_LocalFollowRelease() ? 0u : 4u;
    }
}

static void arm_fl_calc_chassis_vel(int32_t dx, int32_t dy, int32_t adb, bool force_x,
                                    float vmin_mm_s, float *vf_out, float *vl_out)
{
    const float f_sign = (s_seq_chassis_gfwd < 0.0f) ? -1.0f : 1.0f;
    const float l_sign = (s_seq_chassis_glat < 0.0f) ? -1.0f : 1.0f;
    float vf = (force_x || labs(dx) >= adb) ? (f_sign * FIELD_ALIGN_SERVO_KP * (float)dx) : 0.0f;
    float vl = (labs(dy) >= adb) ? (l_sign * FIELD_ALIGN_SERVO_KP * (float)dy) : 0.0f;
    if (vf != 0.0f && fabsf(vf) < vmin_mm_s) {
        vf = (vf > 0.0f) ? vmin_mm_s : -vmin_mm_s;
    }
    if (vl != 0.0f && fabsf(vl) < vmin_mm_s) {
        vl = (vl > 0.0f) ? vmin_mm_s : -vmin_mm_s;
    }
    if (vf >  FIELD_ALIGN_SERVO_VMAX_MM_S) { vf =  FIELD_ALIGN_SERVO_VMAX_MM_S; }
    if (vf < -FIELD_ALIGN_SERVO_VMAX_MM_S) { vf = -FIELD_ALIGN_SERVO_VMAX_MM_S; }
    if (vl >  FIELD_ALIGN_SERVO_VMAX_MM_S) { vl =  FIELD_ALIGN_SERVO_VMAX_MM_S; }
    if (vl < -FIELD_ALIGN_SERVO_VMAX_MM_S) { vl = -FIELD_ALIGN_SERVO_VMAX_MM_S; }
    *vf_out = vf;
    *vl_out = vl;
}

/* 码垛放置即停（sq=3）：车槽取料→环台放完→空爪回车槽待下次取料叠放，
 * 不从环里取回。独立静态，Arm_BenchSeqStart 的 memset 不清；CLEAR→RETURN 而非 REOBSERVE。 */
static uint8_t s_place_only_mode;
static uint8_t s_item_place_ended;   /* 上一放置件完成停环侧观察位（下一件跳回零衔接） */
static uint8_t s_place_released_latch; /* 进入过 ARM_SEQ_RELEASE 锁存（不受 s_seq memset 影响） */

static void arm_fl_fail_place(const char *reason)
{
    arm_fl_lf_release_if_owned(true);
    s_fl_place_wait        = 0u;
    s_fl_shift_after       = 0u;
    s_fl_stack_mat_color   = 0u;
    s_fl_place_stack_color = 0u;
    s_fl_place_check_en    = 0u;
    s_place_only_mode      = 0u;
    s_item_place_ended     = 0u;
    Dbg_Printf("[SEQ] place FAIL reason=%s\r\n", reason ? reason : "unknown");
    s_seq.phase = ARM_SEQ_IDLE;
}

static void arm_fl_update_ring_calib(uint16_t pitch_px)
{
    if (pitch_px >= 60u && pitch_px <= 260u && s_seq_ring_pitch_px != (int32_t)pitch_px) {
        const int32_t old_p = s_seq_ring_pitch_px;
        s_seq_ring_pitch_px = (int32_t)pitch_px;
        const float mag = FIELD_RING_PITCH_MM / (float)pitch_px;
        if (s_seq_chassis_gfwd != 0.0f) {
            s_seq_chassis_gfwd = (s_seq_chassis_gfwd < 0.0f) ? -mag : mag;
        }
        if (s_seq_chassis_glat != 0.0f) {
            s_seq_chassis_glat = (s_seq_chassis_glat < 0.0f) ? -mag : mag;
        }
        if (old_p <= 0 || labs(old_p - (int32_t)pitch_px) >= 4) {
            Dbg_Printf("[SEQ] B2 pitch=%upx scale=%.3fmm/px\r\n",
                       (unsigned)pitch_px, (double)mag);
        }
    }
}

/* 读走"254 收口修正"：持料到工作侧准备下放时锁存一次（254 对准/6s 放行=累计 θ 修正，
 * 没走 254 的件=0），读后清零。任务层把它记入工作侧偏置，后续件不再看图。 */
bool Arm_FieldTakeFineTheta(int32_t *acc_cdeg)
{
    if (s_fl_fine_pending == 0u) { return false; }
    s_fl_fine_pending = 0u;
    if (acc_cdeg != NULL) { *acc_cdeg = s_fl_fine_acc; }
    return true;
}

static inline int32_t arm_seq_dst_raw(void)
{
    return ARM_SEQ_DST_RAW_TH + s_seq_work_trim_th;
}
static int32_t s_seq_src_contact  = ARM_SEQ_LIFT_CONTACT;   /* 车上/源端接触深度，现场 sq=c<pulse> 调 */
/* 转盘工位高度：观察/接近/接触位属本工位，槽侧 tele263/环侧接触不套用。
 * 预降默认=环侧观察位同高 29333（转盘物料顶面≈顶下156mm，此高度顶下≈50.5mm，
 * 垂直余量~106mm）；sq=P 可覆盖/设 0 兜底。抓取位 0=未配置（sq=B 拒绝）。
 * 档与夹持窗均为现场回填项，sq=b/P/Q/W 覆盖。 */
static int32_t s_seq_tt_observe_lift = 29333;
static int32_t s_seq_tt_predesc_lift = 49468;  /* 预夹取高度（K=533.3p/mm）；
                                                * 由 SiTtLegCalibration 注入；sq=P 覆盖。 */
static int32_t s_seq_tt_grab_lift;
static int32_t s_seq_tt_grip_px = ARM_SEQ_TT_GRIP_PX_DEF;
static int32_t s_seq_grip_grab_us = ARM_GRIP_GRAB_US; /* 夹料闭爪us（sq=G覆盖；默认1680） */
static float s_seq_tt_glat; /* B横移增益：dy(px)→lat(mm)=深度轴靠近/远离台面 */
static float s_seq_tt_gfwd; /* B前进增益：dx(px)→fwd(mm)=沿环排方向 */
static uint8_t s_seq_tt_color = 1u;  /* B目标色（sq=B<色>：1红2黄4绿；默认红，由任务色传入） */
/* 转盘腿收据：StartTurntable 闩锁started，TtPoll 一次性消费。
 * DONE/abort/超时均保留持料和入槽事实到收据消费。 */
static uint8_t s_seq_tt_started;
/* RAW 首件记录同站工作位。对弧失效时保留轴锚，供本件从实际姿态重试。 */
static int32_t s_seq_tt_station_th, s_seq_tt_station_tele;
static bool s_seq_tt_station_aligned, s_seq_tt_station_anchor_valid;
static uint8_t s_seq_tt_slot = 2u;
/* 三色连续闭环批次队列（放完一色立即衔接下一色，不回idle等命令）。
 * 独立静态，StartTurntable 的 memset(&s_seq) 不清它；HOME_CLEAR→DONE 同拍消费下一色。 */
static uint8_t s_seq_tt_queue[3];
static uint8_t s_seq_tt_queue_n;
static uint8_t s_seq_tt_queue_idx;
/* 单色连续整流程码垛（sq=3<n>，n层）：放完层i同拍自动回车槽取料叠层i+1，
 * 层接触逐层抬一个料高（80mm=42640p）。独立静态，memset 不清。 */
static uint8_t s_stack_total;
static uint8_t s_stack_cur;
static int32_t s_stack_height_p = 42640;   /* 单件料高80mm×533p/mm */
static int32_t s_stack_base_contact;
static void arm_seq_place_only_finish(void);
static void arm_seq_tt_track_stop(bool failed);
