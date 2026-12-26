/* ------------------------------------------------------------------
 * 取放参数表、相位枚举、状态结构
 * 死区、速度、高度、增益矩阵等全部取放参数，以及相位枚举和 s_seq 状态结构。
 * 本文件由 arm.c 按顺序包含，不要单独编译，也不要调换顺序。
 * ------------------------------------------------------------------ */

/* ==== 视觉闭环取放（相位机）====
 * 设计原则：链路闭环必须靠视觉，标定只负责把目标大致送进相机视野。结构参考 XAUT Tower_task：
 *   ① 粗定位只负责把料放进相机视野（固定姿态 + 固定延时，标定允许只是"大概"）；
 *   ② 精对中每周期发一次 VISION_REQUEST，用回帧像素误差 (dx,dy) × 固定增益 M
 *      折算成 θ/伸缩增量，重发绝对目标；连续两帧进死区才算对中；
 *   ③ 三轴绝对目标每 100ms 重发（丢帧下一拍自动补，不因单帧失败停表）；
 *   ④ 升降在顶/观察/接触高度间移动，视觉负责平面对中。
 * 完成窗分别表达：15px 是环侧的粗对中窗（外缘 dy 伸缩顶格仍 -12px，6px 收敛不了），
 * 不是抓/放最终精度；取料窗按夹爪可接受偏差与同域像素响应确定后独立回填。 */
#define ARM_SEQ_DEADBAND_PX_RING  FIELD_FLOOR_DEADBAND_PX   /* 地面目标统一 5px */
#define ARM_SEQ_DEADBAND_PX_PICK  8   /* 取料死区（像素）：
                                       * ≤8px(≈4mm) 带内的小偏差允许自主抓取，比赛不许手推物料。
                                       * 放置死区不动。收敛依赖光线/检测域：HSV 出域时
                                       * 不收敛属检测问题。 */
#define ARM_SEQ_DEADBAND_PX_PLACE 6   /* 持料放置死区：15px 会下落偏一环（环距≈死区宽），收到 6px 让 254 伺服真迭代 */
#define ARM_SEQ_DEADBAND_PX_RETRIEVE FIELD_RETRIEVE_DEADBAND_PX
#define ARM_SEQ_GOOD_N         2u     /* 连续两帧进死区才算对中 */
#define ARM_SEQ_CLAMP_TH_CDEG  1200   /* 单周期 θ 修正上限（≈12 电机度 ≈17px，防坏帧甩头） */
#define ARM_SEQ_CLAMP_TELE_P   400    /* 单周期伸缩修正上限 */
#define ARM_SEQ_REQ_GAP_MS     600u   /* > 视觉请求窗 500ms：避免同窗内序号冲突 */
#define ARM_SEQ_REQ_TTL_MS     600u   /* 请求窗口自然超时（没回帧就再发） */
#define ARM_SEQ_SERVO_MAX_MS   20000u /* 单段视觉伺服上限；超时停止本次流程 */
#define ARM_SEQ_LIFT_MS        2600u  /* 升降动作超时基值；到位停稳即推进，不作最短空等 */
#define ARM_SEQ_WORK_LIFT_MS   4800u  /* 工作区深行程超时基值，仍加原TOP_WAIT上界 */
/* 持料升降分档：X42 每 (256-acc)*50us 增减 1RPM；近端下降 300/180，空载/观察 1000/208，
 * 伸缩独立选档。驱动模式和反馈仍共用原链。 */
#define ARM_SEQ_HELD_LIFT_RPM  1300u   /* 持料短抬速度（快离转盘防蹭后料；acc180 不变防甩） */
#define ARM_SEQ_HELD_ACC       250u   /* 带料升降加速度档：250 档约 0.33m/s^2，约为重力的 3% */
#define ARM_SEQ_NEAR_DESC_RPM  600u   /* 近端下降速度档 */
#define ARM_SEQ_TRAVEL_TELE_ACC 200u   /* 伸缩加速度档：25 档约 131mm/s^2（95mm 要 1.7s）；200 档约 0.05g，带料不甩 */
#define ARM_SEQ_TELE_MS        1500u  /* 转运伸缩定位时间，现场仍须验证 */
#define ARM_SEQ_GRIP_MS        400u   /* 夹料保持时间（GRAB/REGRAB） */
#define ARM_SEQ_RELEASE_MS     220u   /* 松爪保持时间（RELEASE/HOME_RELEASE）；舵机张开即抬升 */
#define ARM_SEQ_TT_GRIP_MS     FIELD_TT_GRIP_MS
#define ARM_SEQ_TOP_TOL_P      400    /* 归顶判定窗（脉冲，约0.75mm） */
#define ARM_SEQ_TOP_RELEASE_TOL_P 200 /* 回转前顶位±0.375mm */
/* LIFT/RELIFT 退出后进回转相位不再重查，退出判据直接用释放门的 ±200p */
#define ARM_SEQ_SWING_GATE_TOL_P ARM_SEQ_TOP_RELEASE_TOL_P
#define ARM_SEQ_TOP_WAIT_MS    5000u  /* 等待实际到位的额外上限 */
#define ARM_SEQ_TELE_TOL_P     100    /* 伸缩到位窗：约 2.85mm */
#define ARM_SEQ_PICK_TELE_BIAS_P 50   /* 槽侧取料修正位外偏置：
                                       * 修正位偏内 1~2mm，取 +50p(≈1.4mm，35.09p/mm)；记账于
                                       * OBSERVE_SERVO 完成处，偏内/偏外再调此值 */
#define ARM_SEQ_PLACE_SETTLE_MS 400u   /* XAUT 放置两段之间 400ms */
#define ARM_SEQ_SWING_MS       13000u /* θ 常规最长动作估计；只作为超时预算 */
#define ARM_SEQ_SWING_STABLE_MS 60u   /* 连续新鲜反馈落窗即判到位 */
/* 回转速度档：电机侧 °/s，外部机械 2:1 ⇒ 物理角速度=一半（ARM_THETA_SPEED 30 即物理 15°/s）。
 * 只作用于回转相位派发；伺服微调/手动 sq=z 仍走原速。提档前须现场验证
 * （到位不过冲 / lift back-drive 对比 / 爪料不甩出）。 */
#define ARM_SEQ_SWING_SPEED    150.0f  /* 达妙回转空爪/持料均用此速；夹力不够时现场加大 */
#define ARM_SEQ_SWING_SPEED_MAX FIELD_SWING_SPEED_MAX_DPS   /* 上限 600（fm=sw 可调） */
/* 动作重叠：回程回转 θ 过"槽2往车头45°物理"（=SRC_RAW_TH+9000cdeg，会话帧内加 frame_base）
 * 即开始回缩，与回转尾段并行；升降↔回转互斥不变（重叠只动 tele）。
 * 碰撞条件：爪持料须槽3空。 */
#define ARM_SEQ_OVERLAP_RET_TRIG_CDEG 9000
#define ARM_SEQ_OVERLAP_RET_SLOT3_EMPTY 1
#define ARM_SEQ_HOLD_MS        50u    /* 重发周期（一拍一轴 ⇒ 每轴 10Hz） */
#define ARM_SEQ_STEP_MS        FIELD_VISION_STEP_MS
#define ARM_SEQ_HOME_MS        20000u /* 伸缩回零未完成时结束本次流程 */

/* 转盘：驻停对弧保留；任务色入窗后，WAIT/TOUCH 持续局部跟随。
 * 合爪仍要求 Q 真实到位停稳和本次 2W 证据，3W 真实越界回 P。 */
#define ARM_SEQ_TT_WIN_N        8     /* 速度窗帧数（~0.8s@10Hz） */
#define ARM_SEQ_TT_MIN_SPAN_MS  200u  /* 估速最小窗跨度（3帧@100ms+；转盘 6s/圈 时随 N=3 收紧） */
#define ARM_SEQ_TT_STABLE_N     3u    /* 底盘驻停修正：同色连续观测最少帧数 */
#define ARM_SEQ_TT_STABLE_SPAN_PX FIELD_TT_STABLE_SPAN_PX
#define ARM_SEQ_TT_TRACK_MS     200u  /* 局部误差收敛时间；速度沿原120mm/s上限 */
#define ARM_SEQ_TT_FRAME_MS     300u  /* 沿既有视觉新鲜度，旧图不续速度命令 */
#define ARM_SEQ_TT_TELE_P_MM    35.09f /* 已测伸缩比例；扫码侧正tele与正lat同向 */
#define ARM_SEQ_TT_ALIGN_SECTOR_TIMEOUT_MS 20000u /* 对位/跟随扇区失联上限：连续无近站经过才放弃（6s/圈≈3圈） */
#define ARM_SEQ_TT_WAIT_HARD_MS 8000u /* TT_WAIT 驻停等窗墙钟硬上限（不被"目标在画面内"刷新） */
#define ARM_SEQ_TT_FOLLOW_STEP_MM 10.0f  /* 跟随单步钳幅：一次刷出不超过此值 */
/* 参考 XAUT ±22px 容差与保守步进：
 * 1) 捕带 140px（容忍避障停车 ±5cm 偏差）；
 * 2) 细窗 12px（在 3.3px/mm 预降高度下约 ±3.6mm，高于底盘单步量化 ±2~3mm，杜绝死追抖动）；
 * 3) 累计微调预算 80mm，防长途避障停偏 5cm 触发 budget exhausted。 */
#define ARM_SEQ_TT_FOLLOW_BAND_PX 140
#define ARM_SEQ_TT_ALIGN_STEP_MM  25.0f
#define ARM_SEQ_TT_GRIP_PX_DEF    20
#define ARM_SEQ_TT_ALIGN_PX       300
#define ARM_SEQ_TT_ALIGN_FINE_PX  FIELD_TT_ALIGN_FINE_PX
#define ARM_SEQ_TT_SWING_RETRACT_P 2106  /* 夹料后回缩约60mm（35.09p/mm）。
                                          * 回缩位直接回转并保持到落槽，不再外伸折返。 */
#define ARM_SEQ_TT_SWING_EXTEND_P  1404  /* 回转中外伸 4cm（35.09p/mm）：
                                          * 回缩60mm−外伸40mm=净回缩20mm，更早清场防回转物料打车物；
                                          * 触发角即外伸，现场净空实测调。 */
#define ARM_SEQ_TT_SWING_EXTEND_TRIG_CDEG 0    /* 外伸触发角：回转启动即外伸（提前外伸减小撞击；
                                          * 角度触发受任务周期粒度限制不精确 → 取 0°，回转一开始就伸，最早清场）。 */
#define ARM_SEQ_TT_HELD_TELE_RPM   20u  /* 短行程原三角峰值约38RPM，实际压低持料速度 */
#define ARM_SEQ_TT_RETRACT_RPM     500u /* 夹后回缩清场档（余量60mm：径向快清场，
                                         * 多回缩则不必抬高；inward 远离料环安全，与抬升同步防打后料；
                                         * 落槽接近同用此档，外伸仍20防甩。 */
#define ARM_SEQ_TT_EXTEND_RPM      150u /* 回转避让外伸档（回缩60mm后快伸4cm补回净空）：
                                         * 回转启动即并行外伸抢避让时间（三料防打后料）；
                                         * 落槽接近(HOME_APPROACH→H263)仍20防甩。 */
#define ARM_SEQ_TT_DESCEND_RPM    1500u /* 下探快档：空爪下探无持料，
                                         * 观察→预夹取→夹取两段都用快档抢时间；持料抬升仍HELD防甩。 */
#define ARM_SEQ_TT_DESCEND_ACC    250u  /* 下探快加速度：(256-250)*50us=0.3ms/RPM，0.45s到1500峰值。
                                         * acc208=2.4ms/RPM 爬 3.6s，53mm 短行程没到峰值就到位≈300RPM，
                                         * 下探慢的原因在加速度档而非速度档；空爪下探快 acc 无甩料风险。 */
#define ARM_SEQ_TT_PROFILE      ARM_BENCH_TT_PROFILE

/* 打印失联时仍可从匹配ELF读s_seq.tt_reason；终止原因保留到下次启动。 */
enum {
    ARM_SEQ_TT_READY = 0, ARM_SEQ_TT_WAIT_FRAME, ARM_SEQ_TT_WAIT_WINDOW,
    ARM_SEQ_TT_WAIT_COUNT, ARM_SEQ_TT_WAIT_THETA, ARM_SEQ_TT_WAIT_TELE,
    ARM_SEQ_TT_WAIT_LIFT, ARM_SEQ_TT_STOP_SECTOR, ARM_SEQ_TT_STOP_BUDGET,
    ARM_SEQ_TT_STOP_MOTION, ARM_SEQ_TT_STOP_TIMEOUT, ARM_SEQ_TT_STOP_USER,
    ARM_SEQ_TT_LOST_CLOSE   /* 12：TOUCH落Q后闭爪前复核失败（目标已走/帧过期） */
};

/* 整车对环：对准时伸缩保持最远外侧、θ 保持扫码侧，由底盘调前后/左右。
 * 增益与符号现场一次标定后经 sq=A 注入（XAUT visual_pos_adj 同构面）；
 * 全零 = 缺测 ⇒ PRE_APPROACH 完成后仍走臂侧路径。
 * 底盘修正用阻塞 Motion_Move（失败沿 MotionStatus 真实传递）。 */

#define ARM_SEQ_CHASSIS_STEP_MM   80.0f /* FIELD_LIGHT 对位累计预算 80mm（容忍避障停偏 ±5cm） */
#define ARM_SEQ_CHASSIS_COARSE_MM 200.0f  /* 粗对单步上限（尽量一步到位再短微调）；环距200px×0.6≈120mm可一步覆盖，限内按增益全量驱动 */
#define ARM_SEQ_CHASSIS_VEL       250.0f /* 底盘修正速度 mm/s（底盘巡航已验250） */
#define ARM_SEQ_CHASSIS_GAIN_MAX  10.0f /* |mm/px| 合理域护栏（拒 NaN/离谱值） */

/* 253/254 放置对心：
 * 0 = 保持 v53 行为（PRE_SERVO→PRE_LIFT、WORK_APPROACH→PLACE_APPROACH）；
 * 1 = 插入 PRE_SERVO→253 空爪参考 与 WORK_APPROACH→254 放置微调。
 * 在图像中心/可见性、放置域 M 与互锁证据成立前不得置 1。
 * 置 1 前必须先把实测放置域 M 填进 s_seq_m_place，否则 254 只测不动并超时。 */
#define ARM_SEQ_PRECISION_PLACE 1
#define ARM_SEQ_TARGET_SLOT    2u    /* 台架单件目标工位；正式任务由上层传入 */
#define ARM_SEQ_HELD_COLOR     1u    /* 台架红料；正式任务由上层传入 */
#define ARM_SEQ_REF_MAX_MS     3000u /* 253 空爪参考重试窗口 */

/* 高度与端点（顶帧：升降手摇到顶后整机上电定零） */
#define ARM_SEQ_LIFT_TOP       2400   /* 顶位留约4.5mm；顶下 4~5mm 仍可避开车体 */
#define ARM_SEQ_LIFT_OBSERVE   24000  /* 观察位参考值；观察/回转高度统一走 s_seq_swing_lift（sq=T 覆盖）。源端 M 实标定于顶 0（域 [-50,50]），24000 高度未同帧实测 */
#define ARM_SEQ_LIFT_SLOT_CLEAR_P 10666 /* 槽壁保护：取料后先升 2cm 建立
                                        * 离壁间隙，之后才放行外伸目标（边升边伸）；
                                        * 直接并行外伸会让持料磕槽壁。533.3p/mm ⇒ 2cm=10666p */
#define ARM_SEQ_LIFT_CONTACT   43800  /* 车上接触位 */
#define ARM_SEQ_WORK_PICK_EXTRA 0     /* 取料与放置必须同一深度（同一夹持部位/同一环面） */
#define ARM_SEQ_LIFT_MAX       132000 /* 升降 hi=132000 的机械上限（121600 会把取料深度钳住） */
/* 环-槽机械差(DST-SRC=-35367)的正向等价：+36633，即从车槽走车头侧一整圈到环。
 * 回程用同一弧的相反方向(src-dst)，不再额外退整圈——去、回互为原路。 */
#define ARM_SEQ_RING_TURN_CDEG 72000
#define ARM_SEQ_PLACE_GAP      14400  /* 放置前"接近高度"：比接触点高 27mm（XAUT 800->530 同结构，K=533.3p/mm） */
#define ARM_SEQ_PLACE_CLEARANCE 5333  /* 放置比取料接触点高 1cm：松爪让料落进环，不向下压（保护电机） */
#define ARM_SEQ_WORK_CONTACT   128333 /* 环内接触点
                                       * （夹爪重装后取放同深；码垛层2由此按料高42640p递减） */
#define ARM_SEQ_DST_RAW_TH     FIELD_ARM_WORK_SIDE_THETA_CDEG                  /* 工作侧角以现场参数表为准 */
#define ARM_SEQ_SRC_RAW_TH     (ARM_SEQ_DST_RAW_TH - 36000)                    /* 槽2 = 工作侧角 - 180°实体 */
#define ARM_SEQ_SRC_TELE       246    /* 槽2：内侧零点向外7mm × 35.09p/mm */
#define ARM_SEQ_HOME_TELE      110    /* 仅回车放料：回缩量 88→110，减少回缩防磕后槽壁（sq=H 现场调） */
#define ARM_SEQ_HOME_TELE_ADJUST_MAX (ARM_SEQ_HOME_TELE + 175) /* 槽内余量约 5mm，待小步实测 */
#define ARM_SEQ_DST_TELE       3002  /* 旧上电坐标粗值：回零后须重新确认，不能直接当已标定 */
#define ARM_SEQ_CARRY_TELE     1884  /* 旧"一半"口径，只作持料中途位；回转前的外伸位见下 */
#define ARM_SEQ_TELE_MAX       3700  /* 伸缩行程上限 [-1200,+3700]p */
/* 回转前的外伸工作位：回转前必须伸到最远外侧工作位，才能保证回转时与车上部件不干涉。
 * ⚠ 3600p 只是既有软件工作上限，**不是现场实测的最远外侧位**；必须现场用尺/实际到位
 *   确认后用 `sq=x<pulse>` 覆盖，未确认前不得把 3600 当"已验最远"。 */
#define ARM_SEQ_ROT_TELE_DEF   3600
#define ARM_SEQ_GRIP_OPEN      FIELD_GRIP_OPEN_US
#define ARM_SEQ_GRIP_SLOT_OPEN FIELD_GRIP_SLOT_OPEN_US
#define ARM_SEQ_GRIP_RING_OPEN FIELD_GRIP_RING_OPEN_US
#define ARM_SEQ_GRIP_GRAB      FIELD_GRIP_GRAB_US

/* 视觉伺服固定增益：同帧实测的响应矩阵 M（12 对 θ/tele 往返、条件数 2.29、RMSE 0.99px）。
 * ⚠ 单位：矩阵是 **native 度/像素**（驱动 deg = cdeg/100、native=物理角×2），
 *   直接当 cdeg 用会小 100 倍。
 * 相机与回转刚性同轴、伸缩随动，故工作区两段（对环 / 取回红料）共用这一份 M。
 * ⚠ 标定姿态是顶0观察位（lift≈0、tele≤205），现用观察位 lift=24000 属域外外推；
 *   现场若出现反向修正/不收敛，按红线补当前位小步图像响应，不改 M 不加补偿。 */
static const float s_seq_m[2][2] = {
    {-0.679489562f, -0.0617718f},   /* θ 增量：native度/px */
    { 4.6300904f,  -26.85181f},     /* tele 增量：脉冲/px */
};

/* 槽侧取料观察位姿（lift=24000、tele≈246、θ槽侧）局部响应矩阵。全零=未标定，OBSERVE_SERVO
 * 回退源端 M 并一次性告警；须现场小步采样经质量门拟合通过后才回填，禁止理想位移填值。
 * 环侧取回 RESERVO 仍消费源端 M。 */
static float s_seq_m_slot[2][2] = {
    {-0.5183916f, 0.0389691f},   /* θ 增量：native度/px */
    {-3.1230424f, -17.9452241f}, /* tele 增量：脉冲/px */
};
/* 槽侧取料观察位姿实测（lift=24000、tele 268、θ −18134，红料槽2）：
 * 静止帧+θ/tele±200 三对+3 物理检查点；cond=2.49、rmse=0.50px、maxres=0.89px；
 * 物理复验误差 ≤0.77px；噪声门 1.5（整数像素量化底）。
 * 与源端 M（lift=0 标定）符号/幅值均不同，不可外推共用。 */

/* 放置域 M：254 的 target−held 误差 → θ/tele 增量。
 * 必须用工作观察位（lift=24000、tele=dst_tele）的真实同域图与受控小位移实测后填入；
 * 未填（全零）时 254 不会移动，会在 SERVO_MAX_MS 后停在观察位。 */
static float s_seq_m_place[2][2] = {
    {-0.4569130f, -0.0478366f},   /* θ 增量：native度/px */
    {-2.0834514f, -37.5617151f},  /* tele 增量：脉冲/px */
};

/* 底盘对环增益：dx(左右)×glat、dy(前后)×gfwd → 底盘 mm。
 * 像素不是底盘毫米：相机随伸缩/回转运动，比例与符号只在"扫码侧回转+最远外伸"
 * 这一个观察姿态下有效。 */
static float s_seq_chassis_glat = -0.6f;
static float s_seq_chassis_gfwd = 0.6f;
/* 工作区精调θ累计安全界：相对本次观察基准的累计偏转上限，单步钳位之外
 * 再限累计，防连续小步跨环大调整。默认3600cdeg(≈18°物理)为保守安全界，**非机械精度标定**，
 * 现场按实际可修残差用 sq=L<cdeg> 标定；0=仅单步钳位不限累计。残差超界交底盘补对。 */
static int32_t s_seq_fine_th_limit = 3600;
void Arm_BenchSeqSetFineThLimit(int32_t cdeg)
{
    if (cdeg < 0) { cdeg = 0; }
    s_seq_fine_th_limit = cdeg;
    Dbg_Printf("[SEQ] fine th cum limit=%ldcdeg\r\n", (long)cdeg);
}
/* 本车邻环导航：目标环不可见时，用可见邻环+环距推算目标环偏移，底盘向
 * 目标环靠。环1在左(ring1_side=left)，环号越大dx越大。默认200px为暂估，现场 sq=I 设置；
 * 0=禁用邻环导航（仅目标环可见才对齐）。 */
static int32_t s_seq_ring_pitch_px = 200;
void Arm_BenchSeqSetRingPitch(int32_t px)
{
    if (px < 0) { px = 0; }
    s_seq_ring_pitch_px = px;
    Dbg_Printf("[SEQ] ring pitch=%ldpx\r\n", (long)px);
}
/* 目标环（sq=N<1..3>）：底盘对环/ref253/254 统一对准该环心，塔吊固定、底盘微调。
 * 三色码垛逐环设 1/2/3（槽N→环N）。 */
static uint8_t s_seq_target_ring = ARM_SEQ_TARGET_SLOT;

bool Arm_BenchSeqSetTargetRing(uint8_t ring)
{
    if (ring < 1u || ring > 3u) { return false; }
    s_seq_target_ring = ring;
    Dbg_Printf("[SEQ] target ring=%u\r\n", (unsigned)ring);
    return true;
}

/* 源槽选择（sq=U<1..3>，槽N→环N）：取料源槽角 = 槽2 + (槽号-2)×槽距。
 * 车槽1/2/3 = -60900/-54300/-47700（距6600cdeg）。起步须在该槽上方。 */
#define ARM_SEQ_SLOT_SPACING_CDEG 6600
static uint8_t s_seq_source_slot = 2u;

bool Arm_BenchSeqSetSourceSlot(uint8_t slot)
{
    if (slot < 1u || slot > 3u) { return false; }
    s_seq_source_slot = slot;
    Dbg_Printf("[SEQ] source slot=%u\r\n", (unsigned)slot);
    return true;
}

/* 逐槽θ偏置：槽1/3 回槽会磕后槽壁，右偏约 100cdeg；槽2 不动。
 * 正负方向现场核（sq=Y<slot>,<cdeg>调）。 */
static int32_t s_slot_trim_cdeg[3] = {100, 0, 100};
/* 逐槽回槽伸缩偏置：槽1/3 蹭槽壁各前伸约 3mm≈107p（tele≈35.7p/mm）；槽2 为 0。 */
static int32_t s_slot_tele_offset_p[3] = {107, 0, 107};

bool Arm_BenchSeqSetSlotTrim(uint8_t slot, int32_t cdeg)
{
    if (slot < 1u || slot > 3u || cdeg < -2000 || cdeg > 2000) { return false; }
    s_slot_trim_cdeg[slot - 1u] = cdeg;
    Dbg_Printf("[SEQ] slot%u trim=%ldcdeg\r\n", (unsigned)slot, (long)cdeg);
    return true;
}

static int32_t arm_seq_src_raw(void)
{
    return ARM_SEQ_SRC_RAW_TH +
           ((int32_t)s_seq_source_slot - 2) * ARM_SEQ_SLOT_SPACING_CDEG +
           s_slot_trim_cdeg[s_seq_source_slot - 1u];
}


/* 批量三色放置（sq=F<n>）：槽1→环1…槽N→环N。
 * 放完一个复用帧锚自动移下一槽（不重锚，避免把当前槽误当下一槽）。 */
static uint8_t s_place_batch_total;
static uint8_t s_place_batch_cur;
/* 批量三色取回（sq=V<色序>）：环1→槽1…环N→槽N，色序来自任务
 * （非固定环色）。取回完一件复用帧锚自动接下一件，颜色逐件传 s_seq_tt_color。 */
static uint8_t s_retrieve_batch_total;
static uint8_t s_retrieve_batch_cur;
static uint8_t s_retrieve_colors[3];

bool Arm_BenchSeqSetChassisGain(float lat_mm_per_px, float fwd_mm_per_px)
{
    if (!isfinite(lat_mm_per_px) || !isfinite(fwd_mm_per_px)) { return false; }
    if (fabsf(lat_mm_per_px) > ARM_SEQ_CHASSIS_GAIN_MAX ||
        fabsf(fwd_mm_per_px) > ARM_SEQ_CHASSIS_GAIN_MAX) { return false; }
    s_seq_chassis_glat = lat_mm_per_px;
    s_seq_chassis_gfwd = fwd_mm_per_px;
    return true;
}

static bool arm_seq_chassis_cfg_valid(void)
{
    return s_seq_chassis_glat != 0.0f || s_seq_chassis_gfwd != 0.0f;
}

typedef enum {
    ARM_SEQ_IDLE = 0, ARM_SEQ_HOME, ARM_SEQ_PRE_SWING, ARM_SEQ_WORK_PICK_SWING, ARM_SEQ_PRE_APPROACH,
    ARM_SEQ_PRE_SERVO, ARM_SEQ_CHASSIS_ALIGN, ARM_SEQ_PRE_LIFT, ARM_SEQ_PRE_RETURN,
    ARM_SEQ_OBSERVE, ARM_SEQ_OBSERVE_SERVO, ARM_SEQ_DESCEND, ARM_SEQ_GRAB,
    ARM_SEQ_LIFT, ARM_SEQ_OUT_EXTEND, ARM_SEQ_SWING, ARM_SEQ_WORK_APPROACH,
    ARM_SEQ_PLACE_CHECK, ARM_SEQ_PLACE_APPROACH, ARM_SEQ_PLACE, ARM_SEQ_RELEASE, ARM_SEQ_CLEAR,
    ARM_SEQ_REOBSERVE, ARM_SEQ_RESERVO, ARM_SEQ_REDESCEND, ARM_SEQ_REGRAB,
    ARM_SEQ_RELIFT, ARM_SEQ_RETURN_EXTEND, ARM_SEQ_RETURN, ARM_SEQ_HOME_APPROACH,
    ARM_SEQ_HOME_PLACE, ARM_SEQ_HOME_RELEASE,
    /* B 转盘抓取腿：观察→(驻停+粗窗)预降→底盘对位→(停稳+入窗)末段下探，
     * 合爪后接 RELIFT→RETURN→回槽链（抓取/短抬/回槽相位全复用）。 */
    ARM_SEQ_HOME_CLEAR, ARM_SEQ_TT_OBSERVE, ARM_SEQ_TT_WATCH, ARM_SEQ_TT_PREDESC,
    ARM_SEQ_TT_ALIGN, ARM_SEQ_TT_WAIT, ARM_SEQ_TT_TOUCH,
    ARM_SEQ_TT_GOTO_RAW_PREP, ARM_SEQ_TT_GOTO_RAW, ARM_SEQ_TT_GOTO_RAW_EXTEND,
    ARM_SEQ_TELE_PARK,   /* 启动伸缩内回零后外伸到最远工作位停着（夹爪远离车体） */
    ARM_SEQ_DONE,
    ARM_SEQ_REF_253, ARM_SEQ_PLACE_SERVO, ARM_SEQ_PLACE_SAMPLE
} ArmSeqPhase_t;

static struct {
    ArmSeqPhase_t phase;
    uint32_t t_phase_ms;
    uint32_t t_req_ms;
    uint32_t t_servo_ms;
    uint32_t t_hold_ms;
    uint32_t t_step_ms;
    uint32_t last_tick;
    uint16_t req_seq;
    uint8_t  good;
    uint8_t  place_m_warned;
    uint8_t  ref253_valid;
    uint8_t  home_step;
    uint8_t  slot_m_warned;   /* 槽侧 M 未标定回退告警一次性 */
    bool     req_out;
    int32_t  th, tele, lift;   /* 命令账：只记自己发过的绝对目标 */
    int32_t  src_th, src_tele, dst_th, dst_tele; /* 本轮视觉对中的两端位置 */
    int32_t  home_th;          /* 启动时冻结的名义车槽角，槽/环视觉精调都不覆盖 */
    int32_t  frame_base;       /* 起步帧锚：本帧反馈与名义帧的整圈差（36000 整数倍） */
    int32_t  return_offset_th; /* 本轮名义车槽放料补偿，在启动时冻结 */
    uint16_t send_errs;
    uint32_t t_txlog_ms;
    uint32_t t_offlog_ms;   /* 视觉离线等待日志节流（500ms 一行） */
    uint32_t t_vision_ms;   /* 视觉等待账：最近一拍时刻（servo/reference 每拍刷新） */
    uint32_t vision_wait_ms; /* 累计"有图"时长：超时按它判，离线不累计 */
    uint8_t  x42_turn;   /* X42 两轴轮转（拍级） */
    uint8_t  home_then_pick;   /* sq=2：回零后直接进 WORK_PICK_SWING（不走 PRE_SWING） */
    uint8_t  startup_home;     /* sq=D：HOME 回零完成后外伸停远（TELE_PARK），不回转运 */
    int32_t  fine_th_acc;      /* 工作区精调本相位累计θ修正（相对观察基准 累计受限） */
    uint8_t  dy_resid_n;       /* RESERVO dx已居中而dy超死区连续帧数（靠近/远离残差回底盘） */
    uint8_t  chassis_tight;    /* 残差回底盘补对时按取料死区判完成（环死区15>取料8会乒乓不动） */
    uint8_t  align_nb_ring;    /* 遮挡两段式：已锁定的可靠邻环号（0=未锁/目标可见） */
    uint8_t  align_nb_done;    /* 遮挡两段式：1=邻环已两轴对正，待沿环排平移到目标 */
    uint8_t  overlap_state;    /* 取回回槽途中底盘并发走向下一环：0无/1移动/2停稳释放 */
    uint8_t  overlap_failed;   /* 并行失败登记（不冒充完成；本件退顺序取回） */
    float    overlap_target_mm;/* 重叠有符号目标位移（任务环向量）；sign定车速方向 */
    float    overlap_start_dist;/* 启动时Odom前向位移基准；判距=当前−基准（真实位移，非命令账） */
    uint32_t t_thlog_ms;
    /* 单件放置分段计时。
     * 全部取自真实事件转换当拍的 HAL_GetTick()；是否满足单件 15 秒以现场实测为准，
     * 主机数字只是软件逻辑证据。 */
uint32_t t_chassis_still_ms;   /* 底盘最后一次实际运动结束 */
    uint32_t t_align_done_ms;      /* 对齐完成（底盘路径=chassis aligned；臂路径=centered） */
    uint32_t t_pick_done_ms;       /* 拿料完成（GRAB 夹紧保持结束进 LIFT） */
    uint32_t t_swing_done_ms;      /* 回转到位（真实角度落窗+200ms） */
    uint32_t t_obs254_ms;          /* 持料 254 对心完成（PLACE_SERVO centered） */
    uint32_t t_place_contact_ms;   /* 到放置接触深度（PLACE 到位进 RELEASE） */
    uint32_t t_release_done_ms;    /* 放稳松爪完成（RELEASE 结束进 CLEAR） */
    /* 回转/升降互斥（机械约束）：
     * 丝杆倒置、升降电机固定在底盘 ⇒ 塔吊回转时丝杆倒拖电机，位置保持会被硬掰成
     * Clog_Pro。回转前先把升降**升到顶结束工作**，再释放电机；
     * 失能期间编码器照常可读（0x36 是纯读命令，不依赖使能），转完读回真实位置
     * 重建目标账 —— 不靠推算漂移。 */
    uint8_t  swing_ready;   /* 1=升降已到顶，允许真正开始转 θ */
    uint8_t  ret_overlap_done; /* 回程回缩重叠已触发（角度触发一次性） */
    uint8_t  tt_swing_extend_done; /* 转盘腿回转中外伸已触发（角度触发一次性） */
    int32_t  tt_swing_start_th;    /* 转盘腿回转起始角（外伸触发角进程基准） */
    uint8_t  tt_holding, tt_placed; /* 释放等待完成前按持料处理，完成后单独记录入槽。 */
    uint8_t  touched_down;          /* 本序列已进入过 ARM_SEQ_PLACE（物料底面可能已触地） */
    uint8_t  swing_cmd_sent, swing_near_valid;
    uint32_t swing_cmd_ms, swing_near_ms;
    int64_t  lift_mark;     /* 进入回转段时 #5 的有符号多圈计数 */
    uint8_t  lift_marked;   /* 1=lift_mark 有效（本次回转段的起点） */
    uint8_t  ring_start;    /* sq=w 环侧起步：REF_253 完成后停在观察位待 sq=v，不回槽 */
    /* B 转盘腿：标志只改两处走向（GRAB→RELIFT、HOME_RELEASE 打 B 行账）；
     * 观察窗计数（夹持窗内连续稳定帧）与日志节流随 memset 复位。
     * tt_aligned=底盘首次对位完成；后续只在任务色驻停时补剩余修正。
     * 驻停与速度共用s_tt_win，不能把一对近似坐标当成持续停稳。 */
    uint8_t  tt_leg;
    uint8_t  tt_win_head, tt_win_n, tt_stable;
    uint8_t  tt_aligned;
    uint8_t  tt_frame_class; /* 不把换色跳变计为同一物料的速度/驻停。 */
    uint8_t  tt_reason;      /* 当前待抓条件/本次B终止原因，不依赖打印链 */
    uint32_t tt_log_ms;
    float tt_lat_used;       /* 本轮横移（深度修正）累计量 */
    float tt_fwd_used;       /* 本轮前后（环排修正）累计量 */
    uint32_t tt_sector_ms;   /* 最近一次扇区内接触时刻（对位进度心跳） */
    uint32_t tt_track_frame_ms; /* 最近一次有效跟随图的曝光时刻 */
    float tt_track_fwd_used, tt_track_lat_used; /* Motion累计账的已结算部分 */
    uint8_t tt_track_owned, tt_track_pause; /* 本序列持有的连续底盘事务、缺图冻结 */
} s_seq;
