/**
 * @file field_params.h
 * @brief A_FIELD_LIGHT 统一参数表（唯一改题/调参入口）
 *
 * 原则：
 *   1. 改赛题（改点位、改高度、改顺序、改批数、关码垛、跳扫码）只改本文件或用 fm= 命令；
 *   2. 所有参数均与场地几何及机械/视觉标定对应；
 *   3. 坐标系与场地一致：西南角为原点 (0, 0)，X=东(+)，Y=北(+)，单位 mm / 度。
 */
#ifndef APP_FIELD_PARAMS_H
#define APP_FIELD_PARAMS_H

#include <stdint.h>

/* ==================== 1. 现场开关（可用 VOFA fm= 运行时覆盖） ==================== */
#define FIELD_DEFAULT_USE_LIDAR_NAV     1u    /* 1=默认直通雷达避障全流程（0=固定无避障路线，fm=nav 0/1 随时切） */
#define FIELD_DEFAULT_SKIP_QR           0u    /* 0=等真实扫码；1=直接用默认任务码（无扫码调试用） */
#define FIELD_DEFAULT_TASK_CODE         "124+123+421+321"  /* 默认兜底任务码（1红2黄4绿） */
#define FIELD_DEFAULT_BATCH_COUNT       2u    /* 搬运批数：1 或 2（赛题默认 2 批） */
#define FIELD_DEFAULT_ITEMS_PER_BATCH   3u    /* 每批件数：1..3（赛题默认 3 件） */
#define FIELD_DEFAULT_STACK_BATCH2      1u    /* 1=第二批暂存同色二层码垛；0=第二批放一层（改题一键切换） */
#define FIELD_DEFAULT_START_SIDE        1u    /* 1=北侧启停区；2=南侧启停区 */
#define FIELD_DEFAULT_PARALLEL_UNFOLD   1u    /* 1=出区补扫与展臂并行；0=先展臂再出区 */

/* ==================== 2. 场地关键点位（mm / 度，SW 原点，东+北+） ==================== */
#define FIELD_NORTH_START_X_MM          2238
#define FIELD_NORTH_START_Y_MM          2238
#define FIELD_NORTH_START_YAW_DEG       (-90)

#define FIELD_SOUTH_START_X_MM          2238
#define FIELD_SOUTH_START_Y_MM          163
#define FIELD_SOUTH_START_YAW_DEG       (-90) /* 南北启停区车头朝向相同（同 -90°），南路线以 TURN180 进场 */

#define FIELD_SCAN_VIA_X_MM             2180
#define FIELD_SCAN_VIA_Y_MM             1200  /* 扫码车位：东走廊灰道内，左侧扫码头正对 x≈2400 二维码板（板随机 y≈1100..1300） */
#define FIELD_QR_RETRY_STOP_SEC         3u    /* 单个扫码候选点最长静止时长（远低于15s红线） */
#define FIELD_QR_MAX_ATTEMPTS           3u    /* 依次在 y=1200/1100/1300 三个候选车位短停扫码，仍失败则显式报错停住，绝不用假码冒充 */

#define FIELD_RAW_X_MM                  1200    /* 对齐场地南北中轴与转盘中轴线 */
#define FIELD_RAW_Y_MM                  2013
#define FIELD_RAW_YAW_DEG               0

#define FIELD_ROUGH_X_MM                1200    /* 对齐场地南北中轴 x=1200 */
#define FIELD_ROUGH_Y_MM                338     /* 到站接近位 y=338（留足离台面安全裕度，对环横移收至 FIELD_ROUGH_ALIGN_Y_MM） */
#define FIELD_ROUGH_YAW_DEG             (-180)
#define FIELD_ROUGH_ALIGN_X_MM          1200    /* 对准2号环后的实际车心坐标（台面环心 75 + 臂伸 187） */
#define FIELD_ROUGH_ALIGN_Y_MM          262

#define FIELD_TEMP_X_MM                 352     /* 贴西墙台面在 x 0~150，到站接近位取保守值 352 */
#define FIELD_TEMP_Y_MM                 1200    /* 暂存区 2 号环位在场地中线 y=1200（官方图1实测 1050/1200/1350） */
#define FIELD_TEMP_YAW_DEG              90
#define FIELD_TEMP_ALIGN_X_MM           262     /* 对准 2 号环后的车心坐标（台面环心 75 + 臂伸 187 = 262） */
#define FIELD_TEMP_ALIGN_Y_MM           1200    /* 暂存区 2 号环 y 基准（原写 1085 会重锚拉偏里程计 115mm） */

#define FIELD_NORTH_HOME_PRE_X_MM       2063
#define FIELD_NORTH_HOME_PRE_Y_MM       2250
#define FIELD_NORTH_HOME_X_MM           2250    /* 北侧启停区(2100..2400)几何中心：保证300宽车体完整落入蓝框且不越2400场界 */
#define FIELD_NORTH_HOME_Y_MM           2250
#define FIELD_NORTH_HOME_YAW_DEG        0

#define FIELD_SOUTH_HOME_PRE_X_MM       2063
#define FIELD_SOUTH_HOME_PRE_Y_MM       150
#define FIELD_SOUTH_HOME_X_MM           2250    /* 南侧启停区(2100..2400)×(0..300)几何中心 */
#define FIELD_SOUTH_HOME_Y_MM           150
#define FIELD_SOUTH_HOME_YAW_DEG        0

/* ==================== 3. 底盘运动参数 ==================== */
/* 采用 IMU/里程计闭环减速停机（al=0, wj=0, sj=0），关闭开环 SOFTSTOP 斜坡。 */
#define FIELD_MOTION_FAST_SPEED_MM_S    500.0f  /* 无避障长直行速度 */
#define FIELD_MOTION_MOVE_SPEED_MM_S    500.0f  /* 出区斜切/归位/避障速度 */
#define FIELD_MOTION_NAV_SPEED_MM_S    1000.0f  /* 雷达避障拐点巡航速度（受轮电机限幅实际约 910mm/s；fm=spd 可调） */
#define FIELD_MOTION_TURN_WMAX_RAD_S    1.2f    /* 回转角速度上限 */
#define FIELD_MOTION_TURN_LEAD_DEG      0.35f   /* 转向提前量（target_abs 与 TurnDone 各扣一次，总提前 0.7°） */
#define FIELD_MOTION_TURN_KP            0.065f  /* 原地转比例增益（fm=turn 可调） */
#define FIELD_MOTION_OMEGA_KD           0.06f   /* 原地转陀螺角速度阻尼（温和抑过冲；fm=turn 可调） */
#define FIELD_MOTION_COAST_K            0.021f  /* 平移制动提前系数（按速度线性提前收刹抑过冲） */
#define FIELD_MOTION_TURN_ALPHA_RAD_S2  0.0f    /* 0=关闭 2.6s 开环角柔停，走闭环 P 减速干脆停 */
#define FIELD_MOTION_TURN_JERK_RAD_S3   0.0f    /* 0=关闭开环角 jerk 柔停 */
#define FIELD_MOTION_VEL_JERK_MM_S3     0.0f    /* 0=关闭 1.7s 开环平移柔停，走 TrapSpeed 闭环减速 + coast 停 */
#define FIELD_MOTION_SETTLE_MS          0u      /* 正常段尾停稳等待 ms（0=直连下一段；异常故障停仍保留 300ms） */
#define FIELD_X42_READ_TIMEOUT_MS       15u     /* X42 短帧读超时 ms（四轮全静默最多 60ms） */
#define FIELD_WHEEL_FRESH_FAST_MS       1000u   /* 直/横/斜行轮反馈新鲜门 ms（瞬时掉拍沿用上拍，持续 ~1s 失联才停） */
#define FIELD_WHEEL_FRESH_SLOW_MS       1500u   /* 转弯轮反馈新鲜门 ms */
#define FIELD_IMU_STALE_FAIL_MS         1000u   /* IMU 偶发丢帧沿用上拍航向，持续 >1s 无更新才拒发 */
#define FIELD_TWIST_FAIL_LIMIT_MS       1000u   /* 底盘速度帧偶发发送失败下拍重发，持续 >=1s 才判段失败 */

/* ==================== 4. 塔吊转盘/工作区标定参数 ==================== */
#define FIELD_TT_OBSERVE_LIFT_P         29333
#define FIELD_TT_PREDESC_LIFT_P         49468
#define FIELD_TT_GRAB_LIFT_P            66000
#define FIELD_TT_ROT_TELE_P             3600
#define FIELD_TT_GRIP_PX                20
#define FIELD_TT_STABLE_SPAN_PX         8       /* 驻停窗摆幅 px（2帧≤8px≈2.4mm，容忍HSV抖动、只防转盘运动中乱移车） */
#define FIELD_TT_ALIGN_FINE_PX          12      /* 转盘对弧细窗 px */
#define FIELD_TT_COARSE_BAND_PX         230     /* 转盘粗靠近竖向半帧窗 px（观察→预降竖向偏移下移不丢目标） */
#define FIELD_TT_COARSE_STEP_MM         45.0f   /* 转盘远端(|dx|>80或|dy|>80)底盘粗靠近单步上限 mm */
#define FIELD_TT_NET_LAT_POS_MAX_MM     75.0f   /* 转盘北向(+lat)净横移上限 mm（防顶死转盘底座空转） */
#define FIELD_TT_NET_LAT_NEG_MAX_MM     85.0f   /* 转盘南向(-lat)净横移上限 mm */
#define FIELD_TT_NET_FWD_MAX_MM         140.0f  /* 转盘东西向(±fwd)净微调上限 mm */
#define FIELD_FLOOR_DEADBAND_PX         4       /* 地面目标死区 px（CHASSIS_ALIGN 用严格 <4 即 ±3px） */
#define FIELD_RETRIEVE_DEADBAND_PX      3       /* 环侧取回料心死区 px（±3px） */
#define FIELD_VISION_STEP_MS            250u    /* 视觉闭环步间隔 ms */
#define FIELD_GRIP_OPEN_US              900u    /* 全开 µs（工作区释放/对环观察） */
#define FIELD_GRIP_SLOT_OPEN_US         1250u   /* 观察位/槽侧安全开度 µs */
#define FIELD_GRIP_RING_OPEN_US         1195u   /* 环侧下探开度 µs（约 49% 行程，与槽侧安全开度分离） */
#define FIELD_GRIP_GRAB_US              1650u   /* 夹料闭爪 µs（fm=grip 可调） */
#define FIELD_TT_GRIP_MS                300u    /* 转盘闭爪保持 ms */
/* 转盘视觉微调底盘增益 (mm/px)：采用保守欠步配合 arm.c 单轴过冲折半阻尼，避免震荡穿射。 */
#define FIELD_TT_GLAT_MM_PX             (-0.45f)
#define FIELD_TT_GFWD_MM_PX             0.40f
/* 粗加工/暂存工作区底盘二维对位增益 (mm/px) */
#define FIELD_RING_GLAT_MM_PX           (-0.60f)
#define FIELD_RING_GFWD_MM_PX           0.60f
#define FIELD_RING_PITCH_MM             150.0f  /* 粗加工/暂存相邻圆环物理中心距 mm（赛题标准 150mm） */
#define FIELD_RING_PITCH_PX             ((int32_t)(FIELD_RING_PITCH_MM / FIELD_RING_GFWD_MM_PX + 0.5f)) /* 与 0.60 同源：250×0.60=150mm */
#define FIELD_TT_SWING_LIFT_P           21333
#define FIELD_TT_HOME_TELE_P            263
#define FIELD_TT_SLOT_CONTACT_LIFT_P    43800
#define FIELD_WORK_CONTACT_LIFT_P       128333  /* 工作区单层放置/取回接触深度（sq=d 可调且不被下件覆写） */
#define FIELD_STACK_LAYER_HEIGHT_P      42640   /* 二层码垛抬升量 = 单件料高 80mm × 533p/mm（128333-42640=85693） */
#define FIELD_ARM_SLOT_TRIM_CDEG        900     /* 三槽共用 θ 偏置（取/放同源，正值往车头；fm=trim 可调） */
#define FIELD_ARM_WORK_TRIM_CDEG        0       /* 工作区/转盘侧 90° 独立偏置 cdeg（fm=wtrim 可调，不连累槽侧） */
#define FIELD_TT_RETURN_OFFSET_CDEG     0       /* 回槽独立偏置默认清零，不与 trim 互搏（fm=roff 现场微调） */
#define FIELD_TT_SWING_SPEED_DPS        240.0f  /* 达妙回转速度（电机侧 °/s，物理角速度为一半；fm=sw 可调 30..600） */
/* 地面深度对准点（像素）：整帧中心 (0, 0)，可用 fm=aim 微调。 */
#define FIELD_FLOOR_AIM_DX_PX      0
#define FIELD_FLOOR_AIM_DY_PX      0
/* 二层码垛对准点（像素）：整帧中心 (0, 0)。 */
#define FIELD_STACK_AIM_DX_PX      0
#define FIELD_STACK_AIM_DY_PX      0
#define FIELD_ARM_WORK_SIDE_THETA_CDEG  18426    /* 规范工作区/转盘侧角（到 RAW 前空爪提前转至此侧） */

/* ==================== 5. 紧凑比赛超时（保 3 分钟完赛 + 防 15 秒静止红线） ==================== */
#define FIELD_BOOT_PREP_TIMEOUT_MS      4000u   /* 上电 IMU 准备最久等待 */
#define FIELD_UNFOLD_TIMEOUT_MS         20000u  /* step0 全程超时（含出区斜切、补扫与展臂） */
#define FIELD_QR_WAIT_TIMEOUT_MS        600u    /* 保留给外部配置兼容；任务流程改用 FIELD_QR_RETRY_STOP_SEC 多车位停扫 */
#define FIELD_LEG_TIMEOUT_MS            12000u  /* 单段底盘行进上限（正常 3~8s，压进15s红线内） */
#define FIELD_ARM_ITEM_TIMEOUT_MS       25000u  /* 单件抓/放/取回兜底上限（内部相位超时已全部≤9.8s且自动收口） */
#define FIELD_RECOVER_TIMEOUT_MS        12000u  /* 持料中止后送回车槽回收上限（超时必须先松爪释放再跳件，禁止带料跨区） */
#define FIELD_RUN_TIME_BUDGET_MS        180000u /* 单轮运行时间3分钟 */
#define FIELD_RETURN_HOME_BUDGET_MS     145000u /* 发车超过此时间未完成则直接回启停区保回库分与计数核对 */
#define FIELD_WHEELS_DEAD_RESET_MS      8000u   /* 发车后四轮全部持续失联 >=8s（断电）自动复位回 WAIT */
#define FIELD_VISION_ALIGN_SOFT_MS      6000u   /* 视觉微调软上限（正常 1~2.5s；到时按当前最准位直接抓/放保基础分） */
#define FIELD_TT_ALIGN_SOFT_MM          180.0f  /* 转盘对弧单轴软行程上限（防震荡耗光时间，到限直进抓料） */
#define FIELD_PRESWING_WARN_MS          3000u   /* 预摆到转盘侧软超时（正常 ~1.5s）：安全窗内放行 */
#define FIELD_PRESWING_HARD_MS          5000u   /* 预摆无反馈硬超时：防撞车绕线 */
#define FIELD_PRESWING_SAFE_CDEG        1500    /* 预摆超时安全窗 ±15°（偏离则不盲降防撞车绕线） */
#define FIELD_NAV_PLAN_TIMEOUT_MS       3000u   /* 雷达无回帧告警/重试间隔 */
#define FIELD_POSE_TX_PERIOD_MS         60u     /* 0x50 位姿/目标帧上报周期 (~16Hz) */
#define FIELD_UI_STATE_PERIOD_MS        200u    /* 0x31 ARM03_STATE 推屏周期 (5Hz) */

/* ==================== 6. 运行旋钮默认值与范围 ==================== */
#define FIELD_LIFT_TRAVEL_RPM        1800u   /* fm=lspd 默认：行程段升降速度（转/分） */
#define FIELD_LIFT_SPEED_MIN_RPM     600u    /* fm=lspd 下限 */
#define FIELD_LIFT_SPEED_MAX_RPM     2800u   /* fm=lspd 上限 */
#define FIELD_SWING_SPEED_MIN_DPS    30.0f   /* fm=sw 下限（电机侧 °/s，物理角速度为一半） */
#define FIELD_SWING_SPEED_MAX_DPS    600.0f  /* fm=sw 上限（物理 300°/s） */
#define FIELD_NAV_SPEED_MIN_MM_S     100.0f  /* fm=spd 下限 */
#define FIELD_NAV_SPEED_MAX_MM_S     1000.0f /* fm=spd 上限（轮电机限幅 220 转/分≈910mm/s，再高走不出来） */
#define FIELD_TURN_WMAX_MIN_RAD_S    0.6f    /* fm=wmax 下限 */
#define FIELD_TURN_WMAX_MAX_RAD_S    2.2f    /* fm=wmax 上限 */
/* 1=每工位只在首件做一次精确对位（2 号环位：底盘对环→253→254，修正量记入工作侧偏置），
 * 之后换环只靠底盘直行、塔吊沿用修正角，不再视觉对位；取回切到位直接下探。fm=once 0 退回逐件对位。 */
#define FIELD_ALIGN_ONCE_DEFAULT     1u
#define FIELD_BOOT_SWEEP_DEFAULT     1u      /* 默认做出区补扫转向（雷达有效视场约 55°，step1 起地图锁定；fm=sweep 0 可关） */
#define FIELD_TT_QUICK_DEFAULT       1u      /* fm=ttq 默认：转盘第 2/3 件回转中外伸 + 直接预降 */
#define FIELD_RET_OVERLAP_DEFAULT    1u      /* fm=rovlp 默认：粗加工取回件间回槽(RETURN)并行闭环直行切下一环 */
#define FIELD_CORRIDOR_YAW_TOL_DEG   1.5f    /* 到站车头偏离工位走廊标准角超过此值，先原地微修 */

/* 场地物理尺寸 0..2400mm，留 250mm 里程计余量；越界立即拒发并停机回 WAIT（防场外乱走） */
#define FIELD_ARENA_OOB_MIN_MM       (-250.0f)
#define FIELD_ARENA_OOB_MAX_MM       2650.0f
#define FIELD_ARENA_POSE_OOB_MIN_MM  (-300.0f)
#define FIELD_ARENA_POSE_OOB_MAX_MM  2700.0f

/* 连续速度伺服对环、雷达静止停顿与下放前复核参数 */
#define FIELD_ALIGN_SERVO_KP         1.2f    /* 连续对环比例增益 (mm/s)/px */
#define FIELD_ALIGN_SERVO_VMAX_MM_S  80.0f   /* 对环连续伺服最大速度 mm/s（封顶防滑） */
#define FIELD_ALIGN_SERVO_VMIN_MM_S  5.0f    /* 死区外最小微动速度 mm/s（确保 X42 >= 1 RPM） */
#define FIELD_ALIGN_HOLD_MS          500u    /* ±3px 死区内持续静止保持时间 ms */
#define FIELD_ALIGN_NOFRAME_MS       1200u   /* 等首帧合格圆环图超时 ms（先切降阈值再放弃） */
#define FIELD_BOOT_SWEEP_PAUSE_MS    500u    /* +90° 补扫停顿 ms（确保静止雷达写入持久地图） */
#define FIELD_STILL_SAME_N           3u      /* 达妙反馈连续不变帧次数兜底 */
#define FIELD_STILL_COARSE_DEG       2.0f    /* 反馈连续不变兜底允许的粗窗 (°) */
#define FIELD_PLACE_CHECK_TOL_PX     5       /* 空环复核直接放行与不再纠偏死区 (±5px) */
#define FIELD_PLACE_CHECK_MAT_TOL_PX 8       /* 料顶参照放行门限 (±8px) */
#define FIELD_PLACE_CHECK_MAT_DIFF_PX 10     /* 料顶连续 2 帧互差 <=10px 才采纳 */
#define FIELD_PLACE_CHECK_SETTLE_MS  2000u   /* 进复核/切环停稳 2s 内曝光全丢 */
#define FIELD_PLACE_CHECK_SKIP_FRAMES 2u     /* 停稳后再丢弃前 2 帧才启动 4s 计时与纠偏 */
#define FIELD_PLACE_CHECK_HOLD_MS    200u    /* ±pass_tol 内连续保持 200ms 才放行 */
#define FIELD_PLACE_CHECK_VMIN_MM_S  15.0f   /* 复核超死区时最低纠偏速度 mm/s（破静摩擦） */
#define FIELD_PLACE_CHECK_TMO_MS     4000u   /* 复核有效首帧起算总超时上限 ms */
#define FIELD_PLACE_CHECK_MAX_ERR_PX 60      /* 复核偏差超 ±60px 判参照可疑，不动车直接失败 */

#endif /* APP_FIELD_PARAMS_H */
