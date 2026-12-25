/**
 * @file arm.h
 * @brief 塔吊取件机构五轴位姿跟踪引擎（θ 回转 + #5 升降 + #6 伸缩 + 夹爪）
 *
 * 非阻塞 API：Arm_SetPose 只写目标即返回，Arm_Task（30ms 周期任务）负责下发与到位跟踪。
 */
#ifndef ARM_H
#define ARM_H
#ifndef GC1_WITH_SINGLE_ITEM
#define GC1_WITH_SINGLE_ITEM 0
#endif
#ifndef GC1_ARM_POSE_SAMPLING
#define GC1_ARM_POSE_SAMPLING 0
#endif
#ifndef GC1_DBG04_MODE
#define GC1_DBG04_MODE 0
#endif
#ifndef GC1_TT_LEG
#define GC1_TT_LEG 0
#endif
#ifndef GC1_FIELD_LIGHT
#define GC1_FIELD_LIGHT 0
#endif

#include <stdint.h>
#include <stdbool.h>
#define ARM_GRIP_OPEN_US 600u         /* 全开 µs；空爪张开/工作区释放用 */
#define ARM_GRIP_SLOT_OPEN_US 900u    /* 观察位/接近安全开度 µs */
#define ARM_GRIP_CLOSE_US 1180u       /* 空爪闭合上限 µs（无料闭合程度，过此堵转零漂） */
#define ARM_GRIP_GRAB_US 1230u        /* 夹料闭爪脉宽 µs（同源 sq=G） */

/* 三轴反馈统一采用 300ms 新鲜度阈值。 */
#define ARM_FEEDBACK_MAX_AGE_MS 300u
/* 转盘请求复用 profile 字段；常规对位用 1/253/254。 */
#define ARM_BENCH_TT_PROFILE 252u
/* 定位速度/16 细分及位置容差；反馈按同一运动能力检查。 */
#define ARM_POSITION_PULSES_PER_REV 3200u
#define ARM_LIFT_SPEED_RPM 1500u   /* 下探/转运升降速度（RPM，3200p/rev）；精放仍用 NEAR_DESC 300 */
#define ARM_TELE_SPEED_RPM 100u
#define ARM_LIFT_TOL_PULSE 320u
#define ARM_TELE_TOL_PULSE 48u

typedef struct {
    float    theta_deg;   /* θ 回转 °，驱动内转 rad */
    int32_t  lift_pulse;  /* #5 绝对脉冲（回零零位基准，raF=1） */
    int32_t  tele_pulse;  /* #6 绝对脉冲 */
    uint16_t grip_us;     /* 夹爪脉宽 µs（500-2500） */
} ArmPose_t;

typedef enum {
    ARM_OK = 0,
    ARM_BUSY,
    ARM_TIMEOUT,
    ARM_FAULT,
    ARM_NOT_CALIBRATED,
    ARM_NOT_SAFE_TRANSFER,
    ARM_STALE_FEEDBACK,        /* 反馈过期（追加在末尾，保持枚举数值不变，vofa 按数字打印 st=） */
    ARM_NO_ROUTE,              /* "车头侧"对应哪个转向未标定 ⇒ 不得回转 */
} ArmStatus_t;
typedef enum {
    ARM_POSE_HOME = 0, ARM_POSE_SCAN, ARM_POSE_PICK_PREP,
    ARM_POSE_PICK_LOW, ARM_POSE_LIFT, ARM_POSE_TRAY,
    ARM_POSE_PLACE_LOW,
    /* 回转避障的"最高最远"姿态。与底盘行驶收纳姿态不同——
       最高最远不适合跑车，不得复用本槽作为行驶收纳姿态。 */
    ARM_POSE_TRANSFER_CLEAR,
    ARM_POSE_COUNT
} ArmPoseId_t;

typedef enum {
    ARM_PHASE_IDLE = 0,
    ARM_PHASE_PICK_APPROACH,
    ARM_PHASE_GRASP,
    ARM_PHASE_VERIFY_GRASP,
    ARM_PHASE_SAFE_TRANSFER,
    ARM_PHASE_ROTATE_TO_STATION,
    ARM_PHASE_PLACE,
    ARM_PHASE_VERIFY_PLACE,
    ARM_PHASE_FAULT_HOLD,
} ArmActionPhase_t;

/* ---- 标定元数据 ----
 * 有效判据：cal_version != 0 且 machine_id == ARM_MACHINE_ID（全零位姿可以是合法标定值）。 */
#define ARM_MACHINE_ID 1u   /* 本机构构型标识号 */

typedef struct {
    uint16_t cal_version;   /* 0 = 未标定 */
    uint16_t machine_id;    /* 采集该标定时登记的 ARM_MACHINE_ID */
    uint32_t cal_tick_ms;   /* 标定时刻（仅记录与追溯，允许 0） */
} ArmCalMeta_t;

/* 到位证据分级：STOP_REPORTED 只证明"电机自报停转"，不是位置到达证明；
 * 承重/转运门只认 POSITION_OK（需该轴有已确证的绝对位置源 + 零位基准 + 容差，
 * 且实测位置与本次已成功下发的目标在同单位下比较成立）。 */
typedef enum {
    ARM_ARRIVAL_NONE = 0,
    ARM_ARRIVAL_STOP_REPORTED,
    ARM_ARRIVAL_POSITION_OK,
} ArmArrivalLevel_t;

/* ---- 真实位置证据契约 ----
 * 位置源类别是能力声明，不是元数据标签：只有能返回多圈绝对位置的源才够格。
 * X42 Emm 现有读回只有 0x35 转速与 0x36 单圈计数（0-65535 折回），
 * 单圈计数不得静默折算成多圈绝对位置（轴可能已多转，读数一模一样）。 */
typedef enum {
    ARM_POS_SRC_NONE = 0,          /* 默认：该轴没有绝对位置通路 ⇒ POSITION_OK 不可达 */
    ARM_POS_SRC_X42_SINGLE_TURN,   /* 已确证只有单圈读数：可作"在动/静止"证据，不构成位置证据 */
    ARM_POS_SRC_MULTI_TURN_ABS,    /* 多圈绝对位置源（当前驱动链无此通路） */
} ArmPosSource_t;

/* 单轴绝对位置标定与证据描述符。单位一律是"电机脉冲"，与 ArmPose_t 的 *_pulse 同尺度；
 * 不在本模块内隐式做毫米/角度换算。 */
typedef struct {
    ArmCalMeta_t   meta;
    ArmPosSource_t src;            /* 只有 MULTI_TURN_ABS 放行 POSITION_OK */
    int32_t        tol_pulse;      /* 到位容差（脉冲），须 >0 且有限 */
    uint32_t       counts_per_rev; /* 该源一圈计数，须 >0；仅登记/追溯用 */
    bool           origin_valid;   /* 零位基准是否由**本次上电**的成功回零建立 */
    int32_t        origin_pulse;   /* 回零完成瞬间的绝对读数 = 该轴零位基准 */
} ArmAxisCal_t;

/* 多圈绝对位置读数的唯一注入口。返回 false ⇒ 该轴本轮无位置证据（不得沿用旧值）。
 * 固件内默认不注册（驱动链只有单圈通路），恒为 NULL，因此 axis_position_ok() 恒 false，
 * POSITION_OK / CLEAR_READY / 转运门全部保持 fail-closed。
 * 注册前置条件：驱动适配层按器件手册确证某功能码返回多圈绝对位置，且单位、零位基准与容差均已标定。 */
typedef bool (*ArmAbsPosRead_t)(uint8_t addr, int32_t *abs_pulse_out);

/* 安全转运阶段（arm.c 内部推进，对外只读） */
typedef enum {
    ARM_XFER_IDLE = 0,
    ARM_XFER_CLEAR_LIFT,    /* 升降先到最高 */
    ARM_XFER_CLEAR_TELE,    /* 伸缩再到最远 */
    ARM_XFER_CLEAR_READY,   /* 停转 + 新鲜反馈 + 位置证据成立 ⇒ 锁存 */
    ARM_XFER_ROTATE,        /* 从车头侧有向回转（不取最短路径） */
    ARM_XFER_ROTATE_DONE,
    ARM_XFER_APPROACH,      /* 再接近指定车载台 */
    ARM_XFER_DONE,
} ArmTransferPhase_t;

typedef enum {
    ARM_XFER_VOID_NONE = 0,
    ARM_XFER_VOID_NEW_TARGET,   /* Arm_SetPose / GotoPose 抢走目标（受控接管，非安全取消） */
    ARM_XFER_VOID_GRIPPER,      /* 转运期间夹爪被改动（持料安全量 ⇒ 拒绝并安全取消） */
    ARM_XFER_VOID_FEEDBACK,     /* 反馈过期或事务失败 */
    ARM_XFER_VOID_FAULT,        /* 进入 FAULT / 急停 */
    ARM_XFER_VOID_DEVIATION,    /* θ 偏离已锁存的到位角 */
    ARM_XFER_VOID_PHASE,        /* 车开始行驶（相位门关闭）⇒ 转运作废 */
    /* 追加在末尾，保持既有枚举数值不变 */
    ARM_XFER_VOID_AXIS_EVIDENCE,/* 任一必要轴失去真实位置证据（读失败／过期／偏离目标） */
} ArmTransferVoid_t;

/* 有向回转路由：dir=+1 表示"θ 增大方向扫过车头侧"，-1 反之，0=未标定。
 * 只按标定方向走到目标角（mod 360），**绝不**自动选最短路径。
 * out_valid=0 ⇒ 方向未标定或输入非有限，travel 返回 0 且调用方必须拒绝动作。 */
float Arm_RouteSweepDeg(float from_deg, float to_deg, int8_t dir, int *out_valid);

void Arm_Init(void);                       /* 冷启动 WAIT；不自动回零、使能、开爪 */
void Arm_Task(void);                       /* 30ms 周期任务；WAIT 态无总线输出 */
bool Arm_SeqTakePlaceReleased(void);          /* 读走并清零"放置已进 RELEASE 松爪"锁存 */
bool Arm_FieldEmergencyReleaseGrip(void);     /* 仅发一次安全开爪(s_seq_slot_open_us)，不改相位/持料标志 */
bool Arm_FieldIsPlaceTouchdown(void);         /* 当前序列是否已进入过 ARM_SEQ_PLACE */
#if GC1_DBG04_MODE == 1 || GC1_TT_LEG || GC1_FIELD_LIGHT
/* 台架直发单件序列：固定步表 + 每步取三轴最大预估耗时驻停；
 * 不读反馈、不过 PRECHECK/UNFOLD/静止/锚点/到位窗门。
 * 只在 DBG04=FIXED_BASE / GC1_TT_LEG / GC1_FIELD_LIGHT 组合编译。sq=1 启动，sq=0 / x 停止发新目标。 */
bool Arm_BenchSeqStart(void);
void Arm_BenchSeqSetPlaceOnly(uint8_t mode); /* 码垛放置即停（sq=3置1/sq=1置0）：放环后空爪回车槽不取回 */
bool Arm_BenchSeqStartStack(uint8_t layers); /* 单色连续码垛sq=3<n>：n层自动衔接逐层抬料高80mm */
bool Arm_BenchSeqStartWorkPick(void);   /* 后半段：工作区取料→放回车上（sq=2） */
bool Arm_BenchSeqStartupHome(void);     /* 启动伸缩内回零+外伸停远，夹爪远离车体（sq=D） */
bool Arm_BenchSeqSetSlotTrim(uint8_t slot, int32_t cdeg); /* 逐槽θ偏置（sq=Y<slot>,<cdeg>） */
bool Arm_BenchSeqStartRetrieveBatch(uint8_t n, const uint8_t *colors); /* 批量取回环N→槽N，色序跟任务（sq=V） */
bool Arm_BenchSeqReturnHome(void);      /* 持料回收：当前 θ→回槽链释放（sq=r） */
bool Arm_BenchSeqStartWorkObserve(void); /* 环侧起步：当前位直接对中+253 参考，不回转（sq=w） */
bool Arm_BenchSeqStartPlaceSample(void); /* 持料同帧254取证，轴微动走Arm03（sq=v） */
bool Arm_BenchSeqStartTurntable(void);  /* 转盘抓取腿（sq=B）：预降+停稳即抓→回槽链 */
bool Arm_BenchSeqStartTtBatch(const uint8_t *colors, uint8_t n); /* 三色连续闭环（sq=B214）：整批派发，放完即衔接下一色 */
bool Arm_BenchSeqPlaceSampleActive(void);
bool Arm_BenchSeqMatSampleArm(void);    /* sq=J：物料采样 θ/tele jog 放行，不动视觉 */
bool Arm_BenchSeqSamplePose(int32_t *theta_cdeg, int32_t *lift_p, int32_t *tele_p);
bool Arm_BenchSeqRawPose(int32_t *theta_cdeg, int32_t *lift_p, int32_t *tele_p); /* 只读原始位姿，无需 sq=v（物料采样用） */
/* SamplePose 失败卡点位域（[POSE] wait why= 用）：bit0=lift原始读数失效、bit1=tele失效、
 * bit2=DM快照无效、bit3=DM快照过期；0=卡点在相位机内部。 */
unsigned Arm_BenchSeqSamplePoseWhy(void);
void Arm_BenchSeqAbort(void);
bool Arm_BenchSeqBusy(void);   /* 台架链是否在跑（UI readiness 用，不代表生产证据） */
/* 转盘腿终态收据仅可消费一次。holding 含释放未决，placed 记录入槽。 */
bool Arm_BenchSeqTtPoll(uint8_t *ok, uint8_t *holding, uint8_t *placed);
void Arm_BenchSeqTrimTheta(int32_t cdeg);  /* 台架源端 θ 微调（只动源端观察位，不写生产表） */
bool Arm_BenchSeqSetReturnOffset(int32_t cdeg); /* 下轮回车放料相对名义槽角的修正 */
bool Arm_BenchSeqSetHomeTele(int32_t pulse); /* sq=H：空闲时设回槽伸缩88..263p，不改抓取目标 */
void Arm_BenchSeqSetSlotOpen(uint16_t us);  /* 台架车/槽取料夹爪开度（sq=g<us>） */
void Arm_BenchGripSetUs(uint16_t us);       /* 台架夹爪单发（sq=o<us>，500..2500） */
void Arm_BenchSeqSetSrcContact(int32_t pulse);  /* 车上/源端接触深度（sq=c<pulse>） */
bool Arm_BenchSeqSetRotTele(int32_t pulse); /* sq=x：空闲时确认回转外伸位 0..3700p（不改生产标定表） */
void Arm_BenchSeqSetSwingLift(int32_t pulse); /* 回转前归顶目标覆盖（sq=T<pulse>；默认=顶2400） */
void Arm_BenchSeqSetRingObserveLift(int32_t pulse); /* 环侧观察高度覆盖（sq=O<pulse>；默认=24000） */
void Arm_BenchSeqSetSwingSpeed(float deg_per_s);   /* 回转θ速度覆盖（sq=S<deg/s>；30..150，默认=90） */
void Arm_BenchSeqSetTtObserveLift(int32_t pulse);  /* B转盘观察高度（sq=b<pulse>；默认=29333） */
void Arm_BenchSeqSetTtPredescLift(int32_t pulse);  /* B预降高度（sq=P<pulse>；0=不预降） */
void Arm_BenchSeqSetTtGrabLift(int32_t pulse);     /* B抓取接触高度（sq=Q<pulse>；>0 必填） */
void Arm_BenchSeqSetTtColor(uint8_t color);        /* B目标色（1红2黄4绿），同时设台架默认槽 */
void Arm_BenchSeqSetFineThLimit(int32_t cdeg);     /* 工作区精调θ累计安全界（sq=L，0=仅单步） */
void Arm_BenchSeqSetRingPitch(int32_t px);         /* 环距像素，邻环导航（sq=I，0=禁用） */
bool Arm_BenchSeqSetTtSlot(uint8_t slot);          /* 生产任务槽 1..3，在设色后调用 */
void Arm_BenchSeqTtArcReset(void);                 /* 新任务或离开 RAW 时清工作位和对弧 */
bool Arm_BenchSeqSetTtGripPx(int32_t px);          /* B夹持窗（sq=W<px>；10..80，扇区=3×） */
bool Arm_BenchSeqSetGripGrab(int32_t us);          /* 闭爪力度（sq=G<us>；900..2500，默认1980） */
bool Arm_BenchSeqSetTtAlign(float lat_gain, float fwd_gain); /* sq=K: B双轴增益 lat←dy(深度)、fwd←dx(环排)，单轴累计预算40mm */
/* ══ 单件工作区动作入口（与 sq= 链共用同一 s_seq 相位机）══
 * 本件车槽/目标环/颜色/层接触由任务计划逐件传入。
 * 放置=place_only 链（空爪对环→回槽取料→持料放置→放完停环侧待下一件）；
 * 同区连续放置件自动走批内衔接（复用帧锚直接对下一环，不回零复位）。
 * 取回=WorkPick 链（环侧→料心二维精对→夹取→回原槽释放）。
 * overlap_next_fwd_mm=取回件夹住抬离进回转段时底盘并行走向下一任务物料点的有符号
 * 位移（mm，0=不并行）；开环粗走，下一件 CHASSIS_ALIGN 精对补偿。
 * 完成/失败判定：Arm_SeqItemBusy() 假 && Arm_SeqItemSucceeded() 真=本件真实完成。 */
bool Arm_SeqStartPlaceItem(uint8_t vehicle_slot, uint8_t target_ring, uint8_t layer);
bool Arm_SeqStartRetrieveItem(uint8_t target_ring, uint8_t vehicle_slot, uint8_t color,
                              float overlap_next_fwd_mm);
bool Arm_SeqItemBusy(void);
bool Arm_SeqItemSucceeded(void);
/* 单位环距 mm 真值源（gfwd×环距px，缺测=0）；件间位移用。 */
float Arm_SeqRingPitchMm(void);
bool Arm_BenchSeqLiftTo(int32_t pulse);     /* 单轴升降绝对定位（专项验证用，不推进序列） */
bool Arm_BenchThetaTo(int32_t cdeg);            /* θ 绝对单发（sq=z<cdeg>），不推进序列 */
bool Arm_BenchThetaRel(int32_t delta_cdeg);     /* θ 相对单发（sq=R<cdeg>，负=车头侧），不推进序列 */
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
bool Arm_FieldPreSwingTheta(int32_t cdeg, float speed_dps); /* FIELD_LIGHT 高速预转，冷启先绑帧再使能 */
void Arm_FieldSetAim(int32_t floor_dx, int32_t floor_dy); /* fm=aim：地面深度对准点（像素） */
void Arm_FieldGetAim(int32_t *floor_dx, int32_t *floor_dy); /* 读当前生效的地面对准点 */
void Arm_SeqSetPlaceStackColor(uint8_t color); /* 层2码垛对位目标色(1..6=对已放物料顶面；0=对圆环) */
bool Arm_BenchSeqIsHolding(void);              /* 只读查询当前是否处于持料态 */
bool Arm_BenchSeqIsPostRelease(void);          /* 是否已进入释放后回位尾段 */
void Arm_SeqForceClearHolding(void);           /* 回收超时兜底清除持料锁，避免后续整场拒启动 */
bool Arm_FieldRecoverToSlot(uint8_t slot);     /* 持料中止后严格按互锁把料送回车槽(1..3)再松爪 */
void Arm_BenchSeqTrimWorkTheta(int32_t cdeg);  /* 工作区/转盘侧 90° 独立偏置（不连累槽侧 trim） */
bool Arm_SeqOverlapFailed(void);               /* 查询本件取回并行移车是否失败 */
bool Arm_FieldSetLiftSpeed(uint16_t rpm);       /* fm=lspd：行程段升降速度（转/分，600..2800） */
uint16_t Arm_FieldGetLiftSpeed(void);
void Arm_FieldSetAlignSkip(bool skip);          /* 本件免底盘对环（同站已对准过） */
bool Arm_FieldTakeAlignOk(void);                /* 读走"本次底盘对环收敛完成"标志 */
void Arm_FieldSetAlignLatched(bool latched);    /* 同工位持效收敛锁存（离站/重对清零，不随 Take 清零） */
bool Arm_FieldSwingStarted(void);               /* 空爪回转已开始（升降已释放） */
bool Arm_FieldPreReturnStarted(void);          /* 放置链空爪回槽回转已启动（对环完成后才可能为真） */
bool Arm_FieldReturnStarted(void);             /* 持料回槽(RETURN)回转已启动（升降已释放） */
bool Arm_FieldTakeTtAlignOk(void);             /* 读走"转盘工位视觉对弧已收敛"标志（供 RAW 位姿重锚定） */
void Arm_FieldSetX42Quiet(bool quiet);          /* 底盘并行直行期间臂不占 X42 总线 */
void Arm_FieldSetTtQuick(bool enable);          /* fm=ttq：转盘第 2/3 件快速衔接 */
bool Arm_FieldIsPreGrab(void);                  /* 放置链未闭爪前相位(pre_return/observe/descend) */
void Arm_FieldSetStackRingFirst(bool first);    /* 码垛到站首件先对环再对料心（每件放置前重设） */
void Arm_FieldSetShiftAfterPlace(bool enable);  /* 本件精对完持料切环，切完停稳臂侧才下放 */
bool Arm_FieldTakeFineTheta(int32_t *acc_cdeg); /* 读走"持料精调收口修正"(cdeg)，读后清零 */
void Arm_FieldSetPlaceCheck(bool enable, uint8_t ref_ring, bool ref_is_mat, uint8_t mat_color);
bool Arm_FieldFastLoop(void);                    /* 连续速度对环/下放前复核期间需要 5ms 高频轮询 */
#endif
void Arm_BenchSeqSetWorkContact(int32_t pulse); /* 现场调工作区放置/取回深度（sq=d<pulse>） */
/* 本车环侧对环增益（sq=A<lat>,<fwd>，mm/px）：dy→横移靠近/远离台面，
 * dx→前后沿1/2/3环排。只用于已确认的固定观察姿态；全零仍走原臂侧对中。
 * 拒 NaN/Inf/|增益|>10。 */
bool Arm_BenchSeqSetChassisGain(float lat_mm_per_px, float fwd_mm_per_px);
/* sq=N<1..3>：设目标环（底盘对环/ref253/254 对准该环心，塔吊固定）；默认2，三色逐环设。 */
bool Arm_BenchSeqSetTargetRing(uint8_t ring);
/* sq=U<1..3>：设取料源槽（槽N→环N）；默认2。起步须在该槽上方。 */
bool Arm_BenchSeqSetSourceSlot(uint8_t slot);
/* sq=F<1..3>：批量三色一次连放 槽1→环1…槽N→环N；起步须在槽1上方。 */
bool Arm_BenchSeqStartPlaceBatch(uint8_t n);
/* sq=M<fwd_mm>,<lat_mm>：观察位空闲时单轴定距标定，范围±40mm；不推进抓放。 */
bool Arm_BenchChassisStep(float fwd_mm, float lat_mm);
bool Arm_BenchThetaEnable(void); /* sq=Z：空闲且反馈新鲜时仅发DM使能，不发位置/重锚 */
uint8_t Arm_BenchThetaEnableWhy(void);
/* 单件放置分段计时（原始事件时刻，全部取自真实转换当拍）。
 * 放置耗时 = release_done_ms − align_done_ms；
 * still 时长 = align_done_ms − chassis_still_ms（底盘已静止的时长）。松爪完成前返回 false。 */
typedef struct {
    uint32_t chassis_still_ms;  /* 底盘最后一次实际运动结束时刻（无底盘路径=0） */
    uint32_t align_done_ms;     /* 对齐完成（chassis aligned / centered 后值） */
    uint32_t pick_done_ms;      /* 拿料完成（夹紧保持结束） */
    uint32_t swing_done_ms;     /* 回转到位（角度落窗+200ms） */
    uint32_t obs254_ms;         /* 持料 254 对心完成（仅 PRECISION_PLACE 构建） */
    uint32_t place_contact_ms;  /* 到放置接触深度 */
    uint32_t release_done_ms;   /* 放稳松爪完成 */
} Arm_BenchSeqTiming_t;
bool Arm_BenchSeqGetTiming(Arm_BenchSeqTiming_t *out);
#endif
bool Arm_IsWaitingForStart(void);           /* 不是“回零完成”或运动许可 */
bool Arm_HomeDone(void);                   /* 回零完成（已进 TRACKING） */
bool Arm_IsHoming(void);                   /* 正在碰撞回零（上电后 ≤10s；用于一键启动按键互锁） */

ArmStatus_t Arm_SetPose(const ArmPose_t *p);   /* 设定点即返回 ARM_BUSY（非阻塞） */
ArmStatus_t Arm_GotoPose(ArmPoseId_t id);      /* 取**已标定**的定点；未标定返回 ARM_NOT_CALIBRATED */
const ArmPose_t *Arm_TurntablePose(uint8_t station); /* 外部原料转盘 0-2；未标定返回 NULL */

/* 三个**固定车载物料台**（VEHICLE_STATION）与上面的外部转盘表是两张独立表，
   任何一条路径都不允许用另一张的标定值放行（转运只认车载台表）。 */
ArmStatus_t Arm_SetCalibratedVehicleStation(uint8_t idx, const ArmPose_t *p,
                                            const ArmCalMeta_t *meta);
const ArmPose_t *Arm_VehicleStationPose(uint8_t idx);
/* 外部原料转盘工位的标定写入；与车载台表互不相通（写这张不放行转运，反之亦然） */
ArmStatus_t Arm_SetCalibratedTurntablePose(uint8_t idx, const ArmPose_t *p,
                                           const ArmCalMeta_t *meta);

/* 标定写入入口：仅由标定回填路径调用，固件内没有任何运行时命令接到这里；
   写入本身不产生动作，动作仍要过相位门与反馈门。 */
ArmStatus_t Arm_SetCalibratedPose(ArmPoseId_t id, const ArmPose_t *p,
                                  const ArmCalMeta_t *meta);
/* #5/#6 绝对位置证据登记：源类别、容差、每圈计数与零位基准一起登记，
 * 任一项不合格该轴证据退回不可达；src != MULTI_TURN_ABS 时 POSITION_OK 恒不可达，转运门关闭。 */
ArmStatus_t Arm_SetAxisPositionCal(uint8_t axis, const ArmAxisCal_t *cal);  /* 0=#5 升降 1=#6 伸缩 */
/* 绑定多圈绝对位置读数入口（见 ArmAbsPosRead_t 注释）。传 NULL = 退回不可达；固件默认不注册。 */
ArmStatus_t Arm_BindAbsPosSource(ArmAbsPosRead_t read_fn);
/* "车头侧"对应 θ 的增大/减小方向（+1/-1）；0=未标定，转运拒绝。 */
ArmStatus_t Arm_SetTransferRoute(int8_t front_sign);

/* Reserved fail-closed APIs. No movement until a feedback-verified highest/
 * farthest sequence, on-board station table and front-side routing exist. */
ArmStatus_t Arm_BeginSafeTransfer(void);
ArmStatus_t Arm_BeginRotateToStation(uint8_t station);   /* station = 车载台 0-2，非转盘工位 */
ArmActionPhase_t Arm_GetActionPhase(void);
ArmTransferPhase_t Arm_XferPhase(void);
ArmTransferVoid_t Arm_XferVoidReason(void);
uint8_t Arm_SendFaultMask(void);         /* bit0=#5 bit1=#6 bit2=θ：发送失败位图 */
/* 安全取消闩锁：撤销旧目标 + 请求停车/保持后为真。
 * 停车未被新鲜零转速读回确认前（Arm_StopPendingMask()!=0）不接受任何显式接管，
 * 绝不虚报停止成功。 */
bool Arm_IsSafetyHold(void);
uint8_t Arm_StopPendingMask(void);       /* bit0=#5 bit1=#6：已请求停车但尚未确认停稳 */
/* θ 就地保持的发送确证：急停/取消时记录 DM_SetPosDeg 的发送状态。
 * Pending=true ⇒ 保持帧还没被 CAN 接受（可能仍在有界补发，也可能已耗尽）；
 * SendFailed=true ⇒ 补发已耗尽仍未送出 = "保持未确证"，绝不据此声称轴已守住。
 * 两者都不构成恢复许可：故障态仍只能排查后重新上电。 */
bool Arm_ThetaHoldPending(void);
bool Arm_ThetaHoldSendFailed(void);
bool Arm_AtTarget(void);                   /* 电机侧到位（自报停转 + θ 窗）——**不是**位置证据 */
bool Arm_Arrival(ArmArrivalLevel_t *out_level);  /* 到位证据分级 + 陈旧/失败即撤销锁存 */
/* 即时改夹爪目标（预张等）。持料转运期间夹爪是安全量——
 * 接近放置（APPROACH）全程冻结，释放门只认当场重验通过的到位证据
 * （快照车载台位姿 + 版本仍在册 + 逐轴本代下发确认 + 两轴新鲜绝对位置落在容差内 + θ 在快照角窗内
 *  + 相位安全 + 无闩锁/无未处理发送失败），相位枚举与固定 dwell 都不算证据；
 * 序列进入 DONE 后同样要当场重验，受理一次夹爪命令（含同值请求）不结束持料上下文，
 * 受理与实际下发之间证据丢失则 PWM 被扣住不发；上下文只能经显式受控接管（SetPose/GotoPose）、
 * 安全取消或重新上电结束，PWM 已发出不构成"放料完成"。
 * 实际派发 PWM 前当拍重新取证（θ poll + 两轴读速/读位置，独立于 GRIP ack），读失败=瞬时
 * （扣住→下拍重取→恢复后输出；持续失败由 track 10s 超时收口），检测到轴位移则扣住不放行。
 * 返回值：ARM_OK=已受理（下一拍下发）/ ARM_NOT_SAFE_TRANSFER=证据不足被拒 / ARM_FAULT=非法入参或 FAULT 态。 */
ArmStatus_t Arm_Gripper(uint16_t us);
/* bit0=#5 bit1=#6：停车命令已请求但尚未由新鲜零转速读回确认 */
uint8_t Arm_StopPendingMask(void);
void Arm_EStop(void);                      /* 停 #5/#6 + θ 伺服保持 + 夹爪保持 → FAULT */

/* 软件行程限幅纯函数：越界钳到边界；NaN 原样透传（比较全 false），
 * 亦消除 |INT32_MIN| 取负的潜在 UB。 */
static inline int32_t Arm_LimitI32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}
static inline float Arm_LimitF(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/* ============================================================================
 * DBG-03 塔吊启动展开与状态机接口
 * ============================================================================ */

/* 枚举类型定义 */
typedef enum { ARM03_DIAG=1, ARM03_STARTUP=2 } Arm03Mode_t;
typedef enum { ARM03_THETA=0, ARM03_LIFT=1,
               ARM03_TELE=2, ARM03_GRIP=3 } Arm03Axis_t;
typedef enum { ARM03_SCREEN=1, ARM03_PA5=2, ARM03_BENCH=3, ARM03_INTERNAL=4 } Arm03Source_t;
typedef enum { ARM03_WAIT=0, ARM03_PRECHECK=1, ARM03_UNFOLD=2,
               ARM03_READY=3, ARM03_DIAG_MOVE=4,
               ARM03_TRANSFER=5, ARM03_FAULT_HOLD=6 } Arm03State_t;
typedef enum { ARM03_START=1, ARM03_JOG=2, ARM03_RETURN_CLEAR=3,
               ARM03_ROTATE_RETRACT=4, ARM03_CANCEL=5 } Arm03Op_t;
typedef enum { ARM03_NONE=0, ARM03_QUEUED=1, ARM03_ACCEPTED=2,
               ARM03_DONE=3, ARM03_REJECTED=4,
               ARM03_BUSY=5, ARM03_FAILED=6 } Arm03Receipt_t;
typedef enum { ARM03_E_NONE=0, ARM03_E_MODE=1, ARM03_E_CONFIG=2,
               ARM03_E_BASE=3, ARM03_E_FEEDBACK=4, ARM03_E_STILL=5,
               ARM03_E_RANGE=6, ARM03_E_ROUTE=7, ARM03_E_BUSY=8,
               ARM03_E_SEND=9, ARM03_E_TIMEOUT=10,
               ARM03_E_HOLD=11, ARM03_E_CANCELED=12,
               ARM03_E_SESSION=13, ARM03_E_CONFLICT=14 } Arm03Error_t;

/* 反馈与请求结构 */
typedef struct {
    float theta_deg;
    int32_t lift_pulse, tele_pulse;
    uint32_t sampled_ms[3], generation[3];
    uint8_t valid_mask, origin_mask; /* bit0=theta, bit1=lift, bit2=tele */
} Arm03Feedback_t;

typedef struct {
    uint16_t session;       /* SCREEN=桥会话；PA5/BENCH=本次非零本地会话 */
    uint32_t id;            /* 非零，递增；source/session/id共同标识 */
    Arm03Source_t source;
    Arm03Op_t op;
    Arm03Axis_t axis;       /* 仅JOG使用；其他请求必须填0 */
    int32_t delta;         /* 仅JOG：theta=0.01deg，步进=pulse，grip=us */
    uint8_t target;         /* 仅机械原语：已登记目标编号；否则0 */
} Arm03Request_t;

/* 配置子结构：所有有效标记默认 false，数值 0 不冒充已标定。 */
typedef struct {
    bool     valid;
    int32_t  lo;
    int32_t  hi;
    uint32_t tol;
    uint16_t speed;                  /* theta=0.01deg/s；步进=RPM */
    uint8_t  acc;
    uint32_t feedback_max_age_ms;
    uint32_t timeout_ms;
} Arm03AxisCfg_t;

typedef struct {
    bool     valid;
    uint32_t max_abs_delta;
    uint32_t timeout_ms;
    /* 仅 GRIP 项使用；其他项必须为 0 */
    uint16_t grip_lo_us;
    uint16_t grip_hi_us;
} Arm03JogCfg_t;

typedef struct {
    bool     valid;
    int32_t  theta_observe_cdeg;     /* 机械 90° 映射后的观测角，0.01deg */
    int32_t  tele_outer_pulse;
    int32_t  lift_top_pulse;
    uint32_t lift_top_tol_pulse;
    bool     grip_boot_policy_valid;
    bool     lift_hold_valid;
    uint32_t timeout_ms;
    uint16_t grip_open_us;           /* 显式START通过PRECHECK后开爪；0=未标定，不可启用 */
} Arm03StartupCfg_t;

typedef struct {
    bool     valid;
    int32_t  lift_clear_pulse;
    int32_t  lift_top_pulse;
    int32_t  tele_turn_gate_pulse;
    int32_t  tele_final_pulse;
    int32_t  theta_target_cdeg;
    int8_t   lift_up_sign;           /* 只能 ±1 */
    int8_t   tele_retract_sign;      /* 只能 ±1 */
    int8_t   turn_sign;              /* 只能 ±1 */
    uint32_t timeout_ms;
} Arm03TransferCfg_t;

typedef struct {
    bool     valid;
    int32_t  lift_low_pulse;
    uint32_t tele_outer_tol_pulse;
    int32_t  inner_min_lift_pulse;
    int8_t   lift_up_sign;           /* 只能 ±1 */
    uint8_t  _pad[3];                /* 显式对齐，避免隐式填充差异 */
} Arm03LimitsCfg_t;

typedef struct {
    ArmCalMeta_t meta;
    Arm03AxisCfg_t axis[3];
    Arm03JogCfg_t jog[4];
    Arm03StartupCfg_t startup;
    Arm03TransferCfg_t transfer[3];
    Arm03LimitsCfg_t limits;
} Arm03Config_t;

/* 证据回调 */
typedef struct {
    bool (*read_axes)(Arm03Feedback_t *out);
    bool (*read_stationary)(uint32_t now_ms);
    bool (*check_swept_range)(const Arm03Request_t *req,
                             const Arm03Feedback_t *now);
    bool (*read_control_ready)(Arm03Source_t source, uint16_t session);
} Arm03EvidenceOps_t;

/* 状态快照 */
typedef struct {
    Arm03State_t state;
    Arm03Receipt_t receipt;
    Arm03Error_t error;
    Arm03Request_t request;
    uint32_t generation;    /* 状态/结果变更时递增 */
    uint32_t sampled_ms;
    uint16_t readiness_mask; /* 就绪状态位图 */
    uint8_t active_mask, done_mask; /* 沿用上述三轴位序，夹爪=bit3 */
    uint8_t start_consumed, stop_pending, theta_hold_pending;
    Arm03Feedback_t feedback;
} Arm03Snapshot_t;

/* DBG-03 核心 API */
Arm03Receipt_t Arm03_Submit(const Arm03Request_t *req);
/* 唯一Mission owner故障时撤销本次匹配START（含尚未取走的槽）。
 * 只置现有取消闩锁、不发IO、不分配伪用户id；不接受JOG/其他用途的取消。 */
bool Arm03_CancelStartup(const Arm03Request_t *started);
bool Arm03_GetSnapshot(Arm03Snapshot_t *out);
Arm03Receipt_t Arm03_SetConfig(const Arm03Config_t *cfg);
bool Arm03_BindEvidence(const Arm03EvidenceOps_t *ops);
/* 寻底重锚：调用者必须提供已核实且新鲜的硬底raw计数；逻辑零点与电机偏置一起更新。
 * 仅完全空闲受理，不发清零帧；本接口不自行证明物理硬底。 */
bool Arm03_RebaseTeleCache(int32_t tele_pulse, int32_t verified_raw_count);
/* 受控寻底令牌：仅武装期受理 ARM03_INTERNAL 来源的 TELE JOG。
 * 由 owner（X42Task 侧）在受控启动子步武装、寻底结束/失败即撤除；
 * 不给外部 JOG 开后门（外部来源不检查此令牌语义）。 */
bool Arm03_TeleHomeArmToken(void);
bool Arm03_TeleHomeDisarmToken(void);
/* 寻底 owner 的失败出口：撤令牌并挂起取消；下个 Arm_Task 先停再处理普通槽。 */
void Arm03_TeleHomeAbort(void);

/* 跨MCU复位的控制会话令牌：由ControlEpoch/flash启动链接入，0拒绝。
 * 只在未开放控制前绑定一次；不得用tick/UID/上电常量替代当前会话。 */
bool JetLink_BindControlEpoch(uint64_t epoch);
/* 只读查询已绑定令牌（未绑定返回 false，out 不写）。 */
/* WAIT显式确认本次raw=标准native+turns*360；不发电机帧，START后不可改。 */
bool Arm03_ConfirmThetaFrame(int32_t turns);
bool Arm03_GetControlEpoch(uint64_t *out);

#if GC1_WITH_SINGLE_ITEM
#include "arm_work.h"
#endif

#endif /* ARM_H */
