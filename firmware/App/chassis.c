#include "chassis.h"
#include "cmsis_os.h"   /* osDelay */
#include "x42.h"
#include "time_ms.h"
#include <math.h>

/* ===== 几何常量定义在 chassis.h（odometry 复用） ===== */
#define CHASSIS_WHEEL_RPM_MAX     220.0f  /* 单轮限幅（220 rpm ≈ 911.4 mm/s） */

/* 轮位映射与方向补偿（换电机/重装必须重测）：
   [FL, FR, RL, RR] -> 电机地址 {1, 2, 4, 3}
   dir 补偿 {0,1,0,1}：右侧电机镜像安装；最终 dir = 补偿值 XOR（转速为负） */
static const uint8_t wheel_addr[4]    = {1, 2, 4, 3};
static const uint8_t wheel_dir_fwd[4] = {0, 1, 0, 1};

/* 麦轮逆解符号表（X 型布局标准公式，x 前 / y 左 / w 逆时针）：
   v_FL = vx - vy - (a+b)w
   v_FR = vx + vy + (a+b)w
   v_RL = vx + vy - (a+b)w
   v_RR = vx - vy + (a+b)w
   若某自由度实车方向相反，只翻转本表对应列符号，不改公式 */
static const int8_t k_vy_sign[4] = {-1, +1, +1, -1};   /* [FL, FR, RL, RR] */
static const int8_t k_w_sign[4]  = {-1, +1, -1, +1};

uint8_t Chassis_GetWheelAddr(uint8_t idx)
{
    return (idx < 4u) ? wheel_addr[idx] : 0u;
}

int8_t Chassis_GetWheelDirSign(uint8_t idx)
{
    if (idx >= 4u) { return -1; }
    return (wheel_dir_fwd[idx] == 0u) ? (int8_t)+1 : (int8_t)-1;
}

int8_t Chassis_GetWSign(uint8_t idx)
{
    if (idx >= 4u) { return -1; }
    return k_w_sign[idx];
}

void Chassis_Inverse(const ChassisTwist_t *tw, float rpm_out[4])
{
    if ((tw == NULL) || (rpm_out == NULL)) {
        return;
    }

    /* ω 对轮速的线速度贡献：(a+b)·ω，见逆解公式 */
    const float w_term = (CHASSIS_HALF_TRACK_MM + CHASSIS_HALF_WHEELBASE_MM) * tw->w;
    /* 线速度(mm/s) -> RPM：v·60/(2πR)，预合并 1/(2πR) */
    const float k_rpm = 60.0f / (2.0f * 3.14159265f * CHASSIS_WHEEL_RADIUS_MM);

    const float v_lin[4] = {
        tw->vx + (float)k_vy_sign[0] * tw->vy + (float)k_w_sign[0] * w_term,  /* FL */
        tw->vx + (float)k_vy_sign[1] * tw->vy + (float)k_w_sign[1] * w_term,  /* FR */
        tw->vx + (float)k_vy_sign[2] * tw->vy + (float)k_w_sign[2] * w_term,  /* RL */
        tw->vx + (float)k_vy_sign[3] * tw->vy + (float)k_w_sign[3] * w_term   /* RR */
    };

    for (int i = 0; i < 4; i++) {
        rpm_out[i] = v_lin[i] * k_rpm;
    }
    /* 轮速比例归一化：合成超限时四轮同乘一个比例而非逐轮夹持——
       逐轮夹持只砍超限轮会导致运动方向畸变；比例缩放保方向、只降模长。 */
    {
        float max_abs = 0.0f;
        for (int i = 0; i < 4; i++) {
            const float a = fabsf(rpm_out[i]);
            if (a > max_abs) { max_abs = a; }
        }
        if (max_abs > CHASSIS_WHEEL_RPM_MAX) {
            const float rate = CHASSIS_WHEEL_RPM_MAX / max_abs;
            for (int i = 0; i < 4; i++) { rpm_out[i] *= rate; }
        }
    }
}

/* Command ledger after TX completion, saturation and integer-RPM rounding.
 * This is not a driver ACK or measured wheel velocity. */
static float s_command_wheel_lin[4];

/* 诊断计数（chassis.h 有语义说明）：只增不减，诊断量不参与控制。 */
static uint32_t s_stop_faults = 0;
static uint32_t s_twist_faults = 0;

uint32_t Chassis_GetStopFaultCount(void)  { return s_stop_faults; }
uint32_t Chassis_GetTwistFaultCount(void) { return s_twist_faults; }

void Chassis_GetLastWheelLin(float lin_out[4])
{
    if (lin_out == NULL) { return; }
    for (int i = 0; i < 4; i++) {
        lin_out[i] = s_command_wheel_lin[i];
    }
}

/* 命令路径积分器：在 twist 发生变化、停车或被读取时，把上一条指令从上次
   结算时刻积分到现在。这样期望路径与实际编码器路径使用同一段时间窗口，
   不再拿当前一拍形态去解释整段历史位移。 */
static float    s_expected_wheel_dist[4];
static uint32_t s_expected_tick;
static uint8_t  s_expected_tick_valid;

static void Chassis_AccumulateExpectedWheelDistance(void)
{
    const uint32_t now = BSP_Time_GetMs();
    if (s_expected_tick_valid == 0u) {
        s_expected_tick = now;
        s_expected_tick_valid = 1u;
        return;
    }

    const float dt_s = (float)(now - s_expected_tick) * 0.001f;
    if (dt_s > 0.0f) {
        float lin[4];
        Chassis_GetLastWheelLin(lin);
        for (uint8_t i = 0u; i < 4u; i++) {
            s_expected_wheel_dist[i] += fabsf(lin[i]) * dt_s;
        }
    }
    s_expected_tick = now;
}

void Chassis_ResetExpectedWheelDistance(void)
{
    for (uint8_t i = 0u; i < 4u; i++) {
        s_expected_wheel_dist[i] = 0.0f;
    }
    s_expected_tick = BSP_Time_GetMs();
    s_expected_tick_valid = 1u;
}

void Chassis_GetExpectedWheelDistance(float expected_out[4])
{
    if (expected_out == NULL) { return; }
    Chassis_AccumulateExpectedWheelDistance();
    for (uint8_t i = 0u; i < 4u; i++) {
        expected_out[i] = s_expected_wheel_dist[i];
    }
}

/* 流式命令去重：运动循环每 ~90ms 重发速度帧，而 X42 每收一帧速度命令就重启
   acc 斜坡，目标未变也会反复爬坡。逐轮记录最后成功下发的 (dir,vel)，目标未变
   则跳过该轮（X42 速度模式本身保持上一条命令，跳过是安全的）。失效条件：
   Chassis_Stop（电机已停）、该轮发送/等待失败（帧可能没出去，不能记为已发）、
   同步启动（snF 预装载必须全发）。 */
static uint8_t s_last_dir[4];
static uint16_t s_last_vel[4];
static uint8_t s_last_valid[4] = {0, 0, 0, 0};

/* X42 速度斜坡档位（语义与安全边界见 chassis.h）。
   放在去重状态旁边：setter 必须能作废去重，否则改了档位但目标未变时帧被跳过，
   电机仍按旧斜坡运行。 */
static uint8_t s_acc_ramp = CHASSIS_ACC_RAMP_DEFAULT;

void Chassis_SetAccelRamp(uint8_t acc_ramp)
{
    if (acc_ramp == s_acc_ramp) { return; }   /* 同值不打断去重（幂等） */
    s_acc_ramp = acc_ramp;
    for (int i = 0; i < 4; i++) { s_last_valid[i] = 0u; }   /* 下周期四轮全重发 */
}

uint8_t Chassis_GetAccelRamp(void) { return s_acc_ramp; }

MotorBusStatus_t Chassis_SetTwist(const ChassisTwist_t *tw, bool use_sync)
{
    float rpm[4];
    Chassis_AccumulateExpectedWheelDistance();
    /* 最后一道闸：Chassis_Inverse 的 `if(rpm>MAX) else if(rpm<-MAX)`
       对 NaN 双向皆假，NaN 会直达 X42（float->int 是 UB，可能下发任意速度）。
       非有限/空指针输入拒绝并尝试 FE98，返回 INVALID；不能静默当成成功零速。 */
    if (tw == NULL ||
        !isfinite(tw->vx) || !isfinite(tw->vy) || !isfinite(tw->w)) {
        s_twist_faults++;
        (void)Chassis_Stop();
        return MOTOR_BUS_INVALID;
    }
    Chassis_Inverse(tw, rpm);
    for (int i = 0; i < 4; i++) {
        if (!isfinite(rpm[i])) {
            s_twist_faults++;
            (void)Chassis_Stop();
            return MOTOR_BUS_INVALID;
        }
    }

    MotorBusStatus_t st = MOTOR_BUS_OK;

    for (int i = 0; i < 4; i++) {
        /* 符号 -> 方向位：正 = wheel_dir_fwd（向前滚），负 = 翻转 */
        uint8_t dir = (rpm[i] >= 0.0f) ? wheel_dir_fwd[i] : (uint8_t)(wheel_dir_fwd[i] ^ 1u);
        uint16_t vel = (uint16_t)(fabsf(rpm[i]) + 0.5f);
        uint8_t snF = use_sync ? 1u : 0u;

        /* 逐轮去重：目标未变且上次成功下发 ⇒ 跳过（同步启动/失效态除外） */
        if ((use_sync == false) && (s_last_valid[i] != 0u) &&
            (s_last_dir[i] == dir) && (s_last_vel[i] == vel)) {
            continue;
        }

        MotorBusStatus_t s = X42_SetVelocity(wheel_addr[i], dir, vel, s_acc_ramp, snF);
        MotorBusStatus_t idle = MotorBus_WaitIdle();
        if ((s == MOTOR_BUS_OK) && (idle == MOTOR_BUS_OK)) {
            s_last_dir[i] = dir;
            s_last_vel[i] = vel;
            s_last_valid[i] = 1u;
            if (!use_sync) {
                Chassis_AccumulateExpectedWheelDistance();
                s_command_wheel_lin[i] = ((rpm[i] < 0.0f) ? -1.0f : 1.0f) *
                    (float)vel * (2.0f * 3.14159265f * CHASSIS_WHEEL_RADIUS_MM / 60.0f);
            }
        } else {
            s_last_valid[i] = 0u;             /* 帧可能没出去：下周期必须重发 */
            s_twist_faults++;                 /* 每失败帧计 1 */
        }
        if ((s != MOTOR_BUS_OK) && (st == MOTOR_BUS_OK)) {
            st = s;   /* 记录第一条失败，后续命令仍发完 */
        }
        if ((idle != MOTOR_BUS_OK) && (st == MOTOR_BUS_OK)) {
            st = idle;   /* TX 通道异常（超时自愈返回值）同样记录 */
        }
        osDelay(10);   /* 防粘包：官方例程每条命令后 10ms */
    }

    if (use_sync) {
        if (st != MOTOR_BUS_OK) {
            /* 部分/全部预装载失败：禁发同步广播，防“部分电机预装载、部分未装载”的混合启动；
               best-effort 停四轮清掉已预装载命令，由上层重发或走超时保护 */
            (void)Chassis_Stop();
            return st;
        }
        MotorBusStatus_t s = X42_SyncStart();
        MotorBusStatus_t idle = MotorBus_WaitIdle();
        if (s != MOTOR_BUS_OK || idle != MOTOR_BUS_OK) {
            s_twist_faults++;
            (void)Chassis_Stop();
            return (s != MOTOR_BUS_OK) ? s : idle;
        }
        Chassis_AccumulateExpectedWheelDistance();
        for (int i = 0; i < 4; i++) {
            s_command_wheel_lin[i] = ((rpm[i] < 0.0f) ? -1.0f : 1.0f) *
                (float)s_last_vel[i] * (2.0f * 3.14159265f * CHASSIS_WHEEL_RADIUS_MM / 60.0f);
        }
    }

    return st;
}

MotorBusStatus_t Chassis_Stop(void)
{
    MotorBusStatus_t st = MOTOR_BUS_OK;
    Chassis_AccumulateExpectedWheelDistance();
    s_last_valid[0] = s_last_valid[1] = s_last_valid[2] = s_last_valid[3] = 0u;  /* 电机已停：去重态失效 */

    for (int i = 0; i < 4; i++) {
        /* 单帧 BUSY/ERROR 不允许静默丢掉该轮停车帧：对瞬态失败退避重试
           （上限见 chassis.h），INVALID 不重试（重发同样非法）。 */
        MotorBusStatus_t s = MOTOR_BUS_INVALID;
        for (uint8_t att = 0u; att < CHASSIS_STOP_MAX_ATTEMPTS; att++) {
            s = X42_StopNow(wheel_addr[i]);
            if (s == MOTOR_BUS_OK) {
                MotorBusStatus_t idle = MotorBus_WaitIdle();
                if (idle == MOTOR_BUS_OK) { break; }   /* 本轮停车帧已发出 */
                s = idle;                              /* 通道异常（TxCplt 丢失）：退避重试 */
            }
            if (s == MOTOR_BUS_INVALID) { break; }     /* 参数错误重发同样非法：不重试 */
            (void)MotorBus_WaitIdle();                 /* BUSY：等在途帧走完（20ms 自愈） */
            osDelay(CHASSIS_STOP_RETRY_BACKOFF_MS);
        }
        if (s != MOTOR_BUS_OK) {
            s_stop_faults++;                           /* 重试耗尽，该轮停车帧未确认发出 */
            if (st == MOTOR_BUS_OK) { st = s; }        /* 返回第一条最终失败 */
        }
        if (s == MOTOR_BUS_OK) {
            Chassis_AccumulateExpectedWheelDistance();
            s_command_wheel_lin[i] = 0.0f;
        }
        osDelay(10);   /* 轮间防粘包：官方例程每条命令后 10ms */
    }
    return st;
}
