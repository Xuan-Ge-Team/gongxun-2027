#ifndef APP_CHASSIS_CHASSIS_H
#define APP_CHASSIS_CHASSIS_H

#include <stdint.h>
#include <stdbool.h>
#include "motorbus.h"

/* 麦轮逆解 + 四轮速度下发
   职责：车体速度 (vx,vy,w) -> 四轮 RPM（纯函数 Chassis_Inverse）-> X42 速度命令
   轮位映射与方向补偿的唯一所有者 */

/* 车体坐标（全工程基准）：
   +x 前进 = 四轮"向前滚"的方向（滚动轴）
   +y = 扫码模块所在侧（"车头"方向，⊥ 滚动轴）；+vy = 向扫码侧横移
   +w = 俯视逆时针为正 */

typedef struct
{
    float vx;   /* mm/s，+x 前进 */
    float vy;   /* mm/s，+y 向扫码侧横移 */
    float w;    /* rad/s，+w 俯视逆时针 */
} ChassisTwist_t;

/* ===== 底盘几何（odometry 模块复用） ===== */
#define CHASSIS_HALF_TRACK_MM     110.0f  /* a：左右轮距一半（220 / 2） */
#define CHASSIS_HALF_WHEELBASE_MM 105.0f  /* b：前后轴距一半（210 / 2） */
/* R：驱动轮有效滚动半径（含辊尖凸出，非鼓体半径）。
   本常数同时用于 odometry.c（里程计算）与 chassis.c（逆解 mm/s->RPM）。 */
#define CHASSIS_WHEEL_RADIUS_MM   39.55f

/* 逆解纯函数：车体速度 -> 四轮带符号 RPM，顺序 [FL, FR, RL, RR]
   无副作用，主机侧可金向量测试 */
void Chassis_Inverse(const ChassisTwist_t *tw, float rpm_out[4]);

/* 轮配置查询（轮序 [FL,FR,RL,RR]；odometry 复用，避免地址表多处拷贝） */
uint8_t Chassis_GetWheelAddr(uint8_t idx);     /* -> 电机地址 {1,2,4,3}；idx>=4 返回 0 */
int8_t  Chassis_GetWheelDirSign(uint8_t idx);  /* +1: dir=0 / -1: dir=1（沿前进方向轮自身转向） */
int8_t  Chassis_GetWSign(uint8_t idx);         /* +w（逆时针）自转时该轮的滚动方向（逆解符号表 k_w_sign） */

/* 停车重试策略：
   停车是安全关键动作，单帧 BUSY/ERROR（通道瞬态）不允许静默丢帧。
   上限 3 = 首发失败后"清通道 + 退避"再试两次：覆盖一次在途帧未发完
   （BUSY）与一次 TxCplt 丢失自愈（WaitIdle 20ms 超时）。最坏总时长
   4 轮 × 3 次 × (20ms WaitIdle + 10ms 退避) ≈ 360ms；
   总线彻底故障时故障计数与返回值会让问题可见。 */
#define CHASSIS_STOP_MAX_ATTEMPTS  3u
#define CHASSIS_STOP_RETRY_BACKOFF_MS 10u  /* 失败退避，与轮间防粘包同节奏 */

/* 下发四轮速度命令（每条命令后 MotorBus_WaitIdle + 10ms 防粘包）。
   use_sync = false：snF=0 立即执行，约 30ms 内四轮先后到速——适合连续流式更新
   use_sync = true ：snF=1 预装载 + FF66 广播同步启动——四轮严格同时起步
   返回第一条失败命令的状态；全部成功返回 MOTOR_BUS_OK。
   单帧失败只记录（Chassis_GetTwistFaultCount）不内部重试：流式模式下一控制
   周期天然重发；use_sync=true 失败时内部已 best-effort 停车并由调用方处置。 */
MotorBusStatus_t Chassis_SetTwist(const ChassisTwist_t *tw, bool use_sync);

/* 四轮立即停止（FE 98，帧间 10ms）。
   每轮最多尝试 CHASSIS_STOP_MAX_ATTEMPTS 次（BUSY/ERROR/TIMEOUT 退避重试，
   INVALID 不重试）；返回第一条**最终失败**（重试耗尽）的状态，全部成功返回
   MOTOR_BUS_OK。最终失败的轮数累计进 Chassis_GetStopFaultCount()。 */
MotorBusStatus_t Chassis_Stop(void);

/* 诊断计数：只增不减，uint32 回绕无害（诊断量）。
   stop：重试耗尽仍未发出的停车帧轮数；twist：下发失败的轮速命令帧数。 */
uint32_t Chassis_GetStopFaultCount(void);
uint32_t Chassis_GetTwistFaultCount(void);

/* X42 速度斜坡档位（0xF6 帧的 acc 字节，全局同值，不逐轮差异化）。
   默认 150：名义斜坡 20000/(256-150)=188.679 RPM/s ≈ 781.4 mm/s²
   （ZDT X42S 手册 V1.0.5 §5.3.7 p.53）。
   软件梯形（MotionGeom_TrapSpeed）与电机内部斜坡是双重整形：
   档位太小电机跟不上软件规划（滞后堆积），太大则软件整形失效。
   值域 0~255 只是该字节可表示的范围，不代表都安全，setter 不夹不改。
   改档位会作废逐轮去重（否则帧发不出去）；同值重复设不作废。 */
#define CHASSIS_ACC_RAMP_DEFAULT 150u
void     Chassis_SetAccelRamp(uint8_t acc_ramp);
uint8_t  Chassis_GetAccelRamp(void);

/* 最近成功发送的逐轮命令速度（mm/s，已经比例限幅、整数 RPM 量化），[FL,FR,RL,RR]。
   仅供诊断：可信轮判据不能拿它解释整段累计位移。
   各轮停车帧发送成功后清零；失败轮保留旧命令估计。TX 完成不是驱动器 ACK，
   也不是实际轮速反馈；同步广播不确定时仍以急停处理。 */
void Chassis_GetLastWheelLin(float lin_out[4]);

/* 当前动作段的四轮**期望路径长度**（mm，非反馈值）。
   由每次已下发的 twist 按真实命令持续时间积分，使用绝对值累计，顺序
   [FL,FR,RL,RR]。里程计把它与同一段内实际编码器绝对路径比较，避免把
   "历史累计位移 / 当前一拍指令形态"混成一个时间尺度。
   Odom_Reset() 会在段首清零；不要把本量当成地面真实位移。 */
void Chassis_ResetExpectedWheelDistance(void);
void Chassis_GetExpectedWheelDistance(float expected_out[4]);

#endif
