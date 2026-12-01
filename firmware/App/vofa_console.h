/**
 * @file vofa_console.h
 * @brief VOFA+ 运行时调参控制台（USART6 RX 行式文本命令，FireWater 模式直接可用）
 *
 * 命令（VOFA+ 命令框发送，'\n' 结尾；每条命令回 ACK 确认；完整清单以 .c 实现为准）：
 *   s=0.963   设 HWT yaw 比例系数（标定核心；车静止时发送，自动重新零位）
 *   t=86.6    设标定转弯目标角；l=1.2 转弯停机滞后预扣
 *   k=0.05 直行航向 Kp；kt=0.05 转弯 Kp；kl=0.5 横向位置环 Kp（0=off）；
 *   kc=0.085 滑行补偿（0=off）；kw=0.8 转弯角速度上限
 *   p=<i>,<v> 改段 p1 / v=<i>,<v> 改段 p2 / pl 打印全表
 *   m=1 启动（RAM 表）；m=2 仅返程（援场）；m=3 载入两批表并启动；m=0 请求中止
 *   z        手动重设航向零位（车静止时）
 *   ?        打印当前全部参数
 *
 * 塔吊机构（台架标定类命令；比赛构建 COMPETITION_BUILD 下除 m=/?/pl/x 外全部 NAK）：
 *   g=<us>     夹爪舵机脉宽（500-2500）
 *   e=1/0      DM4310 θ 使能/失能；d=<deg> θ 位置指令（固定 30°/s）；q=1 读一次 θ 反馈
 *   w=1        固化 θ 当前位置为零点（破坏性！仅人工对正后使用）
 *   h=<addr>   X42 #5/#6 触发碰撞回零（o_mode=2）；o=<addr> 读一次回零标志
 *   j=<5|6>,<pulse>  #5/#6 从回零零位绝对点动（位姿标定用）
 *   n=<0..7>   臂位姿表点到点；a 臂到位查询；x 臂急停（比赛构建可用）
 *
 * 视觉联调（比赛构建全部 NAK）：
 *   y=1 发一帧 VISION_REQUEST（物料·任意色·BODY·500ms）；观察 [JL] 行 gate= 结果
 *   y=2/3/4 发场景命令 V|mode|mat / ring / idle
 *
 * 非法值被 setter 限幅拒绝并回 NAK；改逻辑/结构仍需重新烧录。
 */

#ifndef APP_VOFA_CONSOLE_H
#define APP_VOFA_CONSOLE_H

#include <stdint.h>

void VofaConsole_Init(void);       /* 启动 USART6 RX IT 接收（任务启动时调用一次） */
void VofaConsole_Process(void);    /* 执行待处理命令（任务上下文；控制循环/空闲处周期调用） */

/* UART 中断分发接口（由 App/uart_callbacks.c 的 HAL 回调调用，勿在任务中直接调） */
void VofaConsole_OnRxByte(void);
void VofaConsole_OnUartError(void);

#endif /* APP_VOFA_CONSOLE_H */
