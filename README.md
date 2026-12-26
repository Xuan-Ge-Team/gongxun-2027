# C2027 智能搬运机器人 · 赛场版代码与硬件

2027 中国大学生工程实践与创新能力大赛「智能+」工程创新赛道 · 智能搬运赛项的整车代码和硬件工程。

机器人是麦克纳姆轮底盘加塔吊式机械臂。发车后按任务码自动完成两批物料：到原料区转盘取料，放到粗加工区的圆环上，再取回车上，最后到暂存区按颜色码垛，全程用激光雷达避障。

本目录是 **2026-11-29 定版的赛场版**，只保留整车实际运行用到的代码，供后续队员学习和接手。

## 目录

| 路径 | 内容 |
|---|---|
| `firmware/` | STM32F407 固件工程（CMake）。底盘、机械臂、整车任务流程都在这里 |
| `jetson/` | 车载上位机（Jetson Orin Nano）。视觉识别、雷达建图避障、触屏界面 |
| `turntable/` | 物料转盘控制板（STM32F103C6T6A）出厂固件的逆向重建、主机测试与编译产物 |
| `硬件/` | 车上现用的主控板工程文件（嘉立创 EDA 专业版） |
| `通讯协议.md` | 两块板子之间的串口帧格式、调试命令、触屏和网页地图接口 |
| `LICENSE` | 自研代码采用 MIT 许可 |

## 整车流程

流程写在 `firmware/App/field_mission.c` 的 `s_script[]` 表里，共 17 步：

| 步 | 名称 | 做什么 |
|---|---|---|
| 0 | UNFOLD+SWEEP | 出启停区，原地补扫让雷达看到障碍，同时展开机械臂、沿途扫码 |
| 1 | SCAN→RAW | 沿扫码通道开到原料区 |
| 2 | WAIT_QR | 确认已拿到任务码 |
| 3 | B1_RAW_GRAB | 第一批：在转盘上抓 3 件物料 |
| 4 | B1_RAW→RGH | 开到粗加工区 |
| 5 | B1_RGH_PLACE | 第一批：把 3 件物料放到对应编号的圆环上 |
| 6 | B1_RGH_PICK | 第一批：把 3 件取回车槽 |
| 7 | B1_RGH→TMP | 开到暂存区 |
| 8 | B1_TMP_PLACE | 第一批：暂存区放置 |
| 9–15 | 第二批 | 顺序同上 |
| 16 | RETURN_HOME | 回启停区 |

**任务码**是 15 个字符，形如 `124+123+421+321`，四组三位数依次是：第一批的颜色序、第一批的目的位置序、第二批的颜色序、第二批的目的位置序。颜色 1–6 对应红、黄、蓝、绿、黑、浅蓝。解析在 `firmware/App/task_code.c`。

**发车**有两种方式：触屏手势（北侧按住不动 0.8 秒，南侧上滑），或调试控制台发 `fm=go`。

## 两块板子的分工

| | STM32F407 | Jetson Orin Nano |
|---|---|---|
| 负责 | 四轮速度闭环、航向闭环、里程计；机械臂各轴动作与互锁；整车任务剧本 | 识别物料和圆环、读环内数字；雷达建图和 A* 避障规划；触屏界面和网页地图 |
| 不负责 | 不做视觉，不规划路线 | 不直接控制任何电机，只给 STM32 发“看到什么”和“走哪几个点” |

两边通过一条串口交换 4 种二进制帧，见 [通讯协议.md](通讯协议.md)。

## 代码导读：建议的阅读顺序

整个程序分三层：**整车任务剧本**决定“现在做哪一步”，**塔吊和底盘**各自决定“这一步的动作怎么做”，**上位机**负责看和规划路线。按下面的顺序读，每一层只用到前面的内容。

| 顺序 | 读什么 | 弄清什么 |
|---|---|---|
| 1 | 上面的“整车流程”，`firmware/App/field_params.h` | 比赛分 17 步；所有能调的参数（点位、速度、夹爪档位、流程开关）都在这一个文件里 |
| 2 | `firmware/App/field_mission.c` 的 `s_script[]` 和各步骤的函数 | 每一步“去哪、对什么、抓还是放”，一件失败时怎么跳过 |
| 3 | `arm_seq_enter.inc` → `arm_seq_tick.inc`（对照 `arm_seq_params.inc` 里的相位枚举） | 一次取放内部的几十个相位：进入每个相位时做什么（enter），每一拍在等什么、满足什么条件才走下一个相位（tick） |
| 4 | `arm_seq_common.inc` | 相位机共用的底层函数：轴目标怎么下发，升降和回转为什么必须互斥 |
| 5 | `arm_seq_vision.inc`、`arm_place_check.inc`、`arm_tt_leg.inc`、`arm_ring_align.inc` | 视觉怎么参与：请求回帧、对中、放前复核、转盘跟随、底盘对环 |
| 6 | `arm_core.inc`、`arm03_*.inc` | 上电初始化；收到 START 后的启动展开流程；回转零点为什么断电不丢 |
| 7 | `motion_core.inc`、`motion_straight_lateral.inc`、`motion_turn.inc`、`motion_move.inc`、`motion_local_follow.inc`、`motion_route.c`、`field_nav.c` | 底盘：直行、原地转、连续跟随；位姿估计；执行雷达给的路线 |
| 8 | `通讯协议.md`，`jetson/field_brain.py` | 两块板子怎么对话；上位机怎么识别物料和圆环、怎么规划路线 |

### 术语

| 词 | 意思 |
|---|---|
| 相位 | 一次取放里的一个步骤（如“回转中”“持料精调”“松爪”），`ARM_SEQ_*` 枚举列出了全部相位 |
| 03 引擎、`Arm03_*` | 启动展开引擎：收到 START 后开爪、把臂展开到工作位的那套状态机。名字来自开发阶段的编号 |
| 253、254 | 两种视觉请求的编号。253 是空爪时看三个圆环建立参考；254 是持料时对着目标做精调 |
| 对环 | 底盘前后左右挪动，把目标圆环对到相机画面中心；对的时候臂保持不动 |
| 放前复核 | 下放前再看一帧，确认料在环的正上方；偏了就修正，修不好就把料送回车槽并跳过这一件 |
| 帧锚、`frame_base` | 回转电机的绝对编码器只有单圈读数。上电后把“当前反馈角减去名义角”的整圈差记为基准，之后所有目标角都是“基准 + 固定角” |
| trim、learn | 回转角的微调：`fm=trim` 调三个车槽的零点，`fm=wtrim` 调工作区；`learn` 是本次发车第一件自己学出来的修正量 |
| `fm=` 命令 | 调试控制台的现场调参命令，全表见通讯协议 |
| 互锁 | 机械上不能同时做的动作，由软件强制排队：回转前升降要先到回转高度并断使能、伸缩要伸到最外侧工作位，回转到位后升降才重新使能 |
| 位姿 | 车在场地上的 x、y 和航向，由轮子里程和陀螺仪推算 |
| 持久障碍 | 雷达只在“按下发车开关时”和“补扫完成时”两个时刻记下的障碍物，规划路线只用这一份 |

## 硬件与接线

| 部件 | 接口 | 备注 |
|---|---|---|
| 主控 STM32F407VET6 | — | FreeRTOS，6 个任务，入口在 `firmware/Core/Src/freertos.c` |
| 底盘电机 ZDT X42 ×4 | USART1 总线，115200 | 麦克纳姆轮，地址 1/2/3/4 |
| 塔吊升降、伸缩电机 | 与底盘电机同一条总线 | 地址 5/6 |
| 塔吊回转 达妙 DM4310 | CAN1，1 Mbps | PD0/PD1 |
| 夹爪舵机 | TIM4 通道 2 PWM | 脉宽：900 全开，1195 环侧下探，1250 观察位与槽侧，1650 夹料 |
| IMU HWT101 | USART2，115200 | 航向角 |
| 二维码识别模块 | UART4，115200 | 读任务码 |
| 上位机 Jetson | USART3，115200 | PB10/PB11，接 Jetson 的 USB 串口（CH340） |
| 调试控制台 | USART6，115200 | PC6/PC7，文本行命令 |
| 调试器 | SWD | CMSIS-DAP 或 ST-Link |
| 相机 | Jetson USB | 默认采集 1280×720 |
| 激光雷达 思岚 C1 | Jetson USB 串口 | 装在物料槽下方，朝向偏置 90° |

### 硬件工程文件

`硬件/` 里是车上现用的主控板 V6.0 工程文件：`ProDoc_主控V6.0（已验证）_2026-12-01.epro2`。用嘉立创 EDA 专业版打开。

## 固件（`firmware/`）

### 代码地图

| 文件 | 作用 |
|---|---|
| `App/field_params.h` | 现场参数总表：场地点位、工位坐标、速度、夹爪档位、流程开关。改题和调参先看这里 |
| `App/field_mission.c/.h` | 整车任务剧本（17 步表）和现场调试命令 `fm=` |
| `App/field_nav.c/.h` | 位姿估计（轮子里程 + 陀螺仪航向）；执行雷达下发的折线或固定路线 |
| `App/field_link.c/.h` | 与上位机之间的 4 种串口帧 |
| `App/arm.c` + `App/arm_*.inc`、`arm.h` | 塔吊：回转、升降、伸缩、夹爪的取放动作序列。`arm.c` 是总装文件，代码在 17 个分块里（见表下）。改臂的动作前先读 `arm_seq_common.inc` 里的互锁说明 |
| `App/arm_feedback_source.c/.h` | 臂各轴位置反馈的来源与可信判定 |
| `App/arm_align.c/.h` | 对位时像素偏差到位移的换算 |
| `App/motion.c` + `App/motion_*.inc`、`motion.h` | 底盘动作：直行、横移、斜行、原地转、视觉连续跟随。`motion.c` 是总装文件，代码在 11 个分块里（见表下） |
| `App/motion_route.c/.h`、`motion_profile.c/.h` | 多段路线逐拍推进；速度规划 |
| `App/chassis.c/.h`、`odometry.c/.h` | 麦轮逆解（车身速度→四轮转速）；编码器里程计 |
| `App/mission.c/.h` | 早期的底盘跑图状态机。现场流程不用它发车，但仍参与编译（机械臂下发前会查它是否空闲） |
| `App/jetson_link.c/.h`、`jetson_link_uart.c/.h` | USART3 收发的底层：环形缓冲解析、发送 |
| `App/qr_scanner.c/.h`、`task_code.c/.h` | 二维码模块驱动；任务码解析 |
| `App/vofa_console.c/.h`、`vofa_rx.c/.h` | USART6 文本命令控制台，`fm=` 命令从这里进来 |
| `App/uart_callbacks.c`、`display_stat.c/.h` | 串口中断回调分发；抓取/放置/放置失败计数 |
| `Drivers/`、`Middlewares/MotorBus/` | X42、HWT101、DM4310、舵机驱动；电机总线收发 |
| `Core/`、`BSP/`、`Services/` | CubeMX 生成的外设初始化和任务入口；毫秒时钟；日志、故障捕获 |
| `GC_1.ioc` | STM32CubeMX 工程（引脚、时钟、外设、中断） |

`App/arm.c` 自己只有 include 列表，代码在同目录的 17 个分块文件里。它们按下面的顺序被包含，合起来才是一个完整的编译单元，不要单独编译，也不要调换顺序：

| 分块文件 | 内容 |
|---|---|
| `arm_core.inc` | 基础：常量、反馈读取、初始化与任务循环、到位判定、标定表、急停 |
| `arm03_request.inc` | 启动展开引擎（上）：请求、配置与对外接口 |
| `arm03_evidence.inc` | 启动展开引擎（中）：反馈取证、轴目标下发、回转零点保存 |
| `arm_seq_params.inc` | 取放参数表、相位枚举、状态结构 |
| `arm_field_switches.inc` | 现场开关：任务层与臂层之间传递的开关和参数 |
| `arm_seq_common.inc` | 取放公共函数：帧锚定、轴下发、互锁闸门、夹爪、日志 |
| `arm_seq_enter.inc` | 相位入口：进入每个相位时做什么 |
| `arm_seq_vision.inc` | 视觉伺服：请求回帧、停稳判定、对中 |
| `arm_place_check.inc` | 放前复核与底盘过冲阻尼 |
| `arm_tt_leg.inc` | 转盘取料：观察、对位、跟随 |
| `arm_ring_align.inc` | 整车对环与三环参考 |
| `arm_retrieve_overlap.inc` | 到位判定与取回并行移车 |
| `arm_seq_tick.inc` | 取放主循环：每个相位每一拍做什么 |
| `arm_seq_start.inc` | 启动入口：启动一次取放、码垛、回槽 |
| `arm_seq_field_entry.inc` | 现场任务入口、回槽收尾与调试参数 |
| `arm03_stop_jog.inc` | 启动展开引擎（下）：停机保持与单轴点动 |
| `arm03_runtime.inc` | 启动展开引擎（末）：就绪评估、展开流程、机械原语、主循环 |

`App/motion.c` 同样只保留 include 列表，代码按顺序拆在同目录的 11 个分块文件里：

| 分块文件 | 内容 |
|---|---|
| `motion_core.inc` | 基础：可调参数、航向修正、急停、轮反馈新鲜度门、操作代次、起步曲线 |
| `motion_profile.inc` | 限 jerk 的平移速度规划（候选）：状态、分段计划、终端收尾 |
| `motion_still_bootprep.inc` | 停稳判定、段首准备与 IMU 航向基准 |
| `motion_send_stop.inc` | 速度下发、停车时长预览、路线事务收尾 |
| `motion_route_steps.inc` | 路线段公共步：准备、里程计基准、停车事务、软停、排空 |
| `motion_straight_lateral.inc` | 直行与横移的逐拍路线步 |
| `motion_move.inc` | 斜行 MOVE 的逐拍内核与非阻塞本地入口 |
| `motion_turn.inc` | 直行旋转与原地转的逐拍路线步、路线类型调度 |
| `motion_entry_follow.inc` | 五个对外动作入口与跟随事务（Follow） |
| `motion_local_follow.inc` | 连续速度跟随（LocalFollow）与轨迹速度换算 |
| `motion_init_knobs.inc` | 轨迹接口、参数读写、初始化与序列复位 |

### 编译

需要 STM32CubeCLT 1.20.0（`arm-none-eabi-gcc` 13.3.1）、CMake ≥ 3.22、Ninja，都在 PATH 里。

```bash
cd firmware
cmake -S . -B build/A_FIELD_LIGHT -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=<firmware 的绝对路径>/cmake/gcc-arm-none-eabi.cmake \
  -DCMAKE_BUILD_TYPE=Release -DGC1_FIELD_LIGHT=ON -DGC1_WITH_TOWER_ARM=ON \
  -DCOMPETITION_BUILD=ON
cmake --build build/A_FIELD_LIGHT
```

产物是 `build/A_FIELD_LIGHT/GC_1.bin`（2026-12-25 改进后 171152 字节）。

- `GC1_FIELD_LIGHT=ON` 必须和 `GC1_WITH_TOWER_ARM=ON` 一起给。
- 上场固件必须带 `COMPETITION_BUILD=ON`（现已默认 ON）：它会关闭 `fm=`/`sq=`/`j=` 等调试控制注入。台架/现场调参若要用 `fm=`、`sq=`，需显式 `-DCOMPETITION_BUILD=OFF` 另编调试固件，测完换回比赛固件（且注意 `A_FIELD_TIME` 测量构建默认关 `COMPETITION_BUILD`，只能用于调试摸底，严禁比赛发车用）。
- **本目录只保证这一种配置能编译。** `CMakeLists.txt` 里其它构建选项对应的源文件已经不在包里。
- 同一份源码、同一版本工具链，每次重编得到的 `.bin` 逐字节相同，SHA-256 见文末“版本身份”。可以用它确认自己的编译环境没问题。

### 阶段 0 节拍测量构建（可选，不能用于比赛）

摸底 17 步节拍时，在比赛配置基础上加 `-DGC1_DBG_TIMESTAMP=ON` 另建一个目录（如 `build/A_FIELD_TIME`）编译烧录。该构建只改 USART6 日志：

- 每条调试日志行首带 `[开机毫秒] `（如 `[12345] [SEQ] lift released ...`），时间取日志产生时刻，不受串口排队延迟影响。
- 每步结束打印 `[FM] step <号> <名称> done <毫秒>ms`。
- 原有控制、互锁和参数不变；默认 OFF，与 `COMPETITION_BUILD=ON` 互斥，构建时需显式加 `-DCOMPETITION_BUILD=OFF`（仅调试用）。测完切回正常的 `A_FIELD_LIGHT` 固件。

### 阶段 0 测量构建重新配置命令

```bash
cmake -S . -B build/A_FIELD_TIME -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=<firmware 的绝对路径>/cmake/gcc-arm-none-eabi.cmake \
  -DCMAKE_BUILD_TYPE=Release -DGC1_FIELD_LIGHT=ON -DGC1_WITH_TOWER_ARM=ON \
  -DCOMPETITION_BUILD=OFF -DGC1_DBG_TIMESTAMP=ON
```

### 烧录

调试器配置用 `tark_wireless_dap.cfg`（无线 CMSIS-DAP）或 `gc1_stlink.cfg`（有线 ST-Link）。下面以无线为例：

```bash
cd firmware
# 1. 烧录并校验
openocd -f tark_wireless_dap.cfg -c "adapter speed 1000" \
  -c "program build/A_FIELD_LIGHT/GC_1.elf verify" -c shutdown
# 2. 从芯片读回，与本地的 .bin 逐字节比对
python tools/verify_flash_readback.py --image build/A_FIELD_LIGHT/GC_1.bin \
  --config tark_wireless_dap.cfg --output-dir build/flash_receipts/check
# 3. 复位运行。第 2 步结束时芯片是停住的，必须复位，不能只恢复运行
openocd -f tark_wireless_dap.cfg -c "adapter speed 1000" -c init -c "reset run" -c shutdown
```

### 用 CubeMX 改外设

`Core/Src` 下的外设初始化由 STM32CubeMX 从 `GC_1.ioc` 生成。改引脚、时钟、外设、中断后重新生成代码，手写的部分都放在 `/* USER CODE BEGIN ... */` 区内，不会被覆盖。

## 上位机（`jetson/`）

### 环境

- Ubuntu 22.04 + ROS 2 Humble
- 思岚雷达驱动 sllidar_ros2（本车装在 `~/c1_ros2_ws_7be92e16`，启动脚本会自动 source）
- Python 3 和依赖，见 `jetson/requirements.txt`（`rclpy` 来自 ROS 2，不要用 pip 装）
- 中文字体 Noto Sans CJK（触屏界面用）
- CH340/CH341 的 USB 串口驱动（内核没有自带时要自己加载 `ch341` 模块，否则主程序一直等串口）

### 部署和启动

把 `jetson/` 里的内容放到 Jetson 的 `~/vision/Vision_test_20261029`（可以用环境变量 `VDIR` 换路径），先按下一节做一次颜色标定，然后：

```bash
bash start_field_light.sh               # 比赛默认：雷达 + 主程序 + 触屏界面（不开网页；无 HSV 标定文件会拒绝启动）
bash start_field_light.sh --clear-map   # 换场地或挪过障碍物时先清掉历史障碍
bash start_field_light.sh --web         # 仅调试时显式开启本机 127.0.0.1:8767 网页地图
```

启动脚本会自动找串口：STM32 链路按驱动名 `ch341` 找，雷达按 `cp210x` 找。可以用环境变量 `MCU_UART`、`LIDAR_PORT`、`CAMERA_DEV` 手动指定。

### 颜色标定（第一次上车前要做；换相机或场地光照变化大时重做）

主程序靠一份 HSV 配置识别六种物料颜色。这份配置要用自己的相机和物料现场标定，本目录不带现成的。

```bash
cd ~/vision/Vision_test_20261029
python3 color_detection.py --hsv-profile hsv_profile.json --device 0
```

文件不存在时工具会从空白配置开始。**没有生成 HSV 标定文件时，`start_field_light.sh` 会直接报错退出**（不再空跑带失效视觉上场比赛）。窗口里的操作：

| 操作 | 作用 |
|---|---|
| 数字键 `1`～`6` | 选当前要标的颜色：1 红、2 黄、3 蓝、4 绿、5 黑、6 浅蓝 |
| 按住左键在物料上拖框 | 取样，可以多次累积 |
| `Shift` + 左键拖框 | 设置检测工作区（ROI） |
| 滑条 | 微调当前颜色的 H/S/V 上下界，画面实时显示六色识别结果 |
| `U` / `C` / `R` | 撤销 / 清空当前色 / 恢复中性全量程 |
| `S` | 保存 |
| `Q` 或 `Esc` | 退出，未保存的修改丢弃 |

六种颜色都取过样、工作区也设好之后按 `S` 保存；还缺哪一项会显示在窗口的状态栏里。文件保存为这个目录下的 `hsv_profile.json`，`start_field_light.sh` 启动时会自动加载。

工具要在图形界面里运行（车上的屏幕，或者通过 VNC 远程操作）。标定期间不要同时运行 `start_field_light.sh`，两者都要用相机。

### 代码地图

| 文件 | 作用 |
|---|---|
| `start_field_light.sh` | 一键启动：拉起雷达驱动、主程序、触屏界面 |
| `field_brain.py` | 主程序。串口收发、视觉识别、雷达避障、写触屏状态、网页地图，都在这一个进程里 |
| `field_lidar_planner.py` | 雷达规划：把扫描转成场地坐标下的障碍栅格，记住持久障碍，A* 搜出折线 |
| `field_ui.py` | 触屏界面（800×480）：显示任务码、计数、状态，识别发车手势 |
| `field_grid_viewer.py` | 网页地图（8767 端口）：实时点云、障碍、规划路线 |
| `color_detection.py` | 颜色标定工具（交互式窗口），生成主程序用的 HSV 配置 |
| `hsv_calibration.py`、`hsv_material_detector.py` | HSV 配置的校验与读取；按颜色找物料 |
| `ring_hough.py`、`ring_triple_detector.py`、`ring_digit.py`、`ring_anchor_geometry.py` | 霍夫圆找圆环；三环一起找；读环里的数字；由三环算参考位置 |
| `restart_sllidar.sh` | 雷达无数据时自动重启（主程序的看门狗会调用） |
| `config/ring_digit_templates/` | 环内数字 1/2/3 的模板图 |
| `observer/field_map_manifest_v1.json` | 场地固定结构（禁行区、工作区、启停区）的尺寸，网页地图用来画底图 |

部分视觉代码参考了西安理工 2025 年的开源实现，出处写在对应文件的开头。

### 看运行状态

- **触屏**：是否就绪、运行到第几步、任务码、抓取/放置/没放的件数。
- **`/tmp/field_ui_state.json`**：主程序每 0.2 秒写一次的状态，字段见通讯协议。
- **网页地图**：浏览器打开 `http://<车的 IP>:8767`。
- **日志**：`/tmp/field_brain.log`、`/tmp/field_ui.log`、`/tmp/sllidar_field_light.log`。

## 调参和改题

| 想改什么 | 改哪里 | 生效方式 |
|---|---|---|
| 场地点位、工位坐标、速度、夹爪档位 | `firmware/App/field_params.h` | 重编、重烧 |
| 流程顺序、批数 | `firmware/App/field_mission.c` 的 `s_script[]` | 重编、重烧 |
| 比赛现场临时调 | 调试控制台的 `fm=` 命令 | 立即生效，断电丢失 |

`fm=` 命令全表见 [通讯协议.md](通讯协议.md)。

## 两端必须同版

串口帧里 0x01 状态帧是 46 字节、0x02 视觉帧是 14 字节、0x03 可带 3 字节尾缀，都是后来加长的。只换一端会收错帧。本目录里固件和上位机是配套的，换就一起换。

## 版本身份

| 部件 | 大小 | SHA-256 |
|---|---|---|
| 原 11-29 基线固件 `GC_1.bin`（未改动源码重编） | 171116 字节 | `cae5777fec14c7ff3903c0021089b373444a8b2def10da104a94cc5e731ca230` |
| 2026-12-25 规则整改比赛固件 `build/A_FIELD_LIGHT/GC_1.bin`（`COMPETITION_BUILD=ON`） | 170672 字节 | `c6338ce87fa9899a27ef69eace78a044274897e21a52f06bfaf869723c7f0dd5` |
| 2026-12-25 规则整改前固件（仅保留历史对照） | 171152 字节 | `9f047ba40de90b3590b4a680e1e0965f26d6b219b2c6e5188de76fdca3d36831` |

车上实际部署的是 2026-11-29 的版本。原始目录在它的基础上只整理了源码的可读性，没有改任何运行代码：删掉 `arm.c` 里现场不编译的分支，并把它按功能拆成 17 个分块文件，`motion.c` 也拆成了 11 块；加入标定工具 `color_detection.py`。原始源码重新编译得到的 `.bin` 与车上逐字节相同；上位机脚本去掉注释后与车上版本相同，所以上表里上位机几个文件的大小和校验值与车上的不一样，功能没有差别。

2026-12-25 在本目录做了三项改进（未改互锁顺序和默认运动参数，上位机未动）：回转外伸位默认值不再冒充“现场已确认”，且 `sq=x` 确认值跨取放件保留；增加只影响 USART6 日志的测量构建选项 `GC1_DBG_TIMESTAMP`（默认 OFF）；依据模型/机械文档在升降、横移最低下发口加入模型级行程护栏（升降 0..132000p、横移 -1200..3700p，非实物行程标定；回转角域仍无可靠依据未限幅；主机专用测试入口仅在 `GC1_HOST_SIM` 下编译）。默认固件的 SHA-256 因此与车上 11-29 基线不同，烧录前看清上表。测量固件只用于摸底，不可用于比赛。主机 SIL 与验证报告在 `../sim/` 和 `../电控完善报告.md`。

## 第三方组件与许可

| 组件 | 许可 | 位置 |
|---|---|---|
| STM32F4xx HAL Driver | BSD-3 | `firmware/Drivers/STM32F4xx_HAL_Driver/LICENSE.txt` |
| ARM CMSIS | Apache-2.0 | `firmware/Drivers/CMSIS/LICENSE.txt` |
| FreeRTOS | MIT | `firmware/Middlewares/Third_Party/FreeRTOS/Source/LICENSE` |

自研代码（`firmware/App`、`jetson` 等）采用 MIT 许可，见 `LICENSE`。部分视觉代码移植自创源启明和西安理工的公开实现，出处写在对应文件的开头。

## 联系

有任何问题可以联系作者：1271854546@qq.com
