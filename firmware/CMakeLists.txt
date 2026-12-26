cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME GC_1)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        BSP/time_ms.c
        Services/log.c
        Services/dbg_print.c
        Services/device_health.c
        Services/fault.c
        Services/reset_diag.c
        Drivers/X42/x42.c
        Drivers/HWT101/hwt101.c
        Drivers/HWT101/hwt101_probe.c   # 帧型/帧长直方图（纯整数旁路）
        Drivers/Servo/servo.c
        Drivers/DM4310/dm4310.c
        App/chassis.c
        App/odometry.c
        App/motion.c
        App/motion_route.c      # 逐拍路线共享核（union 上下文/next_due 调度/owner 仲裁；状态机在 motion.c）
        App/motion_profile.c    # 平移七段限 jerk 参考候选（纯几何；默认关）
        App/mission.c
        App/arm.c               # 塔吊跟踪引擎
        App/arm_align.c         # 工具端相机视觉微调纯算法
        App/vofa_console.c
        App/vofa_rx.c           # 无线控制台整行分帧/固定命令队列，不碰电机通信
        App/uart_callbacks.c
        App/qr_scanner.c
        App/task_code.c
        App/display_stat.c         # 显示统计计数
        App/jetson_link.c          # JetsonLink V1.5 帧解析核心（HAL-free）
        App/jetson_link_uart.c     # JetsonLink USART3 HAL 适配层
        Middlewares/MotorBus/motorbus.c)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    BSP
    Services
    App
    Drivers/X42
    Drivers/HWT101
    Drivers/Servo
    Drivers/DM4310
    Middlewares/MotorBus
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# 比赛构建开关：ON 时定义 COMPETITION_BUILD，禁用赛中调试/调参能力
#   （VOFA 参数注入命令、JetsonLink 台架打印、SafetyTask 观测日志）
#   用法：cmake --preset Release -DCOMPETITION_BUILD=ON（或 CLion CMake options 加同名变量）
option(COMPETITION_BUILD "Competition build: disable runtime tuning/logs" ON)
# 现场调试/台架构建需要 fm=/sq= 与日志镜像时显式传 -DCOMPETITION_BUILD=OFF。
if(COMPETITION_BUILD)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE COMPETITION_BUILD)
endif()

# 塔吊/机械臂编译期开关：
#   OFF（默认）= 不初始化 Servo/DM4310/Arm、不创建 ArmTask。
#   ON = 初始化到冷 WAIT/Prepare，由显式 SCREEN START 经唯一 owner 推进；不自动碰撞回零。
#   App/arm.c、Drivers/Servo、Drivers/DM4310 与 VOFA 臂调试命令始终参与编译
#   （只是不再初始化），保证两种取值都能链接，切换不需要改源文件列表。
option(GC1_WITH_TOWER_ARM "Build tower drivers/ArmTask (cold WAIT; explicit SCREEN START)" OFF)
if(GC1_WITH_TOWER_ARM)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_WITH_TOWER_ARM=1)
    message("Tower arm: ENABLED (Servo/DM/Arm init + ArmTask)")
else()
    # OFF 分支显式定义为 0，避免依赖“未定义标识符按 0 求值”的隐式预处理规则，
    # 使 `#if !GC1_WITH_TOWER_ARM` 语义明确；切换取值时会触发一次全量重编。
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_WITH_TOWER_ARM=0)
    message("Tower arm: DISABLED (base-only run build)")
endif()

# 看门狗总开关（默认 ON）：OFF 为诊断构建，不启动 IWDG，用于区分看门狗复位与硬件 NRST 复位。
# 注意：OFF 构建不得用于比赛或带电机长程运行（任务卡死时无自动复位保护）。
option(GC1_WITH_IWDG "Start the independent watchdog at boot (OFF = diagnostic build only)" ON)
option(GC1_WITH_MOTORBUS_RX_PROBE "Record UART1 RX timing for stationary SWD diagnosis only" OFF)
if(GC1_WITH_MOTORBUS_RX_PROBE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_MOTORBUS_RX_PROBE=1)
    message("MotorBus RX probe: ENABLED (stationary diagnosis; acceptance rules unchanged)")
endif()
if(GC1_WITH_IWDG)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_WITH_IWDG=1)
    message("IWDG: ENABLED (normal build)")
else()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_WITH_IWDG=0)
    message("IWDG: DISABLED (diagnostic build for reset-source bisection - DO NOT RUN MOTORS / NOT FOR COMPETITION)")
endif()

# 阶段 0 摸底测量构建：USART6 每条日志加 [开机毫秒] 前缀，17 步结束各打一条耗时。
# 默认 OFF，比赛构建不得开启；只为采集节拍表，不改控制逻辑。
option(GC1_DBG_TIMESTAMP "Prefix USART6 debug lines with boot milliseconds (measurement build; not for competition)" OFF)
if(GC1_DBG_TIMESTAMP)
    if(COMPETITION_BUILD)
        message(FATAL_ERROR "GC1_DBG_TIMESTAMP is a measurement option and cannot be combined with COMPETITION_BUILD")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_DBG_TIMESTAMP=1)
    message("Debug timestamps: ENABLED (measurement log build; controls unchanged)")
else()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_DBG_TIMESTAMP=0)
endif()

# IMU 诊断旁路：HWT101 的 0x52 帧捕获三张表（帧型直方图 / 整帧原文 / 成对环）。
# 开发态默认 ON；比赛构建强制 OFF 且不可覆盖，确保比赛镜像不引入额外诊断路径。
option(GC1_WITH_IMU_PROBE "Build HWT101 0x52 frame-capture bypass (diagnostics; dev only)" ON)
if(COMPETITION_BUILD)
    if(GC1_WITH_IMU_PROBE)
        message("IMU probe: FORCE-DISABLED by COMPETITION_BUILD (match image carries no diagnostic bypass)")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_IMU_PROBE=0)
elseif(GC1_WITH_IMU_PROBE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_IMU_PROBE=1)
    message("IMU probe: ENABLED (0x52 capture tables compiled into the image)")
else()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_IMU_PROBE=0)
    message("IMU probe: DISABLED (base control build, no bypass)")
endif()

# 组合守卫：GC1_WITH_TOWER_ARM 默认 OFF，单开 -DCOMPETITION_BUILD=ON 会产出无臂镜像，
# 此处给出警告提醒；装有塔吊时请显式加 -DGC1_WITH_TOWER_ARM=ON。
if(COMPETITION_BUILD AND NOT GC1_WITH_TOWER_ARM)
    message(WARNING "COMPETITION_BUILD=ON with GC1_WITH_TOWER_ARM=OFF: "
                    "塔吊初始化/ArmTask 将被剥离，臂不会有任何响应。"
                    "若塔吊已装车，请加 -DGC1_WITH_TOWER_ARM=ON。")
endif()

# 台架 A/B 候选启用开关：
#   OFF（默认）= 生产/比赛构建，不编译 App/s1e_bench_candidate.c、不定义宏。
#   ON  = 台架 A/B 专用：Core/Src/freertos.c 的 X42TestTaskEntry 在 Motion_Init() 之后
#                 调用一次 S1E_BenchCandidateApply()；参数唯一来源为
#                 App/s1e_bench_candidate_config.h（不提供控制台开关，防误开/忘关）。
option(GC1_S1E_BENCH_CANDIDATE "Enable S1-E1 profile candidate at boot (DBG-02 bench A/B only)" OFF)
if(GC1_S1E_BENCH_CANDIDATE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_S1E_BENCH_CANDIDATE=1)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/s1e_bench_candidate.c)
    message("S1-E1 bench candidate: ENABLED (boot-time apply; DBG-02 bench A/B only)")
else()
    message("S1-E1 bench candidate: disabled (production default)")
endif()

# 塔吊启动与任务编排相关编译期开关：
option(GC1_WITH_SINGLE_ITEM "Build the shared 04+ single-item core" OFF)
option(GC1_FIELD_LIGHT "Build lightweight field-first main chain (dual-track; bypasses Mission06/SiRuntime/NavRouteOwner)" OFF)
option(GC1_WITH_RUN_QR "Build run-bound QR receiver (future Mission owner only)" OFF)
# Mission05（两笔台架流程）与 Mission06（完整两批任务）互斥，同镜像只允许一个 Mission owner。
# 在父开关外声明，防止 SINGLE_ITEM=OFF 时静默忽略指定的 Mission/NAV 选项。
option(GC1_MISSION05 "Build Mission05 orchestrator (05 two-job flow)" OFF)
option(GC1_MISSION06 "Build Mission06 orchestrator (06 full 24-item flow)" OFF)
option(GC1_NAV "Build NAV execution layer" OFF)
set(GC1_MISSION_CONFIG_DIR "" CACHE PATH "Directory generated by compile_mission_config.py")
if(GC1_MISSION_CONFIG_DIR)
    foreach(config mission06_measured.inc mission_nav_config.inc mission_nav_routes_measured.inc si_work_stability.inc
            raw_follow_pose_calibration.inc raw_follow_control_calibration.inc si_static_calibration.inc si_local_motion.inc)
        if(NOT EXISTS "${GC1_MISSION_CONFIG_DIR}/${config}")
            message(FATAL_ERROR "Missing generated mission config ${config} in GC1_MISSION_CONFIG_DIR")
        endif()
    endforeach()
    target_include_directories(${CMAKE_PROJECT_NAME} BEFORE PRIVATE "${GC1_MISSION_CONFIG_DIR}")
endif()
option(GC1_ARM_POSE_SAMPLING "Use existing Arm03 JOG to record missing work poses (bench only)" OFF)
if(GC1_ARM_POSE_SAMPLING)
    if(NOT GC1_WITH_SINGLE_ITEM OR GC1_MISSION05 OR GC1_MISSION06 OR GC1_NAV OR COMPETITION_BUILD)
        message(FATAL_ERROR "Pose sampling requires SINGLE_ITEM, with Mission05/Mission06/NAV/competition OFF")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_ARM_POSE_SAMPLING=1)
endif()
if(GC1_MISSION05 AND GC1_MISSION06)
    message(FATAL_ERROR "Mission05 and Mission06 are mutually exclusive owners")
endif()
if((GC1_MISSION05 OR GC1_MISSION06 OR GC1_NAV) AND NOT GC1_WITH_SINGLE_ITEM)
    message(FATAL_ERROR "Mission05/Mission06/NAV require GC1_WITH_SINGLE_ITEM=ON")
endif()
if(GC1_WITH_RUN_QR AND NOT GC1_WITH_SINGLE_ITEM)
    message(FATAL_ERROR "Run-bound QR requires shared single-item capability")
endif()
if(GC1_WITH_RUN_QR)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_WITH_RUN_QR=1)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/mission_task_lock.c)
else()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_WITH_RUN_QR=0)
endif()
set(GC1_DBG04_MODE "OFF" CACHE STRING "DBG-04 mode: OFF | FIXED_BASE | STATION_ALIGN")
set_property(CACHE GC1_DBG04_MODE PROPERTY STRINGS "OFF" "FIXED_BASE" "STATION_ALIGN")
if(NOT GC1_DBG04_MODE MATCHES "^(OFF|FIXED_BASE|STATION_ALIGN)$")
    message(FATAL_ERROR "Invalid GC1_DBG04_MODE")
endif()
if(GC1_WITH_SINGLE_ITEM)
    if(NOT GC1_WITH_TOWER_ARM)
        message(FATAL_ERROR "Single-item core requires GC1_WITH_TOWER_ARM=ON")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_WITH_SINGLE_ITEM=1)
    # factory 的 MissionShared ToolOps 装配引用 mission_shared.h，
    # 因此 SINGLE_ITEM 构建必须同时开启 GC1_WITH_RUN_QR（缺省则 FATAL 拒绝）。
    if(NOT GC1_WITH_RUN_QR)
        message(FATAL_ERROR "GC1_WITH_SINGLE_ITEM requires GC1_WITH_RUN_QR=ON (factory ToolOps seam)")
    endif()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        App/si_job.c App/si_job_config.c App/si_runtime.c App/si_check.c App/si_action_lease.c App/work04_codec.c
        App/si_link.c App/jv_bridge.c App/request_consume.c App/wo_work_permit.c
        App/follow_session.c App/follow_time_map.c App/follow_time_owner.c App/raw_follow.c
        App/raw_follow_pose.c App/jetson_follow_codec.c
        App/si_runtime_factory.c App/mission_fixed_routes.c
        # 二层双闩门全域编入：si_runtime 的 SiRuntime_BindStaticStackGoal 与 si_job/mission06
        # 的提交点消费均引用 StaticGate；门本体无任务/无 IO，未绑定时返回 CONFIG 拒绝（fail-closed）。
        App/static_result_pair.c App/static_stack_gate.c App/jetson_static_target_codec.c App/mission06_static.c)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/arm_feedback_source.c)
    # Mission05 十六相 FSM 与共用件；前置依赖 RUN_QR + SINGLE_ITEM。
    if(GC1_MISSION05)
        if(NOT GC1_WITH_RUN_QR)
            message(FATAL_ERROR "Mission05 requires GC1_WITH_RUN_QR=ON")
        endif()
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_MISSION05=1)
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/mission_shared.c App/mission_start_owner.c)
    else()
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_MISSION05=0)
    endif()
    # Mission06 完整 24 项编排（0~13 相位）；前置依赖 RUN_QR + SINGLE_ITEM。
    # 与 Mission05 共用 mission_shared.c；mission06_plan.c 为计划纯函数模块。
    if(GC1_MISSION06)
        if(NOT GC1_WITH_RUN_QR)
            message(FATAL_ERROR "Mission06 requires GC1_WITH_RUN_QR=ON")
        endif()
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_MISSION06=1)
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE
            App/mission_shared.c App/mission06.c App/mission06_plan.c App/mission_start_owner.c)
    else()
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_MISSION06=0)
    endif()
    # NAV 执行层（NavRoute/NavPose/NavUpload/NavWire）；前置依赖 RUN_QR + SINGLE_ITEM。
    # 未绑定/未初始化时 Tick 惰性返回（fail-closed），不产生运动许可。
    if(GC1_NAV)
        if(NOT GC1_WITH_RUN_QR)
            message(FATAL_ERROR "NAV requires GC1_WITH_RUN_QR=ON")
        endif()
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_NAV=1)
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE
            App/nav_route.c App/nav_trajectory.c App/nav_pose.c App/nav_upload.c App/nav_wire.c
            App/nav_route_owner.c App/nav_pose_source.c App/mission_nav_routes.c)
    else()
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_NAV=0)
    endif()
else()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_WITH_SINGLE_ITEM=0)
    if(NOT GC1_DBG04_MODE STREQUAL "OFF")
        message(FATAL_ERROR "DBG-04 requires GC1_WITH_SINGLE_ITEM=ON")
    endif()
endif()
if(GC1_FIELD_LIGHT)
    if(NOT GC1_WITH_TOWER_ARM)
        message(FATAL_ERROR "GC1_FIELD_LIGHT requires GC1_WITH_TOWER_ARM=ON")
    endif()
    if(GC1_WITH_SINGLE_ITEM OR GC1_MISSION05 OR GC1_MISSION06 OR GC1_NAV OR (GC1_DBG03_MODE AND NOT GC1_DBG03_MODE STREQUAL "OFF"))
        message(FATAL_ERROR "GC1_FIELD_LIGHT is mutually exclusive with SINGLE_ITEM/Mission05/Mission06/NAV/DBG03")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_FIELD_LIGHT=1)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        App/arm_feedback_source.c
        App/field_link.c
        App/field_nav.c
        App/field_mission.c)
    message("Field-Light main chain: ENABLED (A_FIELD_LIGHT dual-track)")
else()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_FIELD_LIGHT=0)
endif()
if(GC1_DBG04_MODE STREQUAL "FIXED_BASE")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_DBG04_MODE=1)
elseif(GC1_DBG04_MODE STREQUAL "STATION_ALIGN")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_DBG04_MODE=2)
else()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_DBG04_MODE=0)
endif()
# GC1_DBG03_MODE 塔吊启动模式：
#   OFF（默认）   = 生产/比赛构建，不编译 DBG-03 独立模式路径。
#   DIAG          = 诊断模式：只读查询与单轴点动；触屏启动按钮不可用。需 GC1_WITH_TOWER_ARM=ON。
#   STARTUP       = 启动展开：受理触屏启动请求；展开后保持就绪，不自动发车。需 GC1_WITH_TOWER_ARM=ON。
set(GC1_DBG03_MODE "OFF" CACHE STRING "DBG-03 tower startup mode: OFF (default) | DIAG | STARTUP")
set_property(CACHE GC1_DBG03_MODE PROPERTY STRINGS "OFF" "DIAG" "STARTUP")
# 伸缩寻底标定专用开关：仅放开 arm.c DIAG 默认配置里的 axis[TELE].valid
# （相对点动域 ±300000p，步幅仍由 jog[TELE].max_abs_delta=1280 限制）。
# 仅限 DIAG 模式独立标定镜像；与 SINGLE_ITEM/STARTUP 互斥。
option(GC1_TELE_CALIB "Calibration-only build: enable arm03 DIAG tele JOG (R4 gate bypass)" OFF)
if(GC1_TELE_CALIB)
    if(NOT GC1_DBG03_MODE STREQUAL "DIAG")
        message(FATAL_ERROR "GC1_TELE_CALIB requires GC1_DBG03_MODE=DIAG (calibration image only)")
    endif()
    if(GC1_WITH_SINGLE_ITEM)
        message(FATAL_ERROR "GC1_TELE_CALIB must not combine with GC1_WITH_SINGLE_ITEM")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_TELE_CALIB=1)
endif()
if(NOT GC1_DBG03_MODE MATCHES "^(OFF|DIAG|STARTUP)$")
    message(FATAL_ERROR "Invalid GC1_DBG03_MODE")
endif()
if(GC1_WITH_SINGLE_ITEM AND NOT GC1_DBG03_MODE STREQUAL "OFF")
    message(FATAL_ERROR "Single-item core and independent DBG-03 modes are mutually exclusive")
endif()
if(NOT GC1_DBG04_MODE STREQUAL "OFF" AND (COMPETITION_BUILD OR GC1_S1E_BENCH_CANDIDATE))
    message(FATAL_ERROR "DBG-04 debug mode conflicts with competition/bench-profile builds")
endif()

# M06 RAW 腿由转盘相位机执行的生产策略门，独立于 SINGLE_ITEM，可单独开关；台架调参仍走 DBG04。
option(GC1_TT_LEG "M06 RAW leg executed by the turntable phase machine (production wiring)" OFF)
option(GC1_TT_FIELD_QUALIFIED "TT field qualification recorded for this competition configuration" OFF)
if(GC1_TT_LEG)
    if(NOT GC1_MISSION06)
        message(FATAL_ERROR "GC1_TT_LEG requires GC1_MISSION06=ON")
    endif()
    if(NOT GC1_DBG04_MODE STREQUAL "OFF")
        message(FATAL_ERROR "GC1_TT_LEG must not combine with DBG-04 (bench combos unchanged)")
    endif()
    if(COMPETITION_BUILD AND (NOT GC1_TT_FIELD_QUALIFIED OR NOT GC1_MISSION_CONFIG_DIR))
        message(FATAL_ERROR "GC1_TT_LEG competition build requires field qualification and generated mission config")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_TT_LEG=1)
else()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_TT_LEG=0)
endif()

# 映射模式字符串到数值（编译期 switch）
if(GC1_DBG03_MODE STREQUAL "DIAG")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_DBG03_MODE=1)
    message("DBG-03: DIAG mode (diagnostics + single-axis jog only)")
    if(NOT GC1_WITH_TOWER_ARM)
        message(FATAL_ERROR "DBG-03 DIAG requires GC1_WITH_TOWER_ARM=ON")
    endif()
elseif(GC1_DBG03_MODE STREQUAL "STARTUP")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_DBG03_MODE=2)
    message("DBG-03: STARTUP mode (tower unfold + ready state)")
    if(NOT GC1_WITH_TOWER_ARM)
        message(FATAL_ERROR "DBG-03 STARTUP requires GC1_WITH_TOWER_ARM=ON")
    endif()
else()
    # OFF or default
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_DBG03_MODE=0)
    message("DBG-03: disabled (production default)")
endif()

# 冲突检查与共享源码装配
if(GC1_DBG03_MODE STREQUAL "DIAG" OR GC1_DBG03_MODE STREQUAL "STARTUP" OR GC1_WITH_SINGLE_ITEM)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/arm03_start_gate.c App/arm03_position_math.c)
endif()

if((GC1_DBG03_MODE STREQUAL "DIAG" OR GC1_DBG03_MODE STREQUAL "STARTUP") AND GC1_S1E_BENCH_CANDIDATE)
    message(FATAL_ERROR "DBG-03 (DIAG/STARTUP) is mutually exclusive with GC1_S1E_BENCH_CANDIDATE (bench profile candidate)")
endif()
if((GC1_DBG03_MODE STREQUAL "DIAG" OR GC1_DBG03_MODE STREQUAL "STARTUP") AND COMPETITION_BUILD)
    message(FATAL_ERROR "DBG-03 modes (DIAG/STARTUP) are not compatible with COMPETITION_BUILD")
endif()

# Remove wrong libob.a library dependency when using cpp files
option(GC1_CONTROL_EPOCH_FLASH "Allocate DBG-03 boot identity from provisioned sector 7" OFF)
if(GC1_CONTROL_EPOCH_FLASH)
    if(NOT (GC1_DBG03_MODE STREQUAL "DIAG" OR GC1_DBG03_MODE STREQUAL "STARTUP" OR GC1_WITH_SINGLE_ITEM))
        message(FATAL_ERROR "Control epoch allocation requires DBG-03 DIAG or STARTUP")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GC1_CONTROL_EPOCH_FLASH=1)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/control_epoch.c App/control_epoch_flash.c)
endif()

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# 浮点 printf（newlib-nano 默认无 %f）：仅台架（DBG04）构建链接 -u _printf_float，
# 正式镜像日志已定点化、无浮点格式串，不强制拉入浮点格式化库以节省 Flash。
if(GC1_DBG04_MODE STREQUAL "FIXED_BASE" OR GC1_DBG04_MODE STREQUAL "STATION_ALIGN")
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)
endif()

# 构建后自动由 ELF 生成同名 .bin，避免增量构建后 ELF 与 BIN 不一致。
get_filename_component(_gc1_tc_dir "${CMAKE_C_COMPILER}" DIRECTORY)
find_program(_GC1_OBJCOPY NAMES ${CMAKE_OBJCOPY} arm-none-eabi-objcopy HINTS "${_gc1_tc_dir}")
if(_GC1_OBJCOPY)
    add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND "${_GC1_OBJCOPY}" -O binary
            "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>"
            "$<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.bin"
        COMMENT "Generating ${CMAKE_PROJECT_NAME}.bin"
    )
endif()
