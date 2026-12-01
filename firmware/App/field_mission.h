/**
 * @file field_mission.h
 * @brief A_FIELD_LIGHT 表驱动极简赛题剧本与现场调试控制器
 *
 * 特点：
 *   - 全流程步骤清晰平坦，全非阻塞 Tick 执行；
 *   - 现场改题只改 field_params.h 或步骤表，不碰底层驱动；
 *   - 支持 fm= 串口命令：分段起跑、免断电复位、注入测试码、实时切换避障/码垛/批数。
 */
#ifndef APP_FIELD_MISSION_H
#define APP_FIELD_MISSION_H

#include <stdint.h>
#include <stdbool.h>
#include "task_code.h"

typedef enum {
    FM_WAIT = 0,
    FM_RUNNING,
    FM_DONE,
    FM_FAULT,
} FieldMissionRunState_t;

void FieldMission_Init(void);
void FieldMission_Tick(uint32_t now_ms);

/* 软复位回 WAIT（中止当前运动/机械臂，无需断电重启） */
void FieldMission_Reset(void);

/* 启动完整赛题或从指定步骤起跑（side: 1=北, 2=南；start_step: 0..StepCount-1） */
bool FieldMission_StartAt(uint8_t side, uint8_t start_step);

/* 供 JetsonLinkTask 查询任务码与运行状态（合并进 0x01 MCU_STATUS 发出） */
bool FieldMission_GetTaskCode(TaskCode_t *out);
void FieldMission_GetUiFlags(bool *ready, bool *running, bool *unfolded, bool *fault);
void FieldMission_GetRunInfo(uint8_t *run_state, uint8_t *step_idx, bool *ready_for_start);

/* VOFA+ 控制台 fm= 命令处理入口（返回 true=已消费） */
bool FieldMission_HandleVofaCmd(const char *cmd);

#endif /* APP_FIELD_MISSION_H */
