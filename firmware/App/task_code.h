/**
 * @file task_code.h
 * @brief 任务码纯解析模块（HAL-free，可主机单测）
 *
 * 任务码 = 四组三位数，组间以 '+' 连接，共 15 字符 "ddd+ddd+ddd+ddd"。
 *   组1/组3 = 第一/二批物料的颜色兼搬运顺序（红1 黄2 蓝3 绿4 黑5 浅蓝6）
 *   组2/组4 = 第一/二批物料的靶位号（1-3 号圆环）
 *
 * 校验规则（不满足即拒收）：
 *   格式（长度/分隔符/ASCII 数字）、数位范围（色 1-6、位 1-3）、
 *   组内颜色互异、位置组为 {1,2,3} 排列、两批颜色集合相同。
 */
#ifndef APP_TASK_CODE_H
#define APP_TASK_CODE_H

#include <stdint.h>

typedef enum {
    TASK_CODE_OK = 0,          /* 完全合法 */
    TASK_CODE_WARN,            /* 保留枚举位（解析期不产生 WARN；下游容忍面不变） */
    TASK_CODE_ERR_FORMAT,      /* 长度/分隔符/非 ASCII 数字 */
    TASK_CODE_ERR_RANGE,       /* 颜色 ∉ 1-6 或 位置 ∉ 1-3 */
    TASK_CODE_ERR_COLOR_DUP,   /* 同批内颜色重复（违反「三种不同颜色」） */
    TASK_CODE_ERR_POS_PERM,    /* 某位置组非 {1,2,3} 排列 */
    TASK_CODE_ERR_BATCH_SET,   /* 两批颜色集合不同 */
} TaskCodeStatus_t;

/* 保留的告警位定义（枚举值/线格式保留，warn_mask 恒 0） */
#define TASK_CODE_WARN_POS_NOT_PERM    0x01u  /* 保留位（已由 TASK_CODE_ERR_POS_PERM 拒收） */
#define TASK_CODE_WARN_BATCH_NOT_PERM  0x02u  /* 保留位（已由 TASK_CODE_ERR_BATCH_SET 拒收） */

typedef struct {
    char             raw[16];     /* 原始 15 字符 + NUL */
    uint8_t          color[2][3]; /* [批次][序] 颜色编号 1-6 */
    uint8_t          pos[2][3];   /* [批次][序] 靶位号 1-3 */
    uint8_t          warn_mask;   /* TASK_CODE_WARN_* 位或 */
    TaskCodeStatus_t status;      /* OK 或 WARN（硬失败不写出参） */
} TaskCode_t;

/**
 * @brief 解析并校验一行任务码
 * @param s   输入缓冲（不要求 NUL 结尾，按 len 截取）
 * @param len 输入长度（成帧后的净长度，不含 \r\n）
 * @param out 硬校验通过（OK/WARN）时写入解析结果；硬失败不写
 * @return 校验状态；OK/WARN 表示可锁存使用
 */
TaskCodeStatus_t TaskCode_Parse(const char *s, uint16_t len, TaskCode_t *out);

#endif /* APP_TASK_CODE_H */
