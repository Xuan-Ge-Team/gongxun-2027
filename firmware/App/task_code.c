/**
 * @file task_code.c
 * @brief 任务码纯解析实现（无 HAL/dbg 依赖，主机可编译单测）
 *
 * 校验顺序：
 *   1. 长度 == 15，分隔符 s[3]/s[7]/s[11] == '+'，其余 12 字符为 ASCII 数字
 *   2. 数位范围：颜色 ∈ 1-6，位置 ∈ 1-3
 *   3. 组内颜色互异（同批三种不同颜色）
 *   4. 位置组为 {1,2,3} 排列，且两批颜色集合相同（6 色取 3，两批各自搬运）
 */
#include "task_code.h"

#define TC_LEN 15u

/* 位置组是否为 {1,2,3} 的排列 */
static int tc_pos_is_perm(const uint8_t p[3])
{
    uint8_t mask = 0u;
    for (int i = 0; i < 3; i++) {
        mask |= (uint8_t)(1u << p[i]);
    }
    /* 位 1..3 全置位 => mask == 0b1110 */
    return (mask == 0x0Eu) ? 1 : 0;
}

/* 两批颜色集合是否相同（各自内部已保证互异，只需互相包含） */
static int tc_color_same_set(const uint8_t a[3], const uint8_t b[3])
{
    for (int i = 0; i < 3; i++) {
        int found = 0;
        for (int j = 0; j < 3; j++) {
            if (a[i] == b[j]) { found = 1; break; }
        }
        if (!found) { return 0; }
    }
    return 1;
}

TaskCodeStatus_t TaskCode_Parse(const char *s, uint16_t len, TaskCode_t *out)
{
    TaskCode_t tc;

    if (s == 0 || out == 0) {
        return TASK_CODE_ERR_FORMAT;
    }

    /* --- 1. 格式：长度 / 分隔符 / ASCII 数字（无前后缀，超长同拒） --- */
    if (len != TC_LEN) {
        return TASK_CODE_ERR_FORMAT;
    }
    if (s[3] != '+' || s[7] != '+' || s[11] != '+') {
        return TASK_CODE_ERR_FORMAT;
    }
    for (uint16_t i = 0; i < TC_LEN; i++) {
        if (i == 3u || i == 7u || i == 11u) { continue; }
        if (s[i] < '0' || s[i] > '9') {
            return TASK_CODE_ERR_FORMAT;
        }
    }

    /* --- 提取四组数字：g[0..3]，color[b]=g[2b]，pos[b]=g[2b+1] --- */
    for (int g = 0; g < 4; g++) {
        const char *p = s + (g * 4);
        uint8_t d0 = (uint8_t)(p[0] - '0');
        uint8_t d1 = (uint8_t)(p[1] - '0');
        uint8_t d2 = (uint8_t)(p[2] - '0');
        int b = g / 2;          /* 批次 0/1 */
        uint8_t *dst = (g % 2 == 0) ? tc.color[b] : tc.pos[b];
        dst[0] = d0; dst[1] = d1; dst[2] = d2;
    }

    /* --- 2. 数位范围：颜色 1-6，位置 1-3 --- */
    for (int b = 0; b < 2; b++) {
        for (int i = 0; i < 3; i++) {
            if (tc.color[b][i] < 1u || tc.color[b][i] > 6u) {
                return TASK_CODE_ERR_RANGE;
            }
            if (tc.pos[b][i] < 1u || tc.pos[b][i] > 3u) {
                return TASK_CODE_ERR_RANGE;
            }
        }
    }

    /* --- 3. 组内颜色互异（赛题明文「三种不同颜色」→ 拒收） --- */
    for (int b = 0; b < 2; b++) {
        const uint8_t *c = tc.color[b];
        if (c[0] == c[1] || c[0] == c[2] || c[1] == c[2]) {
            return TASK_CODE_ERR_COLOR_DUP;
        }
    }

    /* --- 4. 位置排列 / 两批颜色集合（解析期直接拒收） --- */
    if (!tc_pos_is_perm(tc.pos[0]) || !tc_pos_is_perm(tc.pos[1])) {
        return TASK_CODE_ERR_POS_PERM;
    }
    if (!tc_color_same_set(tc.color[0], tc.color[1])) {
        return TASK_CODE_ERR_BATCH_SET;
    }

    /* --- 硬校验全过：写出参（warn_mask 恒 0；线格式保留该字段不破坏编解码） --- */
    for (uint16_t i = 0; i < TC_LEN; i++) {
        tc.raw[i] = s[i];
    }
    tc.raw[TC_LEN] = '\0';
    tc.warn_mask = 0u;
    tc.status = TASK_CODE_OK;
    *out = tc;
    return tc.status;
}
