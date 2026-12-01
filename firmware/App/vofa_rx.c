#include "vofa_rx.h"
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#ifndef GC1_DBG03_MODE
#define GC1_DBG03_MODE 0    /* 未定义时按 0：不识别 aj=/at= 命令 */
#endif

void VofaRx_Init(VofaRx_t *rx)
{
    if (rx != NULL) { memset(rx, 0, sizeof(*rx)); }
}

void VofaRx_PushByte(VofaRx_t *rx, uint8_t byte)
{
    if (rx == NULL) { return; }
    if (byte == '\r' || byte == '\n') {
        if (!rx->discarding && rx->length != 0u) {
            if ((uint8_t)(rx->write_index - rx->read_index) >= VOFA_RX_QUEUE_CAP) {
                ++rx->queue_drops;
            } else {
                rx->partial[rx->length] = '\0';
                memcpy(rx->lines[rx->write_index % VOFA_RX_QUEUE_CAP], rx->partial,
                       (size_t)rx->length + 1u);
                ++rx->write_index;
            }
        }
        rx->length = 0u; rx->discarding = 0u;
        return;
    }
    if (rx->discarding) { return; }
    if (byte < 32u || byte > 126u) {
        ++rx->invalid_lines; rx->discarding = 1u; rx->length = 0u;
    } else if (rx->length >= VOFA_RX_LINE_MAX - 1u) {
        ++rx->overflow_lines; rx->discarding = 1u; rx->length = 0u;
    } else {
        rx->partial[rx->length++] = (char)byte;
    }
}

void VofaRx_OnError(VofaRx_t *rx)
{
    if (rx == NULL) { return; }
    ++rx->uart_errors;
    rx->length = 0u; rx->discarding = 1u; /* 损坏行直到下一换行才重新同步，不解释其后缀。 */
}

int VofaRx_Pop(VofaRx_t *rx, char *out, uint16_t capacity)
{
    if (rx == NULL || out == NULL || capacity < VOFA_RX_LINE_MAX ||
        rx->read_index == rx->write_index) { return 0; }
    memcpy(out, rx->lines[rx->read_index % VOFA_RX_QUEUE_CAP], VOFA_RX_LINE_MAX);
    ++rx->read_index;
    return 1;
}

static int end_of_value(const char *end)
{
    while (*end == ' ') { ++end; }
    return *end == '\0';
}

int VofaRx_ValidateCommand(const char *line)
{
    if (line == NULL || *line == '\0') { return 0; }
    if (strcmp(line, "?") == 0 || strcmp(line, "pl") == 0 || strcmp(line, "a") == 0 ||
        strcmp(line, "x") == 0 || strcmp(line, "z") == 0) { return 1; }
    const char *sep = strchr(line, '=');
    if (sep == NULL) { sep = strchr(line, ' '); }
    if (sep == NULL || sep == line) { return 0; }
    const size_t length = (size_t)(sep - line);
    static const char *const scalar_names[] = {
        "s", "t", "l", "k", "kt", "kl", "kc", "kw", "kd", "sm", "sv", "sd", "sj", "cx",
        "m", "av", "al", "acc", "g", "e", "d", "q", "h", "o", "n", "wd", "wj", "w", "y", "r", "z"
    };
    int known = 0;
    for (unsigned i = 0u; i < sizeof(scalar_names) / sizeof(scalar_names[0]); ++i) {
        if (strlen(scalar_names[i]) == length && memcmp(line, scalar_names[i], length) == 0) {
            known = 1; break;
        }
    }
    char *end = NULL;
#if defined(GC1_NAV) && GC1_NAV
    if(length==2u && line[0]=='n' && line[1]=='a') {
        long id=strtol(sep+1,&end,10);
        return end!=sep+1 && end_of_value(end) && id>0 && id<=65535;
    }
#endif
#if defined(GC1_WITH_SINGLE_ITEM) && GC1_WITH_SINGLE_ITEM
    if (length==2u && line[0]=='a' && line[1]=='f') {
        (void)strtol(sep+1,&end,10);
        return end!=sep+1 && end_of_value(end); /* 整数turns；不把1.0/NaN当标定 */
    }
#endif
#if defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT
    if (length == 2u && line[0] == 'f' && line[1] == 'm' && *sep == '=') {
        return sep[1] != '\0';
    }
#endif
#if (defined(GC1_DBG04_MODE) && (GC1_DBG04_MODE == 1)) || (defined(GC1_FIELD_LIGHT) && GC1_FIELD_LIGHT)
    /* 台架直发单件 sq=1/sq=0：须在行级校验名字表中放行，才能到达 vofa_console 的 sq 解析器。 */
    if (length==2u && line[0]=='s' && line[1]=='q') {
        const char *v = sep + 1;
        /* sq=t<cdeg> θ 微调 / sq=p<cdeg> 回车放料角偏移 / sq=x<pulse> 回转外伸位
         * / sq=e<0|1> #5 使能失能 / sq=l<pulse> 单轴升降绝对定位
         * / sq=d<pulse> 工作区放置深度 / sq=g<us> 车/槽取料夹爪开度
         * / sq=A<lat>,<fwd> 整车对环底盘增益（两浮点逗号分隔）
         * / sq=E<pulse> 底盘对环观察外伸位 / sq=M<fwd>,<lat> 单轴定距标定
         * / sq=H<pulse> 回槽放料半径小步验证（只设下轮，不立即动作）
         * / sq=T<pulse> 回转准备升降高度覆盖（默认=顶2400）
         * / sq=b/P/Q<pulse> B转盘观察/预降/抓取高度、sq=W<px> 夹持窗
         * / sq=G<us> 闭爪力度（2300..2500，默认2420）
         * / sq=N<1..3> 目标环（底盘对环对准该环心，塔吊固定；三色码垛槽N→环N） */
        if (*v == 't' || *v == 'p' || *v == 'x' || *v == 'e' || *v == 'l' || *v == 'd' || *v == 'g' || *v == 'o' || *v == 'c' || *v == 'z' || *v == 'R' || *v == 'E' || *v == 'H' || *v == 'T' || *v == 'O' || *v == 'S' || *v == 'b' || *v == 'P' || *v == 'Q' || *v == 'W' || *v == 'G' || *v == 'N' || *v == 'U' || *v == 'F' || *v == 'C' || *v == 'L' || *v == 'V' || *v == 'I') { v++; }
        else if ((*v == 'r' || *v == 'v' || *v == 'w' || *v == 'J' || *v == 'Z' || *v == 'D') && v[1] == '\0') { return 1; }
        else if (*v == 'B') {
            /* sq=B[色序]：缺省红；单色1/2/4，多色sq=B214整批连续闭环
             * （放完一色固件内部立即衔接下一色）。逐字符校验，最多3色。 */
            if (v[1] == '\0') { return 1; }
            uint8_t b_n = 0u;
            for (const char *p = v + 1; *p != '\0'; p++) {
                if ((*p != '1' && *p != '2' && *p != '4') || b_n >= 3u) { return 0; }
                b_n++;
            }
            return b_n > 0u;
        }
        else if (*v == 'A' || *v == 'M' || *v == 'K' || *v == 'Y') {
            /* 与 aj=/p,v,j 同款 <float>,<float> 校验；不把 NaN/缺第二参放行。 */
            const char *first = v + 1;
            const float value = strtof(first, &end);
            if (end == first || !isfinite(value) || *end != ',') { return 0; }
            const char *second = end + 1;
            const float gain = strtof(second, &end);
            if (!isfinite(gain)) { return 0; }
            return end != second && end_of_value(end);
        }
        (void)strtol(v,&end,10);
        return end!=v && end_of_value(end);
    }
#endif
    /* 白名单两字段命令 aj=<axis>,<delta> / at=<idx>,<target>：与 p/v/j 同款
     * <int>,<float> 形态，须在行级校验放行才能到达 vofa_console 解析器。 */
#if GC1_DBG03_MODE != 0 || (defined(GC1_ARM_POSE_SAMPLING) && GC1_ARM_POSE_SAMPLING)
    if (length == 2u && line[0] == 'a' && (line[1] == 'j' || line[1] == 't')) {
#elif defined(GC1_DBG04_MODE) && GC1_DBG04_MODE == 1
    /* 单件放置采样只需 aj=，实际可动轴和状态由 Arm03_Submit 限定。 */
    if (length == 2u && line[0] == 'a' && line[1] == 'j') {
#else
    if (0) {
#endif
        (void)strtol(sep + 1, &end, 10);
        if (end == sep + 1 || *end != ',') { return 0; }
        const char *second = end + 1;
        const float value = strtof(second, &end);
        if (!isfinite(value)) { return 0; }
        return end != second && end_of_value(end);
    }
    if (length == 1u && (line[0] == 'p' || line[0] == 'v' || line[0] == 'j')) {
        (void)strtol(sep + 1, &end, 10);
        if (end == sep + 1 || *end != ',') { return 0; }
        const char *second = end + 1;
        const float value = strtof(second, &end);
        if (!isfinite(value)) { return 0; }
        return end != second && end_of_value(end);
    }
    if (!known) { return 0; }
    const float value = strtof(sep + 1, &end);
    return end != sep + 1 && isfinite(value) && end_of_value(end);
}
