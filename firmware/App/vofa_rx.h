#ifndef APP_VOFA_RX_H
#define APP_VOFA_RX_H
#include <stdint.h>

#define VOFA_RX_LINE_MAX 24u
#define VOFA_RX_QUEUE_CAP 8u
typedef struct {
    char partial[VOFA_RX_LINE_MAX];
    char lines[VOFA_RX_QUEUE_CAP][VOFA_RX_LINE_MAX];
    uint8_t length, discarding;
    volatile uint8_t read_index, write_index;
    volatile uint32_t overflow_lines, queue_drops, invalid_lines, uart_errors;
} VofaRx_t;

void VofaRx_Init(VofaRx_t *rx);
void VofaRx_PushByte(VofaRx_t *rx, uint8_t byte);
void VofaRx_OnError(VofaRx_t *rx);
/* 单 ISR 生产、单任务消费。固件消费/读取统计时须用极短 IRQ 临界区。 */
int VofaRx_Pop(VofaRx_t *rx, char *out, uint16_t capacity);
/* 带值命令只接受完整合法词法，禁止把粘在尾部的下一条命令当作数值尾缀忽略。 */
int VofaRx_ValidateCommand(const char *line);
#endif
