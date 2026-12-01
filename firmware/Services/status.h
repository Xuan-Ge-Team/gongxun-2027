#ifndef SERVICES_STATUS_H
#define SERVICES_STATUS_H

/* 统一错误码：0 成功，非零错误；按模块分区间，新增模块往里加段，不冲突 */
typedef enum
{
    STATUS_OK = 0,                 /* 成功 */

    /* 通用错误段 0x01xx */
    STATUS_ERR_BUSY = 0x0101,      /* 资源忙，稍后重试 */
    STATUS_ERR_TIMEOUT = 0x0102,   /* 超时 */
    STATUS_ERR_INVALID_PARAM = 0x0103, /* 参数非法 */
    STATUS_ERR_NOT_READY = 0x0104, /* 前置条件未满足 */
    STATUS_ERR_UNSUPPORTED = 0x0105,   /* 不支持的操作 */

    /* 串口/链路段 0x02xx（预留） */
    /* 电机总线段 0x03xx（预留） */
} Status_t;

#endif /* SERVICES_STATUS_H */