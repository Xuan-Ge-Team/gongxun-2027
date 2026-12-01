/* incoming槽的有界装配；不持有active，不启动Motion，不授予lease。 */
#ifndef NAV_UPLOAD_H
#define NAV_UPLOAD_H
#include "nav_wire.h"
#include "nav_route_types.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef enum { NAV_UPLOAD_EMPTY=0,NAV_UPLOAD_WAIT_BEGIN,NAV_UPLOAD_RECEIVING,
    NAV_UPLOAD_COMPLETE,NAV_UPLOAD_FAILED,NAV_UPLOAD_RETIRED } NavUploadState_t;
typedef struct {
    NavUploadState_t state;
    Nav08Error_t error;
    JetNavRequest_t request;
    JetNavBegin_t begin;
    uint32_t upload_deadline_ms;
    uint64_t received_mask;
    uint64_t seg_dup1, seg_dup2; /* 每段重传两级位图：bit1=已重传1次，bit2=已重传2次 */
    uint8_t begin_dup, commit_dup; /* BEGIN/COMMIT 原文重传计数 */
    uint8_t begin_raw[64], segments[64][64];
} NavUpload_t;
/* 首次ctx清零；只接受本机已停稳且身份/任务已核的ROUTE_REQUEST。
 * active仍由NavRoute持有。不能用远端BEGIN创建本机请求。
 * 同key原文和upload_deadline必须一致；重开不清位图或延时。
 * 重传仅原文每帧最多2次，第3次重复=协议错整笔失败；期限永不重置。
 * 跨run/代次的退休水位、单调分配由NavRoute保存，不在此重置后猜测。 */
bool NavUpload_Open(NavUpload_t *ctx,const JetNavRequest_t *request,
    uint32_t upload_deadline_ms,uint32_t now_ms);
Nav08Error_t NavUpload_Offer(NavUpload_t *ctx,uint8_t type,
    const uint8_t *payload,uint16_t length,uint32_t now_ms);
void NavUpload_Poll(NavUpload_t *ctx,uint32_t now_ms);
void NavUpload_Retire(NavUpload_t *ctx);
/* 复制格式/CRC齐备的候选；调用者仍必须核最终goal、几何/profile、预算、实时身份。
 * COMPLETE与Nav08 READY有意分开；无可用许可、无Start副作用。 */
bool NavUpload_CopyCandidate(NavUpload_t *ctx,uint32_t now_ms,Nav08Route_t *out);
#ifdef __cplusplus
}
#endif
#endif
