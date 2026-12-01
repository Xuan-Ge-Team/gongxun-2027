#ifndef ARM03_CONTROL_READY_H
#define ARM03_CONTROL_READY_H
#include "arm.h"
/* Cache-only adapter. SCREEN: current HB session; PA5/BENCH: local session 1
 * AND current bridge HB. SCREEN session 0 is idle readiness display only;
 * Arm03_Submit rejects a real request with session 0 before it reaches here. */
bool Arm03Control_ReadReady(Arm03Source_t source, uint16_t session);
#endif
