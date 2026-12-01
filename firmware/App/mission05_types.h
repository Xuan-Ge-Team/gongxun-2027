#ifndef DBG05_DESIGN_TYPES_H
#define DBG05_DESIGN_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#ifndef DBG05_KEY_T_DEFINED
#define DBG05_KEY_T_DEFINED
#ifndef GUARD_Dbg05Target_t
#define GUARD_Dbg05Target_t
#ifndef GUARD_Dbg05TransferSnapshot_t
#define GUARD_Dbg05TransferSnapshot_t
typedef struct {
    uint32_t epoch;
    uint32_t operation_id;
} Dbg05Key_t;
#endif /* DBG05_KEY_T_DEFINED */

#ifndef DBG05COMMAND_T_DEFINED
#define DBG05COMMAND_T_DEFINED
typedef struct {
    uint64_t controller_epoch;
    Dbg05Key_t run;
    uint32_t command_id;
    uint16_t config_version;
    uint16_t machine_id;
} Dbg05Command_t;
#endif /* DBG05COMMAND_T_DEFINED */

#ifndef DBG05RECEIPT_T_DEFINED
#define DBG05RECEIPT_T_DEFINED
typedef enum {
    DBG05_NONE = 0, DBG05_QUEUED = 1, DBG05_RUNNING = 2,
    DBG05_DONE = 3, DBG05_BUSY = 4, DBG05_REJECTED = 5,
    DBG05_FAILED = 6
} Dbg05Receipt_t;
#endif /* DBG05RECEIPT_T_DEFINED */

#ifndef DBG05ERROR_T_DEFINED
#define DBG05ERROR_T_DEFINED
typedef enum {
    DBG05_E_NONE = 0, DBG05_E_ARGUMENT = 1, DBG05_E_MODE = 2,
    DBG05_E_BUSY = 3, DBG05_E_CONFLICT = 4, DBG05_E_CONFIG = 5,
    DBG05_E_SESSION = 6, DBG05_E_TASK_CODE = 7, DBG05_E_MOTION = 8,
    DBG05_E_TOOL = 9, DBG05_E_EVIDENCE = 10, DBG05_E_TIMEOUT = 11,
    DBG05_E_CANCELED = 12, DBG05_E_CONTEXT = 13, DBG05_E_RANGE = 14
} Dbg05Error_t;
#endif /* DBG05ERROR_T_DEFINED */

#ifndef DBG05TRANSFERKIND_T_DEFINED
#define DBG05TRANSFERKIND_T_DEFINED
typedef enum {
    DBG05_TRANSFER_NONE = 0,
    DBG05_TRANSFER_TO_STATION = 1,
    DBG05_TRANSFER_RETURN_IN = 2
} Dbg05TransferKind_t;
#endif /* DBG05TRANSFERKIND_T_DEFINED */

typedef struct {
    uint8_t batch_index;       /* 0..1; Mission05 selects 0. */
    uint8_t item_index;        /* 0..2; Mission05 selects 0. */
    uint8_t material_class;    /* 1..6 from this run's decoded task code. */
    uint8_t vehicle_slot;      /* 1..3; first item -> slot 1. */
    uint8_t field_slot;        /* 1..3 from task-code pos, never from color. */
} Dbg05Target_t;
#endif /* GUARD_Dbg05Target_t */

#ifndef GUARD_Dbg05TransferPlan_t
#define GUARD_Dbg05TransferPlan_t
typedef struct {
    Dbg05Command_t command;
    Dbg05TransferKind_t kind;
    uint16_t route_id;
    uint16_t tool_profile_id;
    uint32_t deadline_ms;      /* MCU local absolute deadline, wrap-safe. */
} Dbg05TransferPlan_t;
#endif /* GUARD_Dbg05TransferPlan_t */

typedef struct {
    Dbg05Command_t command;
    Dbg05TransferKind_t kind;
    uint32_t motion_command_id;
    uint32_t tool_command_id;
    Dbg05Receipt_t motion_receipt;
    Dbg05Receipt_t tool_receipt;
    bool top_valid;
    bool route_done;
    bool tool_ready;
    bool stop_pending;
    bool tool_hold_pending;
} Dbg05TransferSnapshot_t;
#endif /* GUARD_Dbg05TransferSnapshot_t */

#endif
