#ifndef DBG08_TYPES_H
#define DBG08_TYPES_H
#include <stdbool.h>
#include <stdint.h>
#include "mission05_types.h"
enum { NAV08_MAX_SEGMENTS=64, NAV08_MAX_CACHE=8, NAV08_POSE_HISTORY=64,
       NAV08_GRID_SIDE=96, NAV08_MAX_SEARCH_STATES=40000,
       NAV08_MAX_EXPANSIONS=160000, NAV08_EXPANSIONS_PER_STEP=128,
       NAV08_RX_SLOTS=8, NAV08_PAYLOAD_BYTES=64,
       NAV08_MAX_FIXED_RECTS=16, NAV08_MAX_ENVELOPE_RECTS=16 };

typedef enum {
    NAV08_SCAN_TO_QR_RAW=0, NAV08_RAW_TO_ROUGH=1, NAV08_ROUGH_TO_TEMP=2,
    NAV08_TEMP_TO_RAW=3, NAV08_TEMP_TO_HOME=4, NAV08_QR_RESCAN_OUT=5,
    NAV08_QR_RESCAN_REJOIN=6, NAV08_LOCAL_REJOIN=7,
    NAV08_BOOT_EXIT_ROUTE=0x80, NAV08_BOOT_ROTATE_ROUTE=0x81
} Nav08RouteKind_t;
typedef enum { NAV08_CACHE_PREPARE=1, NAV08_ROUTE_REQUEST=2,
    NAV08_CANCEL_REQUEST=3, NAV08_BOOT_PERMIT=4 } Nav08Operation_t;
typedef enum { NAV08_LEASE_INVALID=0, NAV08_LEASE_VALID=1,
    NAV08_LEASE_BLOCKED=2 } Nav08LeaseStatus_t;
typedef enum { NAV08_PLANNER_WAIT=0, NAV08_PLANNER_READY=1,
    NAV08_PLANNER_FAILED=2, NAV08_PLANNER_CANCEL_ACK=3,
    NAV08_PLANNER_STATIC_READY=4 } Nav08PlannerStatus_t;

typedef struct { int32_t min_x_cmm, min_y_cmm, max_x_cmm, max_y_cmm; } Nav08Rect_t;
typedef struct {
    uint64_t controller_epoch;
    Dbg05Key_t run;
    uint32_t route_generation, request_id;
} Nav08Key_t;
typedef enum {
    NAV08_IDLE=0, NAV08_REQUESTING=1, NAV08_RECEIVING=2, NAV08_READY=3,
    NAV08_RUNNING=4, NAV08_SETTLING=5, NAV08_ARRIVED=6,
    NAV08_STOPPING=7, NAV08_FAULT_HOLD=8
} Nav08Phase_t;
typedef enum {
    NAV08_OK=0, NAV08_ARGUMENT=1, NAV08_CONFIG=2, NAV08_IDENTITY=3,
    NAV08_STALE=4, NAV08_POSE=5, NAV08_COVERAGE=6, NAV08_NO_PATH=7,
    NAV08_CAPACITY=8, NAV08_BUDGET=9, NAV08_GEOMETRY=10,
    NAV08_PROTOCOL=11, NAV08_CONFLICT=12, NAV08_EXECUTION=13,
    NAV08_STOP_FAILED=14, NAV08_CANCELLED=15, NAV08_LINK=16
} Nav08Error_t;
typedef enum {
    NAV08_AXIS_X=1, NAV08_AXIS_Y=2, NAV08_BOOT_EXIT=3,
    NAV08_HOME_ENTRY=4, NAV08_BOOT_SCAN_ROTATE=5, NAV08_STATION_TURN=6,
    NAV08_CONTINUOUS_LINE=7, NAV08_CONTINUOUS_QUAD=8
} Nav08SegmentKind_t;
typedef struct {
    int32_t end_x_cmm, end_y_cmm, yaw_mdeg;
    uint32_t budget_ms;
    uint16_t index, v_cap_mm_s, motion_profile, corridor_half_width_cmm;
    uint8_t kind, flags;
    int32_t control_x_cmm, control_y_cmm;
    uint16_t exit_speed_mm_s;
} Nav08Segment_t;
typedef struct {
    Nav08Key_t key;
    uint32_t pose_epoch, map_revision, plan_revision, deadline_ms, crc32;
    int32_t start_x_cmm, start_y_cmm, yaw_mdeg;
    uint16_t config_version, envelope_id, goal_id, count;
    Nav08Segment_t segments[NAV08_MAX_SEGMENTS];
} Nav08Route_t;
typedef struct {
    Nav08Key_t key;
    uint32_t seq, observed_ms, valid_until_ms, pose_epoch, pose_generation;
    uint32_t map_revision, free_ahead_cmm;
    uint16_t segment_index, time_error_ms, source_age_ms, config_version, envelope_id;
    uint8_t status;
} Nav08Lease_t;
typedef struct {
    uint32_t pose_generation, sampled_ms, pose_epoch;
    int32_t x_cmm, y_cmm, yaw_mdeg;
    uint16_t error_xy_cmm, error_yaw_mdeg, age_ms, flags;
} Nav08Pose_t;
typedef struct {
    bool valid;
    uint16_t config_version, machine_id, vision_session;
    uint32_t upload_bound_ms, planning_bound_ms, lease_bound_ms;
    uint32_t stop_service_bound_ms, max_pose_age_ms;
    uint16_t max_position_error_cmm, max_yaw_error_mdeg;
    uint16_t max_v_mm_s, startup_exit_profile, startup_rotate_profile, home_entry_profile;
} Nav08Config_t;

/* Calibrated static geometry table; axis-aligned conservative rectangles.
   World keepouts and body-relative envelopes have distinct coordinate frames. */
typedef struct {
    bool valid;
    uint16_t config_version, envelope_id;
    uint8_t fixed_count, floor_count, collision_count;
    Nav08Rect_t fixed_world[NAV08_MAX_FIXED_RECTS];
    Nav08Rect_t floor_body[NAV08_MAX_ENVELOPE_RECTS];
    Nav08Rect_t collision_body[NAV08_MAX_ENVELOPE_RECTS];
} Nav08Geometry_t;
typedef struct {
    Nav08Key_t key;
    Nav08Phase_t phase;
    Nav08Error_t error;
    uint32_t snapshot_generation, pose_epoch, plan_revision, remaining_ms, route_crc32;
    uint16_t segment_index, goal_id, cache_ready_mask, envelope_id;
    bool stop_pending, owner_held, remaining_valid;
    uint32_t motion_generation; /* 最终段真实Motion停稳代次；不改变线上状态帧 */
    bool cache_static_ready; /* 0x48 STATIC_READY + all seven uses; host-local only */
} Nav08Snapshot_t;
#endif
