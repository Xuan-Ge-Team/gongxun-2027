/* V1 wire layouts. Payload only; runtime permission is separate. */
#ifndef JETSON_FOLLOW_CODEC_H
#define JETSON_FOLLOW_CODEC_H
#include <stdbool.h>
#include <stdint.h>
enum { STAGED_MSG_FOLLOW_CONTEXT=0x14, STAGED_FOLLOW_CONTEXT_BYTES=64 };
typedef struct {
    uint64_t controller_epoch;
    uint32_t run_epoch;
    uint32_t run_operation_id;
    uint32_t work_id;
    uint32_t generation;
    uint16_t vision_session;
    uint16_t config_version;
    uint16_t machine_id;
    uint16_t profile_id;
    uint32_t request_id;
    uint16_t phase;
    uint8_t target_class;
    uint8_t operation;
    uint32_t instance_id;
    uint32_t mcu_t0_ms;
    uint16_t execute_after_ms;
    uint16_t grip_after_ms;
    uint32_t source_remaining_ms;
    uint32_t pose_generation;
    uint32_t time_map_id;
} JetFollowContext_t;
uint16_t JetLink_EncodeFollowContext(const JetFollowContext_t *in,uint8_t *out,uint16_t capacity);
bool JetLink_DecodeFollowContext(const uint8_t *payload,uint16_t length,JetFollowContext_t *out);
enum { STAGED_MSG_FOLLOW_SAMPLE=0x15, STAGED_FOLLOW_SAMPLE_BYTES=64 };
typedef struct {
    uint64_t controller_epoch;
    uint32_t run_epoch;
    uint32_t run_operation_id;
    uint32_t work_id;
    uint32_t generation;
    uint32_t request_id;
    uint16_t vision_session;
    uint16_t config_version;
    uint32_t instance_id;
    uint32_t frame_id;
    uint32_t observed_mcu_ms;
    uint16_t time_error_ms;
    uint16_t source_age_ms;
    uint8_t status;
    uint8_t target_class;
    uint16_t reserved0;
    int16_t p_exec_x;
    int16_t p_exec_y;
    int16_t v_exec_x;
    int16_t v_exec_y;
    int16_t p_grip_x;
    int16_t p_grip_y;
} JetFollowSample_t;
uint16_t JetLink_EncodeFollowSample(const JetFollowSample_t *in,uint8_t *out,uint16_t capacity);
bool JetLink_DecodeFollowSample(const uint8_t *payload,uint16_t length,JetFollowSample_t *out);
enum { STAGED_MSG_FOLLOW_POSE=0x16, STAGED_FOLLOW_POSE_BYTES=64 };
typedef struct {
    uint64_t controller_epoch;
    uint32_t run_epoch;
    uint32_t run_operation_id;
    uint32_t work_id;
    uint32_t generation;
    uint32_t pose_generation;
    uint32_t sampled_mcu_ms;
    int32_t base_x;
    int32_t base_y;
    int32_t base_yaw;
    int32_t theta;
    int32_t extension;
    int32_t lift;
    uint16_t base_age_ms;
    uint16_t theta_age_ms;
    uint16_t extension_age_ms;
    uint16_t lift_age_ms;
} JetFollowPose_t;
uint16_t JetLink_EncodeFollowPose(const JetFollowPose_t *in,uint8_t *out,uint16_t capacity);
bool JetLink_DecodeFollowPose(const uint8_t *payload,uint16_t length,JetFollowPose_t *out);
enum { STAGED_MSG_TIME_EXCHANGE=0x17, STAGED_TIME_EXCHANGE_BYTES=32 };
typedef struct {
    uint64_t controller_epoch;
    uint32_t sync_id;
    uint32_t T1_mcu_ms;
    uint64_t J2_rx_us;
    uint64_t J3_tx_us;
} JetTimeExchange_t;
uint16_t JetLink_EncodeTimeExchange(const JetTimeExchange_t *in,uint8_t *out,uint16_t capacity);
bool JetLink_DecodeTimeExchange(const uint8_t *payload,uint16_t length,JetTimeExchange_t *out);
enum { STAGED_MSG_TIME_MAP=0x18, STAGED_TIME_MAP_BYTES=32 };
typedef struct {
    uint64_t controller_epoch;
    uint32_t map_id;
    uint32_t base_mcu_ms;
    uint64_t base_jetson_us;
    uint32_t error_bound_us;
    uint32_t max_age_ms;
} JetTimeMap_t;
uint16_t JetLink_EncodeTimeMap(const JetTimeMap_t *in,uint8_t *out,uint16_t capacity);
bool JetLink_DecodeTimeMap(const uint8_t *payload,uint16_t length,JetTimeMap_t *out);
enum { STAGED_MSG_MISSION05_STATE=0x34, STAGED_MISSION05_STATE_BYTES=64 };
typedef struct {
    uint64_t controller_epoch;
    uint32_t run_epoch;
    uint32_t run_operation_id;
    uint16_t phase;
    uint16_t error;
    uint8_t receipt;
    uint8_t flags;
    uint8_t material;
    uint8_t vehicle_slot;
    uint8_t field_slot;
    uint8_t batch;
    uint8_t item;
    uint8_t reserved0;
    uint32_t work_id;
    uint16_t route_id;
    uint16_t route_segment;
    uint32_t remaining_ms;
    uint32_t snapshot_generation;
    uint8_t task_code_raw[16];
    uint8_t warn_mask;
    uint8_t rescan_count;
    uint16_t reserved1;
} JetMission05State_t;
uint16_t JetLink_EncodeMission05State(const JetMission05State_t *in,uint8_t *out,uint16_t capacity);
bool JetLink_DecodeMission05State(const uint8_t *payload,uint16_t length,JetMission05State_t *out);
#define DBG05_MSG_FOLLOW_CONTEXT 0x14u
#define DBG05_MSG_FOLLOW_SAMPLE 0x15u
#define DBG05_MSG_FOLLOW_POSE 0x16u
#define DBG05_MSG_TIME_EXCHANGE 0x17u
#define DBG05_MSG_TIME_MAP 0x18u
#define DBG05_MSG_STATE 0x34u
#define DBG05_CONTEXT_BYTES 64u
#define DBG05_SAMPLE_BYTES 64u
#define DBG05_POSE_BYTES 64u
#define DBG05_TIME_EXCHANGE_BYTES 32u
#define DBG05_TIME_MAP_BYTES 32u
#define DBG05_STATE_BYTES 64u
#define DBG05_WIRE_IDENTITY_BYTES 24u
#define DBG05_SAMPLE_STATUS_OFFSET 48u
#define DBG05_SAMPLE_ESTIMATE_OFFSET 52u
#define DBG05_SAMPLE_ESTIMATE_VALUES 6u
#define DBG05_STATE_TASK_CODE_OFFSET 44u
#define DBG05_STATE_TASK_CODE_BYTES 16u
#define DBG05_POSE_AGES_OFFSET 56u
#define DBG05_POSE_AGE_COUNT 4u
#endif
