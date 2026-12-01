#ifndef ARM03_POSITION_MATH_H
#define ARM03_POSITION_MATH_H
#include <stdbool.h>
#include <stdint.h>
/* A calibration record is evidence, never a default numeric guess.
 * anchor_verified is valid only in the same controller AND motor power epoch.
 * A lost motor-power identity/read failure revokes the anchor at its owner;
 * ordinary fresh position packets cannot re-establish it. */
typedef struct {
    bool valid, multi_turn_verified, anchor_verified;
    uint16_t cal_version;
    uint64_t controller_epoch;
    uint32_t motor_epoch;
    int64_t anchor_count;
    int32_t anchor_pulse, lo_pulse, hi_pulse;
    uint32_t pulse_numerator, count_denominator;
    int8_t direction;
} Arm03PositionCal;
/* Exact signed field -> anchored pulses, nearest integer/ties away from zero.
 * No modulo, no single-turn unwrap, no commanded-position fallback/clamping.
 * Failure leaves output untouched. Caller owns packet validity/freshness. */
bool Arm03Position_Convert(const Arm03PositionCal *cal, uint64_t controller_epoch,
                           uint32_t motor_epoch, uint8_t sign, uint32_t magnitude,
                           int32_t *pulse);
#endif
