#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "sonar.h"

enum {
    DRIVE_WEB_LEASE_US = 270000,
    DRIVE_PAD_LEASE_US = 200000,
    DRIVE_PAD_MAX_PWM = 255,
    DRIVE_BRAKE_US = 100000,
    DRIVE_REVERSE_MAX = 115,
    DRIVE_STEER_MAX = 45,
};

typedef struct { int left, right; } drive_target_t;
typedef struct { int direction, pwm; int64_t neutral_at; } drive_wheel_t;
typedef struct { int pwm; bool brake; } drive_output_t;

drive_target_t drive_limit(drive_target_t target, int max_pwm, int reverse_max_pwm);
drive_target_t drive_steer(int speed, int steering);
bool drive_front_blocked(sonar_state_t sonar, int cm, int threshold);
drive_output_t drive_wheel_output(drive_wheel_t *wheel, int target, int64_t now);

static inline bool drive_has_input(drive_target_t target)
{
    return target.left || target.right;
}

static inline bool drive_input_fresh(int64_t now, int64_t deadline)
{
    return now < deadline;
}
