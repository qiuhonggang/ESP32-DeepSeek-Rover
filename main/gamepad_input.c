#include "gamepad_input.h"
#include <stdlib.h>

enum { STICK_FULL = 512, STICK_DEAD_ZONE = 56, MIN_DRIVE_PWM = 65 };

static int stick_axis(int axis)
{
    int magnitude = abs(axis);
    if (magnitude <= STICK_DEAD_ZONE) return 0;
    if (magnitude > STICK_FULL) magnitude = STICK_FULL;
    return axis < 0 ? STICK_DEAD_ZONE - magnitude : magnitude - STICK_DEAD_ZONE;
}

gamepad_action_t gamepad_input_update(gamepad_gate_t *gate, gamepad_input_t input,
                                     int64_t now, int speed, drive_target_t *target)
{
    *target = (drive_target_t){0};
    if (!drive_input_fresh(now, gate->received_at + DRIVE_PAD_LEASE_US)) gate->ready = false;
    gate->received_at = now;

    bool emergency_pressed = input.emergency && !gate->emergency;
    bool arm_pressed = input.arm && !gate->arm;
    gate->emergency = input.emergency;
    gate->arm = input.arm;
    if (input.emergency) {
        gate->ready = false;
        return emergency_pressed ? PAD_EMERGENCY : PAD_STOP;
    }

    int turn = stick_axis(input.x), throttle = -stick_axis(input.y);
    bool centered = !turn && !throttle;
    if (!input.enable) {
        bool arm = gate->ready && centered && arm_pressed;
        gate->ready = centered;
        return arm ? PAD_ARM : PAD_STOP;
    }
    if (!gate->ready || centered) return PAD_STOP;

    int left = throttle + turn, right = throttle - turn;
    int peak = abs(left) > abs(right) ? abs(left) : abs(right);
    int range = STICK_FULL - STICK_DEAD_ZONE;
    int pwm = (peak < range ? peak : range) * speed / range;
    if (pwm < MIN_DRIVE_PWM) pwm = MIN_DRIVE_PWM;
    *target = (drive_target_t){left * pwm / peak, right * pwm / peak};
    return PAD_DRIVE;
}
