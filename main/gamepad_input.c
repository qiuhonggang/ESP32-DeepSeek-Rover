#include "gamepad_input.h"
#include <stdlib.h>

enum { STICK_FULL = 512, STICK_DEAD_ZONE = 56, MIN_DRIVE_PWM = 65 };

static int stick_axis(int axis)
{
    int magnitude = abs(axis);
    if (magnitude <= STICK_DEAD_ZONE) return 0;
    if (magnitude >= STICK_FULL - 1) magnitude = STICK_FULL;
    return axis < 0 ? STICK_DEAD_ZONE - magnitude : magnitude - STICK_DEAD_ZONE;
}

static void stick_input(gamepad_input_t input, int *turn, int *throttle)
{
    int x = input.x, y = input.y;
    if (input.up || input.down || input.left || input.right) {
        x = (input.right - input.left) * STICK_FULL;
        y = (input.down - input.up) * STICK_FULL;
    }
    *turn = stick_axis(x);
    *throttle = -stick_axis(y);
}

static int sign(int axis)
{
    return (axis > 0) - (axis < 0);
}

bool gamepad_same_gesture(gamepad_input_t a, gamepad_input_t b)
{
    if (a.enable != b.enable || a.emergency != b.emergency || a.arm != b.arm ||
        a.up != b.up || a.down != b.down || a.left != b.left || a.right != b.right) return false;
    int turn_a, throttle_a, turn_b, throttle_b;
    stick_input(a, &turn_a, &throttle_a);
    stick_input(b, &turn_b, &throttle_b);
    return sign(turn_a) == sign(turn_b) && sign(throttle_a) == sign(throttle_b) &&
           sign(throttle_a + turn_a) == sign(throttle_b + turn_b) &&
           sign(throttle_a - turn_a) == sign(throttle_b - turn_b);
}

bool gamepad_drive_held(gamepad_input_t input)
{
    int turn, throttle;
    stick_input(input, &turn, &throttle);
    return input.enable && !input.emergency && (turn || throttle);
}

gamepad_action_t gamepad_input_update(gamepad_gate_t *gate, gamepad_input_t input,
                                     int64_t now, int speed, drive_target_t *target)
{
    *target = (drive_target_t){0};
    bool had_recent_input = gate->received_at &&
        drive_input_fresh(now, gate->received_at + DRIVE_PAD_LEASE_US);
    if (!had_recent_input) gate->ready = false;
    gate->received_at = now;

    bool emergency_pressed = input.emergency && !gate->emergency;
    bool arm_pressed = input.arm && !gate->arm;
    gate->emergency = input.emergency;
    gate->arm = input.arm;
    if (input.emergency) {
        gate->ready = false;
        return emergency_pressed ? PAD_EMERGENCY : PAD_STOP;
    }

    int turn, throttle;
    stick_input(input, &turn, &throttle);
    bool centered = !turn && !throttle;
    if (centered || !input.enable) gate->blocked_forward = false;
    if (!input.enable) {
        bool arm = had_recent_input && centered && arm_pressed;
        gate->ready = centered;
        return arm ? PAD_ARM : PAD_STOP;
    }
    if (!gate->ready || centered) return PAD_STOP;

    int left = throttle + turn, right = throttle - turn;
    // A refused forward command must not restart when the obstacle disappears.
    // Backing out is an independent direction and does not need a trigger cycle.
    if (gate->blocked_forward && (left > 0 || right > 0)) return PAD_STOP;
    int peak = abs(left) > abs(right) ? abs(left) : abs(right);
    int range = STICK_FULL - STICK_DEAD_ZONE;
    int pwm = (peak < range ? peak : range) * speed / range;
    if (pwm < MIN_DRIVE_PWM) pwm = MIN_DRIVE_PWM;
    *target = (drive_target_t){left * pwm / peak, right * pwm / peak};
    return PAD_DRIVE;
}
