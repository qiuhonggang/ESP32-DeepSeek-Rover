#pragma once
#include "drive.h"

typedef struct {
    int x, y;
    bool up, down, left, right;
    bool enable, emergency, arm;
} gamepad_input_t;

typedef struct {
    int64_t received_at;
    bool ready, emergency, arm, blocked_forward;
} gamepad_gate_t;

typedef enum { PAD_STOP, PAD_DRIVE, PAD_EMERGENCY, PAD_ARM } gamepad_action_t;

bool gamepad_same_gesture(gamepad_input_t a, gamepad_input_t b);
bool gamepad_drive_held(gamepad_input_t input);
gamepad_action_t gamepad_input_update(gamepad_gate_t *gate, gamepad_input_t input,
                                     int64_t now, int speed, drive_target_t *target);
