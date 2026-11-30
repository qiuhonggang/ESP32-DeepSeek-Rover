#pragma once
#include "drive.h"

typedef struct {
    int x, y;
    bool enable, emergency, arm;
} gamepad_input_t;

typedef struct {
    int64_t received_at;
    bool ready, emergency, arm;
} gamepad_gate_t;

typedef enum { PAD_STOP, PAD_DRIVE, PAD_EMERGENCY, PAD_ARM } gamepad_action_t;

gamepad_action_t gamepad_input_update(gamepad_gate_t *gate, gamepad_input_t input,
                                     int64_t now, int speed, drive_target_t *target);
