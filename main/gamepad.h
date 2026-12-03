#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t max_gap_ms, max_wait_ms, merged, overflows;
} gamepad_timing_t;

gamepad_timing_t gamepad_timing(void);
void gamepad_run(bool system_storage_available);
bool gamepad_open_pairing(void);
const char *gamepad_status(void);
const char *gamepad_drive_status(void);
