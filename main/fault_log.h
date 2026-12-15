#pragma once
#include <stdint.h>
#include <stdbool.h>
struct cJSON;

// Fixed, versioned NVS layout. No raw stack, microphone audio or text from the user.
typedef struct {
    uint32_t reason, stage, ms, audio, core, cause;
    uint32_t pc[2], ret[2], callers[8];
    char phase[32], version[32];
    uint8_t elf[8];
} rover_fault_t;

void fault_log_start(const rover_fault_t *event, bool writable);
void fault_log_report(struct cJSON *json);
