#pragma once
#include "voice_commands.h"
#include <stdbool.h>
#include "cJSON.h"

cJSON *cloud_json(bool diagnostics);
cJSON *cloud_voice_json(bool details);
cJSON *cloud_memory_json(void);
bool cloud_debug_text(const char *text, const char *command);

// Reserve once after loading the speech models, before enabling capture.
void cloud_prepare_capture(void);

// Called by audio after a complete offline command, before queuing ASR.
void cloud_local_voice_command(uint32_t id, voice_command_t command, voice_move_t move);
