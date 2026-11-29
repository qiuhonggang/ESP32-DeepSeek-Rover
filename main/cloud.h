#pragma once
#include "voice_commands.h"
#include <stdbool.h>
#include "cJSON.h"

cJSON *cloud_json(void);
bool cloud_debug_text(const char *text, const char *command);

// Called by audio after a complete offline command, before queuing ASR.
void cloud_local_voice_command(uint32_t id, voice_command_t command, direction_t direction);
