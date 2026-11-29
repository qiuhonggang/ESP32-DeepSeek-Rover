#pragma once
#include "robot.h"
#include "model_path.h"

typedef enum {
    VOICE_CMD_NONE,
    VOICE_CMD_FORWARD,
    VOICE_CMD_BACK,
    VOICE_CMD_LEFT,
    VOICE_CMD_RIGHT,
    VOICE_CMD_STOP,
    VOICE_CMD_NON_MOTION,
} voice_command_t;

bool voice_commands_init(srmodel_list_t *models);
void voice_commands_reset(void);
void voice_commands_feed(const int16_t *pcm, int samples, bool quiet_focus);
voice_command_t voice_commands_result(void);
int voice_commands_score(void);
int voice_commands_syllables(void);
voice_command_t voice_commands_graph_result(int *confidence);
