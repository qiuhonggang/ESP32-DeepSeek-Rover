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
    VOICE_CMD_TRAVEL_LEFT,
    VOICE_CMD_TRAVEL_RIGHT,
    VOICE_CMD_EMERGENCY,
    VOICE_CMD_SUSTAIN,
    VOICE_CMD_LOUDER,
    VOICE_CMD_SOFTER,
    VOICE_CMD_MUTE,
    VOICE_CMD_RESTORE_VOLUME,
    VOICE_CMD_MAX_VOLUME,
} voice_command_t;

static inline bool voice_command_stops(voice_command_t command)
{
    return command == VOICE_CMD_STOP || command == VOICE_CMD_EMERGENCY;
}

typedef struct {
    voice_command_t command, graph_command;
    action_t refused_action;
    voice_move_t move;
    int score, graph_score, syllables;
    bool raw_match, done, stop_variant;
    unsigned processed, submitted, voiced_at_match_ms, voiced_after_match_ms;
} voice_match_t;

bool voice_commands_init(srmodel_list_t *models, int samples, unsigned history_frames);
void voice_commands_reset(void);
void voice_commands_deinit(void);
void voice_commands_feed(const int16_t *pcm, bool quiet_focus, bool voiced, bool background);
voice_match_t voice_commands_snapshot(void);
uint32_t voice_commands_overruns(void);
bool voice_commands_local(voice_match_t match, int body_ms, bool online);

// Keep acquiring live frames while the worker finishes the first end-of-speech
// checkpoint. New speech clears the checkpoint in the caller.
bool voice_commands_settled(voice_match_t match, unsigned *checkpoint);
