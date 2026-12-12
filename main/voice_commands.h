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
    VOICE_CMD_APPROACH,
    VOICE_CMD_EMERGENCY,
    VOICE_CMD_SUSTAIN,
    VOICE_CMD_LOUDER,
    VOICE_CMD_SOFTER,
    VOICE_CMD_MUTE,
    VOICE_CMD_RESTORE_VOLUME,
    VOICE_CMD_MAX_VOLUME,
    VOICE_CMD_NAME,
    VOICE_CMD_NAMED_APPROACH,
    VOICE_CMD_CALL_APPROACH,
    VOICE_CMD_NAME_NON_MOTION,
} voice_command_t;

typedef struct {
    voice_command_t command, graph_command;
    action_t refused_action;
    voice_move_t move;
    int score, graph_score, syllables;
    bool raw_match, done;
    unsigned processed, submitted, voiced_at_match_ms, voiced_after_match_ms;
    unsigned name_score, voiced_at_name_ms, voiced_after_name_ms;
} voice_match_t;

bool voice_commands_init(srmodel_list_t *models, int samples, unsigned history_frames, bool name_mode);
void voice_commands_reset(void);
void voice_commands_deinit(void);
void voice_commands_feed(const int16_t *pcm, bool quiet_focus, bool voiced);
voice_match_t voice_commands_snapshot(void);
uint32_t voice_commands_overruns(void);

// Keep acquiring live frames while the worker finishes the first end-of-speech
// checkpoint. New speech clears the checkpoint in the caller.
bool voice_commands_settled(voice_match_t match, unsigned *checkpoint);

typedef enum { NAME_IGNORE, NAME_ACK, NAME_CHAT, NAME_LOCATE, NAME_APPROACH } voice_address_t;

voice_address_t voice_address_result(voice_match_t match, int body_ms, bool followup, bool consistent, direction_t bearing);
