#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    CUE_NONE,
#define CUE(key, file, text) CUE_##key,
#include "cues.def"
#undef CUE
    CUE_COUNT
} cue_t;

static inline const char *cue_text(cue_t cue)
{
    switch (cue) {
#define CUE(key, file, text) case CUE_##key: return text;
#include "cues.def"
#undef CUE
        default: return "";
    }
}

// One-shot replies. Never queue behind speech or reopen an expired conversation.
bool audio_reply(uint32_t turn, cue_t cue);
void audio_navigation_result(uint32_t turn, cue_t cue);
void audio_volume_preview(void);
