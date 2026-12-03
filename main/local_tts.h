#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdatomic.h>
#include "esp_err.h"

// The submitter and synthesis task each own one reference. The task can still
// be inside the voice engine after the submitter cancels the turn.
typedef struct {
    uint32_t id;
    size_t capacity;
    atomic_uint refs, available, progress;
    atomic_bool final, cancelled, done, started;
    atomic_int first_ms;
    bool success;
    char text[];
} local_tts_t;

esp_err_t local_tts_start(local_tts_t **stream, uint32_t id, size_t capacity);
bool local_tts_publish(local_tts_t *stream, const char *text, size_t bytes, bool final);
void local_tts_release(local_tts_t *stream);
