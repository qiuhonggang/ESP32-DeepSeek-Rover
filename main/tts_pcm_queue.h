#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t *data;
    size_t capacity, first, used;
} tts_pcm_queue_t;

// The socket callback and consumer share the stream mutex. A peek remains
// valid until consumed, even if the producer appends while the lock is free.
bool tts_pcm_init(tts_pcm_queue_t *queue, size_t capacity);
bool tts_pcm_append(tts_pcm_queue_t *queue, const uint8_t *data, size_t bytes);
size_t tts_pcm_peek(const tts_pcm_queue_t *queue, const uint8_t **data);
void tts_pcm_consume(tts_pcm_queue_t *queue, size_t bytes);
void tts_pcm_clear(tts_pcm_queue_t *queue);
