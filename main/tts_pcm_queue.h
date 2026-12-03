#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct tts_pcm_block tts_pcm_block_t;
typedef struct {
    tts_pcm_block_t *head, *tail;
} tts_pcm_queue_t;

// One WebSocket producer and one playback consumer, with metadata under the
// stream mutex. The producer only appends, so a peek stays valid until consume.
bool tts_pcm_append(tts_pcm_queue_t *queue, const uint8_t *data, size_t bytes);
size_t tts_pcm_peek(const tts_pcm_queue_t *queue, const uint8_t **data);
void tts_pcm_consume(tts_pcm_queue_t *queue, size_t bytes);
void tts_pcm_clear(tts_pcm_queue_t *queue);
