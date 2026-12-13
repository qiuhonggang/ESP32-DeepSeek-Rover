#include "tts_pcm_queue.h"
#include "esp_heap_caps.h"
#include <assert.h>
#include <string.h>

// Allocate once before starting the socket. No heap traffic on the PCM path.
bool tts_pcm_init(tts_pcm_queue_t *queue, size_t capacity)
{
    if (!capacity || queue->data) return false;
    uint8_t *data = heap_caps_malloc(capacity, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!data) return false;
    *queue = (tts_pcm_queue_t){.data = data, .capacity = capacity};
    return true;
}

bool tts_pcm_append(tts_pcm_queue_t *queue, const uint8_t *data, size_t bytes)
{
    if (!bytes) return true;
    if (bytes > queue->capacity - queue->used) return false;
    size_t at = (queue->first + queue->used) % queue->capacity;
    size_t first = queue->capacity - at;
    if (first > bytes) first = bytes;
    memcpy(queue->data + at, data, first);
    if (first < bytes) memcpy(queue->data, data + first, bytes - first);
    queue->used += bytes;
    return true;
}

size_t tts_pcm_peek(const tts_pcm_queue_t *queue, const uint8_t **data)
{
    *data = queue->used ? queue->data + queue->first : NULL;
    size_t contiguous = queue->capacity - queue->first;
    return queue->used < contiguous ? queue->used : contiguous;
}

void tts_pcm_consume(tts_pcm_queue_t *queue, size_t bytes)
{
    assert(bytes && bytes <= queue->used);
    queue->first = (queue->first + bytes) % queue->capacity;
    queue->used -= bytes;
}

void tts_pcm_clear(tts_pcm_queue_t *queue)
{
    if (queue->data) heap_caps_free(queue->data);
    *queue = (tts_pcm_queue_t){0};
}
