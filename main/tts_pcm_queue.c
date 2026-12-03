#include "tts_pcm_queue.h"
#include "esp_heap_caps.h"
#include <assert.h>
#include <string.h>

struct tts_pcm_block {
    tts_pcm_block_t *next;
    size_t begin, end;
    uint8_t data[4096];
};

bool tts_pcm_append(tts_pcm_queue_t *queue, const uint8_t *data, size_t bytes)
{
    while (bytes) {
        tts_pcm_block_t *block = queue->tail;
        if (!block || block->end == sizeof(block->data)) {
            block = heap_caps_malloc(sizeof(*block), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!block) return false; // The caller aborts the stream and clears its queue.
            block->begin = block->end = 0;
            block->next = NULL;
            if (queue->tail) queue->tail->next = block;
            else queue->head = block;
            queue->tail = block;
        }
        size_t count = sizeof(block->data) - block->end;
        if (count > bytes) count = bytes;
        memcpy(block->data + block->end, data, count);
        block->end += count;
        data += count;
        bytes -= count;
    }
    return true;
}

size_t tts_pcm_peek(const tts_pcm_queue_t *queue, const uint8_t **data)
{
    const tts_pcm_block_t *block = queue->head;
    *data = block ? block->data + block->begin : NULL;
    return block ? block->end - block->begin : 0;
}

void tts_pcm_consume(tts_pcm_queue_t *queue, size_t bytes)
{
    tts_pcm_block_t *block = queue->head;
    assert(block && bytes <= block->end - block->begin);
    block->begin += bytes;
    if (block->begin == block->end) {
        queue->head = block->next;
        if (!queue->head) queue->tail = NULL;
        heap_caps_free(block);
    }
}

void tts_pcm_clear(tts_pcm_queue_t *queue)
{
    while (queue->head) {
        tts_pcm_block_t *head = queue->head;
        queue->head = head->next;
        heap_caps_free(head);
    }
    queue->tail = NULL;
}
