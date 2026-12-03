#include "audio_wire.h"
#include "tts_pcm_queue.h"
#include <assert.h>
#include <stdlib.h>
#include <string.h>

static size_t live_blocks, peak_blocks, allocations, fail_at;

void *heap_caps_malloc(size_t size, unsigned caps)
{
    (void)caps;
    if (++allocations == fail_at) return NULL;
    void *block = malloc(size);
    assert(block);
    ++live_blocks;
    if (live_blocks > peak_blocks) peak_blocks = live_blocks;
    return block;
}

void heap_caps_free(void *block)
{
    assert(block && live_blocks);
    --live_blocks;
    free(block);
}

static void test_published_bytes(void)
{
    tts_pcm_queue_t queue = {0};
    static const uint8_t input[16001] = {17, 28, 39};
    const uint8_t *data;
    assert(!tts_pcm_peek(&queue, &data) && !data);
    assert(tts_pcm_append(&queue, input, 3));
    assert(tts_pcm_peek(&queue, &data) == 3);
    // Another callback can append while the resampler reads the first block.
    assert(tts_pcm_append(&queue, input + 3, sizeof(input) - 3));
    assert(!memcmp(data, input, 3));
    size_t offset = 3;
    tts_pcm_consume(&queue, offset);
    assert(live_blocks == 4);
    size_t count;
    while ((count = tts_pcm_peek(&queue, &data))) {
        assert(!memcmp(data, input + offset, count));
        size_t before = live_blocks;
        tts_pcm_consume(&queue, count);
        assert(live_blocks == before - 1);
        offset += count;
    }
    assert(offset == sizeof(input) && !live_blocks);

    fail_at = allocations + 2;
    assert(!tts_pcm_append(&queue, input, sizeof(input)));
    assert(live_blocks == 1);
    tts_pcm_clear(&queue);
    assert(!live_blocks && !queue.head && !queue.tail);
    assert(tts_pcm_append(&queue, input, 1));
    tts_pcm_clear(&queue);
    tts_pcm_clear(&queue);
    assert(!live_blocks);
}

static void test_stream(void)
{
    enum { INPUT_BYTES = PCM_TTS_INPUT_RATE * 2 * 25, OUTPUT_SAMPLES = PCM_TTS_OUTPUT_RATE * 25 };
    uint8_t *input = malloc(INPUT_BYTES);
    int16_t *expected = malloc(OUTPUT_SAMPLES * sizeof(*expected));
    int16_t *actual = malloc(OUTPUT_SAMPLES * sizeof(*actual));
    assert(input && expected && actual);
    for (size_t i = 0; i < INPUT_BYTES; ++i) input[i] = (uint8_t)((i * 31) ^ (i >> 5));
    pcm_resampler_t reference = {0}, resampler = {0};
    size_t samples = pcm_resample_24_to_16(&reference, input, INPUT_BYTES, expected, OUTPUT_SAMPLES);
    samples += pcm_resampler_finish_16(&reference, expected + samples);
    assert(samples == OUTPUT_SAMPLES);
    tts_pcm_queue_t queue = {0};
    size_t next = 0, written = 0;
    peak_blocks = 0;
    while (next < INPUT_BYTES) {
        size_t n = INPUT_BYTES - next;
        if (n > 9731) n = 9731; // deliberately split 16-bit samples and memory blocks
        assert(tts_pcm_append(&queue, input + next, n));
        next += n;
        const uint8_t *data;
        while ((n = tts_pcm_peek(&queue, &data))) {
            if (n > 1024) n = 1024;
            written += pcm_resample_24_to_16(&resampler, data, n, actual + written, OUTPUT_SAMPLES - written);
            tts_pcm_consume(&queue, n);
        }
        assert(!live_blocks);
    }
    written += pcm_resampler_finish_16(&resampler, actual + written);
    assert(written == samples && !memcmp(expected, actual, samples * sizeof(*actual)));
    assert(peak_blocks == 3);
    free(actual);
    free(expected);
    free(input);
}

int main(void)
{
    test_published_bytes();
    test_stream();
}
