#include "audio_wire.h"
#include "tts_pcm_queue.h"
#include "tts_text.h"
#include <assert.h>
#include <stdatomic.h>
#include <stdio.h>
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
    const uint8_t input[] = {17,28,39,40,51,62,73};
    const uint8_t *data;
    assert(!tts_pcm_peek(&queue, &data) && !data);
    fail_at = allocations + 1;
    assert(!tts_pcm_init(&queue, 5) && !live_blocks);
    assert(tts_pcm_init(&queue, 5) && !tts_pcm_init(&queue, 5));
    assert(tts_pcm_append(&queue, input, 3));
    assert(tts_pcm_peek(&queue, &data) == 3);
    assert(!tts_pcm_append(&queue, input + 3, 3) && queue.used == 3);
    assert(tts_pcm_append(&queue, input + 3, 2) && !memcmp(data, input, 3));
    tts_pcm_consume(&queue, 2);
    assert(tts_pcm_peek(&queue, &data) == 3);
    assert(tts_pcm_append(&queue, input + 5, 2) && !memcmp(data, input + 2, 3));
    tts_pcm_consume(&queue, 3);
    assert(tts_pcm_peek(&queue, &data) == 2 && !memcmp(data, input + 5, 2));
    assert(live_blocks == 1);
    tts_pcm_clear(&queue);
    tts_pcm_clear(&queue);
    assert(!live_blocks && !queue.data && !queue.used);
}

typedef struct {
    tts_pcm_queue_t pcm;
    atomic_uint pcm_bytes, first_pcm_at;
    unsigned first_text_at;
    atomic_bool failed;
} tts_stream_t;
static atomic_uint playback_failed, tts_first_ms;
static int16_t *actual;
static size_t room, written, pushes;
#define xSemaphoreTake(...) ((void)0)
#define xSemaphoreGive(...) ((void)0)
#define status(...) ((void)0)
static bool current(uint32_t id) { return id == 7; }
static bool audio_begin_cloud_play(uint32_t id, bool ws, bool brief) { return current(id) && ws && !brief; }
static size_t audio_play_room(uint32_t id) { assert(current(id)); return room; }
static bool audio_push_play(uint32_t id, const void *data, size_t bytes)
{
    assert(current(id) && bytes <= room * sizeof(*actual));
    memcpy(actual + written, data, bytes);
    written += bytes / sizeof(*actual);
    room -= bytes / sizeof(*actual);
    ++pushes;
    return true;
}
#include "stream_pump.inc"

static void test_stream(void)
{
    enum { INPUT_BYTES = PCM_TTS_INPUT_RATE * 2 * 25, OUTPUT_SAMPLES = PCM_TTS_OUTPUT_RATE * 25 };
    uint8_t *input = malloc(INPUT_BYTES);
    int16_t *expected = malloc(OUTPUT_SAMPLES * sizeof(*expected));
    actual = malloc(OUTPUT_SAMPLES * sizeof(*actual));
    assert(input && expected && actual);
    for (size_t i = 0; i < INPUT_BYTES; ++i) input[i] = (uint8_t)((i * 31) ^ (i >> 5));
    pcm_resampler_t reference = {0}, resampler = {0};
    size_t samples = pcm_resample_24_to_16(&reference, input, INPUT_BYTES, expected, OUTPUT_SAMPLES);
    samples += pcm_resampler_finish_16(&reference, expected + samples);
    assert(samples == OUTPUT_SAMPLES);
    tts_stream_t stream = {0};
    bool started = false;
    size_t next = 0, consumed = 0;
    peak_blocks = 0;
    assert(tts_pcm_init(&stream.pcm, 16384));
    while (next < INPUT_BYTES) {
        size_t n = INPUT_BYTES - next;
        if (n > 9731) n = 9731; // deliberately split 16-bit samples and memory blocks
        assert(tts_pcm_append(&stream.pcm, input + next, n));
        next += n;
        atomic_store(&stream.pcm_bytes, next);
        while (consumed < next) {
            size_t previous = consumed, attempts = pushes;
            pcm_resampler_t before = resampler;
            room = 0;
            assert(tts_stream_pump(&stream, 7, 128, &started, &consumed, &resampler));
            assert(consumed == previous && pushes == attempts && !memcmp(&before, &resampler, sizeof(before)));
            room = 512;
            assert(tts_stream_pump(&stream, 7, 128, &started, &consumed, &resampler));
            assert(consumed > previous && consumed <= next);
        }
        assert(live_blocks == 1);
    }
    written += pcm_resampler_finish_16(&resampler, actual + written);
    assert(written == samples && !memcmp(expected, actual, samples * sizeof(*actual)));
    assert(peak_blocks == 1);
    tts_pcm_clear(&stream.pcm);
    assert(!live_blocks);
    free(actual);
    free(expected);
    free(input);
    puts("PASS 25 seconds of fragmented PCM, no retries while full, sample-exact resume");
}

int main(void)
{
    test_published_bytes();
    test_stream();
}
