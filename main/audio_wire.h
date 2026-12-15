#pragma once
#include <stddef.h>
#include <stdint.h>

enum {
    PCM_TTS_INPUT_RATE = 24000,
    PCM_TTS_OUTPUT_RATE = 16000,
    PCM_TTS_HISTORY_SAMPLES = 49,
    PCM_TTS_TAIL_SAMPLES = 16,
};

typedef struct {
    size_t input_samples;
    unsigned write;
    unsigned char partial;
    unsigned char has_partial;
    int16_t history[2 * PCM_TTS_HISTORY_SAMPLES];
} pcm_resampler_t;

void pcm_wav_header(uint8_t header[44], uint32_t pcm_bytes, uint32_t rate);
// Input and output must be disjoint. Output has space for samples / 2 values.
size_t pcm_decimate_by_two(const int16_t *input, size_t samples, int16_t *output);
// Start with zeroed state. An undersized output buffer leaves the state untouched.
size_t pcm_resample_24_to_16(pcm_resampler_t *state, const uint8_t *in, size_t bytes,
                             int16_t *out, size_t capacity);
// Supply space for PCM_TTS_TAIL_SAMPLES. A truncated input sample prevents finalization.
size_t pcm_resampler_finish_16(pcm_resampler_t *state, int16_t out[PCM_TTS_TAIL_SAMPLES]);


// Return the byte offset of a post-wake mono PCM segment. Keep part of the
// wake tail to cover late keyword detection and any joined command syllables.
static inline size_t pcm_wake_trim(size_t bytes, unsigned wake_at_ms, unsigned sample_rate)
{
    if (wake_at_ms <= 256 || !sample_rate) return 0;
    size_t skip = (size_t)(wake_at_ms - 256) * sample_rate / 1000 * sizeof(int16_t);
    size_t minimum = (size_t)sample_rate * sizeof(int16_t) * 640 / 1000;
    return skip < bytes && bytes - skip >= minimum ? skip : 0;
}
