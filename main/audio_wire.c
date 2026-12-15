#include "audio_wire.h"
#include <string.h>

static void le16(uint8_t *at, uint16_t value)
{
    at[0] = value & 255;
    at[1] = value >> 8;
}
static void le32(uint8_t *at, uint32_t value)
{
    le16(at, value & 65535);
    le16(at + 2, value >> 16);
}

void pcm_wav_header(uint8_t header[44], uint32_t pcm_bytes, uint32_t rate)
{
    memcpy(header, "RIFF", 4);
    le32(header + 4, 36 + pcm_bytes);
    memcpy(header + 8, "WAVEfmt ", 8);
    le32(header + 16, 16);
    le16(header + 20, 1);
    le16(header + 22, 1);
    le32(header + 24, rate);
    le32(header + 28, rate * 2);
    le16(header + 32, 2);
    le16(header + 34, 16);
    memcpy(header + 36, "data", 4);
    le32(header + 40, pcm_bytes);
}

size_t pcm_decimate_by_two(const int16_t *input, size_t samples, int16_t *output)
{
    // Symmetric 32-tap 3.7 kHz Hamming-windowed low-pass, unit DC gain in Q15.
    // The sum of absolute coefficients is 54868, so signed 16-bit input fits
    // a 32-bit accumulator. Keep the original short kernel at the boundaries.
    static const int16_t taps[] = {
        -27, 51, 63, -86, -170, 129, 394, -124, -779, -21, 1394, 481, -2466, -1852, 5581, 13816,
    };
    enum { HALF = sizeof(taps) / sizeof(taps[0]) };
    for (size_t i = 0; i + 1 < samples; i += 2) {
        if (i < HALF - 1 || i + HALF >= samples) {
            int previous = input[i ? i - 1 : 0];
            int next = input[i + 2 < samples ? i + 2 : i + 1];
            output[i / 2] = (previous + 3 * (int)input[i] + 3 * (int)input[i + 1] + next) / 8;
            continue;
        }
        const int16_t *p = input + i - (HALF - 1);
        int32_t sum = 0;
        for (size_t j = 0; j < HALF; ++j) sum += (p[j] + p[2 * HALF - 1 - j]) * taps[j];
        int sample = (sum + (sum < 0 ? -16384 : 16384)) / 32768;
        if (sample > INT16_MAX) sample = INT16_MAX;
        if (sample < INT16_MIN) sample = INT16_MIN;
        output[i / 2] = sample;
    }
    return samples / 2;
}

enum { FILTER_RADIUS = PCM_TTS_HISTORY_SAMPLES / 2 };

// Symmetric halves of a 97-tap, 48 kHz Kaiser-windowed sinc (7 kHz cutoff,
// beta 5.65326). The integer and half-sample phases each sum to 32768 in Q15.
static const int16_t integer_phase[] = {
    0, -16, 13, 28, -50, -21, 107, -36, -157, 162, 144, -345, 0,
    520, -328, -565, 843, 309, -1478, 483, 2103, -2362, -2562, 10032, 19120,
};
static const int16_t half_sample_phase[] = {
    -10, -8, 33, -6, -63, 56, 75, -147, -27, 255, -123, -315,
    386, 228, -718, 115, 995, -807, -1008, 1956, 368, -4024, 2635, 16538,
};

static size_t resampled_count(size_t samples)
{
    return samples - samples / 3;
}

static size_t available_count(size_t samples)
{
    return samples > FILTER_RADIUS ? resampled_count(samples - FILTER_RADIUS) : 0;
}

static int16_t filter_sample(const pcm_resampler_t *state, unsigned phase)
{
    // Mirroring the ring makes both convolution windows contiguous.
    const int16_t *samples = state->history + state->write + phase;
    const int16_t *coefficients = phase ? half_sample_phase : integer_phase;
    int32_t sum = phase ? 0 : (int32_t)samples[FILTER_RADIUS] * coefficients[FILTER_RADIUS];
    unsigned right = 2 * FILTER_RADIUS - phase;
    // The sum of absolute tap weights is below 65500 for both phases.
    for (unsigned left = 0; left < FILTER_RADIUS; ++left, --right) {
        sum += ((int32_t)samples[left] + samples[right]) * coefficients[left];
    }
    int32_t sample = (sum + (sum < 0 ? -16384 : 16384)) / 32768;
    if (sample < INT16_MIN) return INT16_MIN;
    if (sample > INT16_MAX) return INT16_MAX;
    return (int16_t)sample;
}

static size_t resampler_push(pcm_resampler_t *state, int16_t sample, int16_t *out)
{
    unsigned write = state->write;
    state->history[write] = state->history[write + PCM_TTS_HISTORY_SAMPLES] = sample;
    state->write = write + 1 == PCM_TTS_HISTORY_SAMPLES ? 0 : write + 1;
    size_t index = state->input_samples++;
    if (index < FILTER_RADIUS) return 0;

    // Produce samples at input positions 0, 1.5, 3, 4.5, and so on.
    unsigned phase = (index - FILTER_RADIUS) % 3;
    if (phase == 2) return 0;
    *out = filter_sample(state, phase);
    return 1;
}

size_t pcm_resample_24_to_16(pcm_resampler_t *state, const uint8_t *in, size_t bytes,
                             int16_t *out, size_t capacity)
{
    size_t input_samples = bytes / 2 + (bytes % 2 && state->has_partial);
    size_t needed = available_count(state->input_samples + input_samples) - available_count(state->input_samples);
    if (capacity < needed) return 0;
    size_t written = 0;
    size_t i = 0;
    if (state->has_partial && bytes) {
        int16_t sample = (int16_t)(state->partial | ((uint16_t)in[i++] << 8));
        state->has_partial = 0;
        written += resampler_push(state, sample, out + written);
    }
    for (; i + 1 < bytes; i += 2) {
        int16_t sample = (int16_t)(in[i] | ((uint16_t)in[i + 1] << 8));
        written += resampler_push(state, sample, out + written);
    }
    if (i < bytes) {
        state->partial = in[i];
        state->has_partial = 1;
    }
    return written;
}

size_t pcm_resampler_finish_16(pcm_resampler_t *state, int16_t out[PCM_TTS_TAIL_SAMPLES])
{
    if (!state->input_samples || state->has_partial) return 0;
    size_t written = 0;
    // Zero-pad only the lookahead. Total output still matches the input duration.
    for (unsigned i = 0; i < FILTER_RADIUS; ++i) {
        written += resampler_push(state, 0, out + written);
    }
    *state = (pcm_resampler_t){0};
    return written;
}
