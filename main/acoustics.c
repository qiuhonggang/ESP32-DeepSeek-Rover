#include "robot.h"
#include <math.h>
#include <string.h>

int mic_bearing_degrees(float lag, int spacing_mm)
{
    if (spacing_mm <= 0) return 0;
    float lateral = lag * 343000.0f / (SAMPLE_RATE * spacing_mm);
    return (int)roundf(asinf(fminf(1.0f, fmaxf(-1.0f, lateral))) * 57.29578f);
}

static int32_t highpass_sample(pcm_highpass_t *filter, int16_t input)
{
    // A first-order high-pass at about 110 Hz at 16 kHz. Reject DC and low rumble.
    filter->filtered_q8 += ((int32_t)input - filter->previous) * 256 - filter->filtered_q8 / 24;
    filter->previous = input;
    return filter->filtered_q8 / 256;
}

static int16_t clamp_pcm(int32_t sample)
{
    if (sample > INT16_MAX) return INT16_MAX;
    if (sample < INT16_MIN) return INT16_MIN;
    return (int16_t)sample;
}

static int16_t limit_speaker_peak(int32_t sample)
{
    enum { KNEE = 28672, HEADROOM = INT16_MAX - KNEE };
    int32_t peak = sample < 0 ? -sample : sample;
    if (peak <= KNEE) return sample;
    // Compress only the loudest transients so 100% does not hard-clip after high-pass.
    int32_t excess = peak - KNEE;
    int32_t limited = KNEE + HEADROOM * excess / (HEADROOM + excess);
    return sample < 0 ? -limited : limited;
}

int16_t pcm_highpass(pcm_highpass_t *filter, int16_t input)
{
    return clamp_pcm(highpass_sample(filter, input));
}

static void speaker_release(speaker_output_t *state)
{
    if (!state->attack) return;
    state->tail = state->last;
    state->release = state->tail ? SPEAKER_FADE_SAMPLES : 0;
    state->attack = 0;
    state->filter = (pcm_highpass_t){0};
}

static int speaker_tail(speaker_output_t *state)
{
    if (!state->release) return 0;
    return state->tail * (int)--state->release / SPEAKER_FADE_SAMPLES;
}

void pcm_speaker_render(speaker_output_t *state, const int16_t *pcm, size_t samples,
                        size_t frames, bool starts, bool ends, int volume, int32_t *stereo)
{
    if (starts) speaker_release(state);
    int target_gain_q8 = volume * 256;
    size_t i = 0;
    for (; i < samples; ++i) {
        int step = target_gain_q8 - state->gain_q8;
        if (step > 200) step = 200;
        if (step < -200) step = -200;
        state->gain_q8 += step;
        unsigned fade = state->attack < SPEAKER_FADE_SAMPLES ? state->attack++ : SPEAKER_FADE_SAMPLES;
        size_t remaining = samples - i - 1;
        if (ends && remaining < fade) fade = remaining;
        // A transient after high-pass can exceed 16 bits and still fit after attenuation.
        int sample = highpass_sample(&state->filter, pcm[i]) * state->gain_q8 / 25600;
        state->last = limit_speaker_peak(sample * (int)fade / SPEAKER_FADE_SAMPLES + speaker_tail(state));
        stereo[2 * i] = stereo[2 * i + 1] = state->last * 65536;
    }
    if (i == frames) return;

    // Pause, underrun or manual stop can arrive after the previous block was sent.
    speaker_release(state);
    for (; i < frames && state->release; ++i) {
        state->last = speaker_tail(state);
        stereo[2 * i] = stereo[2 * i + 1] = state->last * 65536;
    }
    memset(stereo + 2 * i, 0, 2 * (frames - i) * sizeof(*stereo));
    state->gain_q8 = target_gain_q8;
}

int pcm_rms(const int16_t *pcm, size_t count)
{
    if (!count) return 0;
    int64_t power = 0;
    for (size_t i = 0; i < count; ++i) power += (int32_t)pcm[i] * pcm[i];
    return (int)sqrtf((float)power / count);
}

// Near-field speech often has a long, quiet lead from pre-roll. Estimate an
// edge floor on each channel independently. If both ends contain sound, keep it.
static int contiguous_rms(const void *context, size_t first, size_t count)
{
    return pcm_rms((const int16_t *)context + first, count);
}

static int edge_floor(pcm_rms_reader_t rms, const void *pcm, size_t samples)
{
    const size_t edge = SAMPLE_RATE / 10;
    int head = rms(pcm, 0, edge), tail = rms(pcm, samples - edge, edge);
    return head < tail ? head : tail;
}

asr_window_t pcm_asr_window_read(const int16_t *pcm, pcm_rms_reader_t other_rms, const void *other,
                                 size_t samples, int room_rms)
{
    const size_t frame = SAMPLE_RATE / 50;  // 20 ms
    asr_window_t window = {.end = samples};
    if (!pcm || samples < SAMPLE_RATE || room_rms <= 0 || room_rms > 96) return window;
    int floor = edge_floor(contiguous_rms, pcm, samples);
    int other_floor = other_rms ? edge_floor(other_rms, other, samples) : 0;
    if (floor > 96) return window;
    int background = floor > room_rms ? floor : room_rms;
    int strong = background * 6;
    if (strong < 200) strong = 200;
    int quiet = floor + floor / 2 + 8, other_quiet = other_floor + other_floor / 2 + 8;
    if (quiet > 96) quiet = 96;
    if (other_quiet > 96) other_quiet = 96;
    size_t first = samples, end = 0;
    unsigned strong_frames = 0;
    for (size_t i = 0; i < samples; i += frame) {
        size_t count = samples - i < frame ? samples - i : frame;
        int rms = pcm_rms(pcm + i, count);
        if (rms >= strong && count == frame) ++strong_frames;
        // Even a weak isolated prefix in the original mix protects the whole
        // interval through the final syllable, including any pauses inside it.
        if (rms > quiet || (other_rms && other_rms(other, i, count) > other_quiet)) {
            if (first == samples) first = i;
            end = i + count;
        }
    }
    if (strong_frames < 5 || !end) return window;
    window.clear_voice = true;
    const size_t lead = SAMPLE_RATE / 2, tail = SAMPLE_RATE * 2 / 5;
    window.first = first > lead ? first - lead : 0;
    window.end = samples - end > tail ? end + tail : samples;
    return window;
}

asr_window_t pcm_asr_window(const int16_t *pcm, const int16_t *other, size_t samples, int room_rms)
{
    return pcm_asr_window_read(pcm, other ? contiguous_rms : NULL, other, samples, room_rms);
}

static void raise_pcm_level(int16_t *pcm, size_t count, int level, int max_gain_q8)
{
    int gain = 1400 * 256 / level;
    if (gain > max_gain_q8) gain = max_gain_q8;
    int peak = 0;
    for (size_t i = 0; i < count; ++i) {
        int magnitude = pcm[i] < 0 ? -(int)pcm[i] : pcm[i];
        if (magnitude > peak) peak = magnitude;
    }
    if (peak && peak * gain > INT16_MAX * 256) gain = INT16_MAX * 256 / peak;
    if (gain <= 256) return;
    for (size_t i = 0; i < count; ++i) pcm[i] = (int32_t)pcm[i] * gain / 256;
}

void pcm_raise_quiet(int16_t *pcm, size_t count, int floor_rms, int max_gain_q8)
{
    int level = pcm_rms(pcm, count);
    if (level <= 0 || level < floor_rms || level >= 1400) return;
    raise_pcm_level(pcm, count, level, max_gain_q8);
}

void pcm_raise_wake(int16_t *pcm, size_t count, int floor_rms)
{
    const int onset_gain_q8 = 640;
    int level = pcm_rms(pcm, count);
    int transition = floor_rms / 4;
    if (transition > 32) transition = 32;
    int start = floor_rms - transition;
    if (level <= 0 || level <= start || level >= 1400) return;
    // Ramp into the boost around the noise-relative floor instead of applying
    // the full gain to an entire frame as soon as it crosses the threshold.
    int limit = onset_gain_q8;
    if (level < floor_rms) {
        limit = 256 + (onset_gain_q8 - 256) * (level - start) / transition;
    } else if (floor_rms > 0 && floor_rms < 280) {
        int excess = level - floor_rms;
        if (excess > floor_rms) excess = floor_rms;
        limit += (6 * 256 - onset_gain_q8) * excess / floor_rms;
    }
    raise_pcm_level(pcm, count, level, limit);
}

static bool estimate_mic_lag(const int16_t *left, const int16_t *right, int count, int spacing_mm,
                             bool for_wake_mix, int *lag_samples)
{
    // Positive lag means the sound reached the left microphone first.
    int max_lag = (spacing_mm * SAMPLE_RATE + 342999) / 343000;
    if (max_lag < 1 || count <= 2 * max_lag + 2) return false;
    float peak = -1.0f, unshifted = -1.0f;
    int peak_lag = 0;
    for (int lag = -max_lag; lag <= max_lag; ++lag) {
        float cross = 0, left_power = 0, right_power = 0;
        for (int i = max_lag + 1; i < count - max_lag; ++i) {
            int l = left[i] - left[i - 1];
            int r = right[i + lag] - right[i + lag - 1];
            cross += (float)l * r;
            left_power += (float)l * l;
            right_power += (float)r * r;
        }
        if (left_power < 10000 || right_power < 10000) continue;
        float score = cross / sqrtf(left_power * right_power);
        if (!lag) unshifted = score;
        if (score > peak) {
            peak = score;
            peak_lag = lag;
        }
    }
    if (for_wake_mix) {
        // Only move samples when there is strong evidence for a delay and
        // alignment is meaningfully better than mixing them as received.
        if (!peak_lag || peak < 0.70f || peak - unshifted < 0.18f) return false;
    } else if (peak < 0.42f) return false;
    *lag_samples = peak_lag;
    return true;
}

bool estimate_speech_lag(const int16_t *left, const int16_t *right, int count, int spacing_mm, int *lag_samples)
{
    return estimate_mic_lag(left, right, count, spacing_mm, false, lag_samples);
}

int estimate_wake_mix_lag(const int16_t *left, const int16_t *right, int count, int spacing_mm)
{
    // The wake path needs a small correlation window, even with 512-sample
    // capture blocks. Keep this extra work bounded on the real-time task.
    int samples = count < 192 ? count : 192;
    int offset = (count - samples) / 2;
    int lag = 0;
    if (!estimate_mic_lag(left + offset, right + offset, samples, spacing_mm, true, &lag) ||
        lag < -WAKE_MIX_MAX_LAG || lag > WAKE_MIX_MAX_LAG) return 0;
    return lag;
}

static int delayed_mic_sample(const int16_t *pcm, const int16_t *tail, size_t sample, unsigned delay)
{
    return sample >= delay ? pcm[sample - delay] : tail[WAKE_MIX_MAX_LAG + sample - delay];
}

static int wake_mix_sample(const wake_mix_t *state, const int16_t *left, const int16_t *right,
                           size_t sample, int lag)
{
    int l = lag > 0 ? delayed_mic_sample(left, state->left_tail, sample, lag) : left[sample];
    int r = lag < 0 ? delayed_mic_sample(right, state->right_tail, sample, -lag) : right[sample];
    return (l + r) / 2;
}

bool pcm_align_wake_mix(wake_mix_t *state, const int16_t *left, const int16_t *right,
                        size_t count, int lag, int16_t *output)
{
    if (count < WAKE_MIX_MAX_LAG) return false;
    if (lag < -WAKE_MIX_MAX_LAG || lag > WAKE_MIX_MAX_LAG) lag = 0;
    bool mixed = lag || state->lag;
    if (mixed) {
        enum { FADE = 16 };
        for (size_t i = 0; i < count; ++i) {
            int value = wake_mix_sample(state, left, right, i, lag);
            if (state->lag != lag && i < FADE) {
                int previous = wake_mix_sample(state, left, right, i, state->lag);
                int blend = (int)i + 1;
                value = (previous * (FADE - blend) + value * blend) / FADE;
            }
            output[i] = (int16_t)value;
        }
    }
    memcpy(state->left_tail, left + count - WAKE_MIX_MAX_LAG, sizeof(state->left_tail));
    memcpy(state->right_tail, right + count - WAKE_MIX_MAX_LAG, sizeof(state->right_tail));
    state->lag = lag;
    return mixed;
}

direction_t estimate_direction(const int16_t *left, const int16_t *right, int count, int spacing_mm)
{
    int lag;
    if (!estimate_speech_lag(left, right, count, spacing_mm, &lag)) return DIR_UNKNOWN;
    if (lag > 0) return DIR_LEFT;
    if (lag < 0) return DIR_RIGHT;
    return DIR_CENTER;
}

direction_t speech_direction(const unsigned votes[DIR_RIGHT + 1])
{
    unsigned total = 0;
    direction_t best = DIR_LEFT;
    for (direction_t direction = DIR_LEFT; direction <= DIR_RIGHT; ++direction) {
        total += votes[direction];
        if (votes[direction] > votes[best]) best = direction;
    }
    if (total < 4 || votes[best] * 5 < total * 3) return DIR_UNKNOWN;
    return best;
}
