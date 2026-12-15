#include "robot.h"
#include <math.h>
#include <string.h>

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

// Measure the ends of the recording to avoid clipping faint consonants.
asr_window_t pcm_asr_window(const int16_t *pcm, size_t samples, int room_rms)
{
    const size_t frame = SAMPLE_RATE / 50;  // 20 ms
    asr_window_t window = {.end = samples};
    if (!pcm || samples < SAMPLE_RATE || room_rms <= 0 || room_rms > 96) return window;
    const size_t edge = SAMPLE_RATE / 10;
    int head = pcm_rms(pcm, edge), tail_floor = pcm_rms(pcm + samples - edge, edge);
    int floor = head < tail_floor ? head : tail_floor;
    if (floor > 96) return window;
    int background = floor > room_rms ? floor : room_rms;
    int strong = background * 6;
    if (strong < 200) strong = 200;
    // A faint first word can occupy the full leading edge while a louder final
    // word fills the other edge. Never let these raise the trim threshold above
    // the pre-utterance room estimate ("别 ... 往左走").
    int quiet_floor = floor < room_rms ? floor : room_rms;
    int quiet = quiet_floor + quiet_floor / 2 + 8;
    if (quiet > 96) quiet = 96;
    size_t first = samples, end = 0;
    unsigned strong_frames = 0;
    for (size_t i = 0; i < samples; i += frame) {
        size_t count = samples - i < frame ? samples - i : frame;
        int rms = pcm_rms(pcm + i, count);
        if (rms >= strong && count == frame) ++strong_frames;
        // A weak prefix may be a negation. Preserve pauses inside the sentence.
        if (rms > quiet) {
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

// Gentle downward expansion below the wake gain ramp. At most a quarter
// of a stationary noise floor is removed. Preserve short onsets and avoid
// a second boost in front of the model-specific, peak-limited gains.
void pcm_reduce_floor(int16_t *pcm, size_t count, int level, int noise_rms, unsigned *cut)
{
    if (noise_rms < 48 || level >= noise_rms + 8) {
        *cut = 0;
        return;
    }
    unsigned target = level <= noise_rms ? 64 : (unsigned)(noise_rms + 8 - level) * 8;
    unsigned current = *cut;
    for (size_t i = 0; i < count; ++i) {
        if (current < target) ++current;
        else if (current > target) --current;
        pcm[i] = (int32_t)pcm[i] * (256 - (int)current) / 256;
    }
    *cut = current;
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

static void raise_wake_level(int16_t *pcm, size_t count, int floor_rms, int level, bool supported)
{
    const int onset_gain_q8 = 640;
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
    // Keep the original noise ramp and peak limiter. Lift softer syllables
    // only when a preceding frame also cleared the learned wake floor.
    if (supported && level > floor_rms - 16) {
        int rise = level - (floor_rms - 16);
        if (rise > 48) rise = 48;
        limit += (8 * 256 - limit) * rise / 48;
    }
    raise_pcm_level(pcm, count, level, limit);
}

// Follow-up VAD retains its original gain, independent of WakeNet context.
void pcm_raise_wake(int16_t *pcm, size_t count, int floor_rms)
{
    raise_wake_level(pcm, count, floor_rms, pcm_rms(pcm, count), false);
}

void pcm_raise_keyword(int16_t *pcm, size_t count, int floor_rms, unsigned *recent)
{
    int level = pcm_rms(pcm, count);
    bool quiet_room = floor_rms >= 64 && floor_rms <= 168;
    raise_wake_level(pcm, count, floor_rms, level, quiet_room && *recent);
    // Bridge short consonant gaps without holding extra gain over long silences.
    if (!quiet_room) *recent = 0;
    else if (level >= floor_rms) *recent = 96 * (SAMPLE_RATE / 1000);
    else *recent = *recent > count ? *recent - count : 0;
}
