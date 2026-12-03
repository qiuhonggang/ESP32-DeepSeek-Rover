#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { DIALOG_WAIT_MS = 8000, DIALOG_TRIGGER_MS = 64, DIALOG_START_MS = 96, DIALOG_GAP_MS = 64,
       DIALOG_WAKE_ACK_QUIET_MS = 480 };

enum { VOICE_NOISE_FRAMES = 48, VOICE_NOISE_BINS = 256, VOICE_NOISE_BIN_RMS = 32 };
enum { SPEECH_LAG_UNKNOWN = 127 };

typedef struct {
    uint16_t rms;
    int8_t lag;
} speech_observation_t;

// Separation can sleep in between utterances. WakeNet and stereo direction
// tracking continue to receive their original samples in that interval.
enum { ARRAY_SPEECH_HOLD_MS = 640 };
static inline bool array_speech_needed(int *hold_ms, int block_ms, bool listening, bool speech)
{
    if (listening || speech) *hold_ms = ARRAY_SPEECH_HOLD_MS;
    if (*hold_ms <= 0) return false;
    *hold_ms -= block_ms;
    return true;
}

typedef struct {
    int rms, lag;
    bool located;
} speech_focus_t;

// Recent, located speech from a single turn. A pause between speakers must
// not turn two unrelated fragments into one confidently located command.
typedef struct {
    uint32_t turn;
    int64_t last_us;
    int8_t lag[16];
    unsigned used, next;
} speech_bearing_t;

static inline void speech_bearing_add(speech_bearing_t *b, uint32_t turn, int64_t now, int lag)
{
    if (lag == SPEECH_LAG_UNKNOWN) return;
    if (b->turn != turn || now - b->last_us > 400000) *b = (speech_bearing_t){.turn = turn};
    b->last_us = now;
    b->lag[b->next] = lag;
    b->next = (b->next + 1) % sizeof(b->lag);
    if (b->used < sizeof(b->lag)) ++b->used;
}

static inline int speech_bearing_lag(const speech_bearing_t *b, uint32_t turn, int64_t speech_end,
                                     int corroborating_lag)
{
    if (b->turn != turn || b->used < 2 || speech_end - b->last_us > 650000) return SPEECH_LAG_UNKNOWN;
    unsigned left = 0, right = 0, center = 0, near_center = 0;
    for (unsigned i = 0; i < b->used; ++i) {
        int lag = b->lag[i];
        if (lag > 0) ++left;
        else if (lag < 0) ++right;
        else ++center;
        if (lag >= -1 && lag <= 1) ++near_center;
    }
    int side = left > right && left > center ? 1 : right > left && right > center ? -1 : 0;
    unsigned count = side > 0 ? left : side < 0 ? right : center;
    if (b->used >= 4 && count * 5 >= b->used * 3) return side;
    // At 16 kHz a centered voice can wander one sample to either side.
    // Require actual zero-lag frames, not just a mixture of opposing voices.
    if (b->used >= 4 && near_center == b->used && center >= 2 && center * 3 >= b->used &&
        left && right) return 0;
    if (corroborating_lag != SPEECH_LAG_UNKNOWN && count == b->used &&
        side == ((corroborating_lag > 0) - (corroborating_lag < 0))) return side;
    return SPEECH_LAG_UNKNOWN;
}

static inline speech_focus_t speech_focus_select(const speech_observation_t *frames, unsigned count)
{
    unsigned usable = 0, best_count = 0;
    int measured = 0, total_rms = 0, strongest = 0, best_lag = 0;
    for (unsigned i = 0; i < count; ++i) {
        if (!frames[i].rms) continue;
        if (frames[i].rms > strongest) strongest = frames[i].rms;
    }
    for (unsigned i = 0; i < count; ++i) {
        if (!frames[i].rms || frames[i].rms * 2 < strongest) continue;
        ++measured;
        total_rms += frames[i].rms;
        if (frames[i].lag == SPEECH_LAG_UNKNOWN) continue;
        ++usable;
        unsigned supporting = 0;
        for (unsigned j = 0; j < count; ++j) {
            if (!frames[j].rms || frames[j].rms * 2 < strongest) continue;
            int delta = frames[j].lag - frames[i].lag;
            if (delta >= -1 && delta <= 1) ++supporting;
        }
        if (supporting > best_count) {
            best_count = supporting;
            best_lag = frames[i].lag;
        }
    }
    return (speech_focus_t){.rms = measured >= 2 ? total_rms / measured : 0, .lag = best_lag,
                            .located = best_count >= 4 && best_count * 5 >= usable * 3};
}

static inline bool speech_focus_rejects(speech_focus_t focus, speech_observation_t voice, bool starting)
{
    if (!focus.rms || !voice.rms) return false;
    if (focus.located && voice.lag != SPEECH_LAG_UNKNOWN) {
        if (voice.lag < focus.lag - 1 || voice.lag > focus.lag + 1) return true;
        return starting && 5 * voice.rms < 2 * focus.rms;
    }
    // Uncertain direction during an utterance includes unvoiced consonants.
    // Apply the relative range check only when opening another recording.
    return starting && 2 * voice.rms < focus.rms;
}

static inline bool speech_focus_quiet_tail(speech_focus_t focus, speech_observation_t voice, int quiet_ms)
{
    if (!focus.rms || !voice.rms || quiet_ms < 128) return false;
    // Close speech can contain weak consonants. Only treat a much quieter
    // onset as part of the pause after a gap, without removing it from PCM.
    bool same_direction = focus.located && voice.lag != SPEECH_LAG_UNKNOWN &&
        voice.lag >= focus.lag - 1 && voice.lag <= focus.lag + 1;
    return (same_direction ? 5 : 3) * voice.rms < focus.rms;
}

typedef struct {
    uint8_t frames[VOICE_NOISE_FRAMES], bins[VOICE_NOISE_BINS];
    unsigned count, next;
    int rms;
} voice_noise_t;

static inline void voice_noise_sample(voice_noise_t *noise, int rms)
{
    unsigned bin = rms / VOICE_NOISE_BIN_RMS;
    if (bin >= VOICE_NOISE_BINS) bin = VOICE_NOISE_BINS - 1;
    if (noise->count == VOICE_NOISE_FRAMES) --noise->bins[noise->frames[noise->next]];
    else ++noise->count;
    noise->frames[noise->next] = bin;
    noise->next = (noise->next + 1) % VOICE_NOISE_FRAMES;
    ++noise->bins[bin];
    if (noise->count < 16) return;
    unsigned limit = (noise->count * 2 + 4) / 5;
    unsigned total = 0;
    for (unsigned i = 0; i < VOICE_NOISE_BINS; ++i) {
        total += noise->bins[i];
        if (total >= limit) {
            noise->rms = (int)i * VOICE_NOISE_BIN_RMS + VOICE_NOISE_BIN_RMS / 2;
            break;
        }
    }
}

static inline int voice_noise_gate(const voice_noise_t *noise, int configured)
{
    int margin = noise->rms * 2 / 3;
    if (margin < 200) margin = 200;
    int threshold = noise->rms + margin;
    return threshold > configured ? threshold : configured;
}

static inline int voice_wake_gain_floor(const voice_noise_t *noise)
{
    if (noise->count < 16) return 280;
    int floor = noise->rms + 96;
    if (floor < 144) return 144;
    return floor < 280 ? floor : 280;
}

static inline int voice_capture_gate(const voice_noise_t *noise, int configured, int focus_rms)
{
    // A verified, quiet wake can lower the configured gate for the same turn.
    // The measured room noise still sets the minimum level.
    if (focus_rms > 0 && 3 * focus_rms / 4 < configured) configured = 3 * focus_rms / 4;
    int margin = noise->rms / 5;
    int minimum_margin = focus_rms > 0 && focus_rms < 280 && noise->count >= 16 ? 48 : 110;
    if (margin < minimum_margin) margin = minimum_margin;
    int threshold = noise->rms + margin;
    return threshold > configured ? threshold : configured;
}

typedef struct {
    int voiced_ms, gap_ms;
} dialog_voice_t;

typedef struct {
    int64_t opens_us, expires_us;
    dialog_voice_t voice;
} dialog_window_t;

static inline bool dialog_voice_step(dialog_voice_t *voice, bool eligible, bool voiced, int block_ms,
                                     int trigger_ms)
{
    if (!eligible) {
        *voice = (dialog_voice_t){0};
    } else if (voiced) {
        voice->voiced_ms += block_ms;
        voice->gap_ms = 0;
    } else if (voice->voiced_ms && (voice->gap_ms += block_ms) > DIALOG_GAP_MS) {
        *voice = (dialog_voice_t){0};
    }
    return voice->voiced_ms >= trigger_ms;
}

static inline bool dialog_wait_step(dialog_window_t *window, int64_t now_us, bool eligible,
                                    bool voiced, int block_ms)
{
    if (!window->expires_us || now_us >= window->expires_us) {
        *window = (dialog_window_t){0};
        return false;
    }
    if (!dialog_voice_step(&window->voice, now_us >= window->opens_us && eligible, voiced, block_ms, DIALOG_START_MS)) return false;
    *window = (dialog_window_t){0};
    return true;
}

static inline bool dialog_rewake_only(bool heard_wake, int body_ms, bool recognized)
{
    // WakeNet can report while the final syllable is still audible. A short
    // tail can open the follow-up window. Sparse VAD hits in a longer clip
    // can still be a quiet command, so leave that recording to ASR.
    return heard_wake && !recognized && body_ms <= 160;
}

static inline int dialog_trailing_quiet_ms(int previous, bool voiced, bool new_wake, int block_ms)
{
    // WakeNet may finish on a block that VAD calls quiet during a follow-up.
    // Only silence after that block counts towards acknowledging the new wake.
    return voiced || new_wake ? 0 : previous + block_ms;
}

static inline int dialog_capture_silence_ms(bool heard_wake, int voiced_ms, bool recognized)
{
    if (voiced_ms < DIALOG_TRIGGER_MS) return 2200;
    // WakeNet often reports before the final syllable has ended. A brief
    // voice tail at that point is not enough to switch to the short timeout.
    if (heard_wake && voiced_ms < 384 && !recognized) return 1120;
    return 520;
}

static inline bool dialog_motion_confirmed(int score, int body_ms, int syllables)
{
    // A compact match at low confidence can still be a similar-sounding
    // word, such as 前景. Let speech recognition handle that recording.
    return score >= 35 && body_ms > 0 && syllables >= 2 && syllables <= 5 &&
           body_ms <= 420 + 220 * syllables;
}

static inline bool dialog_forward_needs_asr(int syllables, int body_ms, bool uploaded, bool raw_match)
{
    return syllables == 2 || (uploaded && (!raw_match || body_ms > 220 * syllables));
}

static inline bool dialog_forward_corroboration(int score, int body_ms, int tail_ms)
{
    if (tail_ms > 96) return false;
    // The full, exact ASR command is checked separately. For a strong
    // acoustic match, silence or a late VAD endpoint adds no spoken content.
    return body_ms > 0 && (score >= 65 || dialog_motion_confirmed(score, body_ms, 2));
}
