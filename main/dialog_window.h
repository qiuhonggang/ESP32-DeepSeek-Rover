#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { DIALOG_WAIT_MS = 20000, DIALOG_TRIGGER_MS = 64, DIALOG_START_MS = 96, DIALOG_GAP_MS = 64,
       DIALOG_WAKE_ACK_MS = 320, DIALOG_WAKE_PENDING_LIMIT_MS = 544,
       DIALOG_WAKE_ACK_DRAIN_US = 128000 };

enum { VOICE_NOISE_FRAMES = 48, VOICE_NOISE_BINS = 256, VOICE_NOISE_BIN_RMS = 32 };
typedef struct { uint16_t rms; } speech_observation_t;
typedef struct { int rms; } speech_focus_t;

// Estimate the wake level from its stronger frames so pauses do not
// artificially lower the reference used for echo and room noise rejection.
static inline speech_focus_t speech_focus_select(const speech_observation_t *frames, unsigned count)
{
    int strongest = 0, total = 0, used = 0;
    for (unsigned i = 0; i < count; ++i)
        if (frames[i].rms > strongest) strongest = frames[i].rms;
    for (unsigned i = 0; i < count; ++i) {
        if (!frames[i].rms || frames[i].rms * 2 < strongest) continue;
        total += frames[i].rms;
        ++used;
    }
    return (speech_focus_t){.rms = used >= 2 ? total / used : 0};
}

static inline bool speech_focus_rejects(speech_focus_t focus, speech_observation_t voice, bool starting)
{
    return starting && voice.rms && 2 * voice.rms < focus.rms;
}

static inline bool speech_focus_quiet_tail(speech_focus_t focus, speech_observation_t voice, int quiet_ms)
{
    return quiet_ms >= 128 && voice.rms && 3 * voice.rms < focus.rms;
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
    if (noise->count == VOICE_NOISE_FRAMES) {
        unsigned oldest = noise->frames[noise->next];
        if (oldest == bin) {
            noise->next = (noise->next + 1) % VOICE_NOISE_FRAMES;
            return; // Same histogram and percentile.
        }
        --noise->bins[oldest];
    } else ++noise->count;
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
    int margin = noise->rms / 4;
    if (margin < 40) margin = 40;
    int floor = noise->rms + margin;
    return floor < 64 ? 64 : floor;
}

static inline bool voice_wake_signal_present(const voice_noise_t *noise, int rms)
{
    if (noise->count < 16) return rms >= 280;
    int margin = noise->rms / 8;
    if (margin < 24) margin = 24;
    return rms >= noise->rms + margin && rms >= 48;
}

static inline bool voice_sample_background(int *raised_ms, bool above_floor, int block_ms)
{
    // Keep a wake phrase out of the 48-frame noise histogram. A sustained
    // change (e.g. a fan starting) must still become the new baseline.
    if (!above_floor) *raised_ms = 0;
    else if (*raised_ms < 2000) *raised_ms += block_ms;
    return !above_floor || *raised_ms >= 2000;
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

// A short safety command has less headroom above motor noise than ordinary
// conversation. Only a VAD-positive stop probe may use this lower threshold.
static inline int voice_stop_gate(const voice_noise_t *noise, int configured)
{
    int margin = noise->rms / 16;
    if (margin < 40) margin = 40;
    int gate = noise->rms + margin;
    int minimum = configured * 3 / 4;
    if (minimum < 160) minimum = 160;
    return gate > minimum ? gate : minimum;
}

typedef struct {
    int voiced_ms, gap_ms;
} dialog_voice_t;

typedef struct {
    int64_t opens_us, expires_us;
    dialog_voice_t voice;
    uint16_t caller_frames, clear_frames;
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

static inline int dialog_trailing_quiet_ms(int previous, bool voiced, bool new_wake, int block_ms)
{
    // WakeNet may finish on a block that VAD calls quiet during a follow-up.
    // Only silence after that block counts towards acknowledging the new wake.
    return voiced || new_wake ? 0 : previous + block_ms;
}

// The VAD floor intentionally excludes speech. For a wake in a room with a
// TV or other talkers, measure the *occupied* room independently. Keep raw
// energy only, and skip the latest 1.1 s so the caller does not set the floor.
enum { ROOM_HISTORY = 144, ROOM_BIN = 64, ROOM_BINS = 48 };
typedef struct {
    uint16_t level[ROOM_HISTORY];
    unsigned next, count;
} dialog_room_t;

static inline void dialog_room_push(dialog_room_t *room, int rms)
{
    room->level[room->next] = rms;
    room->next = (room->next + 1) % ROOM_HISTORY;
    if (room->count < ROOM_HISTORY) ++room->count;
}

static inline int dialog_room_percentile(const dialog_room_t *room, unsigned block_ms, unsigned skip_ms,
                                         int fallback)
{
    if (!block_ms) return fallback;
    unsigned skip = (skip_ms + block_ms - 1) / block_ms;
    if (room->count < skip + 320 / block_ms) return fallback;
    unsigned n = room->count - skip;
    if (n > 1152 / block_ms) n = 1152 / block_ms;
    unsigned bins[ROOM_BINS] = {0};
    for (unsigned i = 0; i < n; ++i) {
        unsigned idx = (room->next + ROOM_HISTORY - 1 - skip - i) % ROOM_HISTORY;
        unsigned bin = room->level[idx] / ROOM_BIN;
        ++bins[bin < ROOM_BINS ? bin : ROOM_BINS - 1];
    }
    unsigned sum = 0;
    for (unsigned i = 0; i < ROOM_BINS; ++i) {
        sum += bins[i];
        if (sum * 4 >= n * 3) return (int)i * ROOM_BIN + ROOM_BIN / 2;
    }
    return fallback;
}

static inline int dialog_room_level(const dialog_room_t *room, unsigned block_ms, int fallback)
{
    return dialog_room_percentile(room, block_ms, 1100, fallback);
}

// Speech already present while the reply is buffering is a poor indicator
// of a new interruption. Exclude this onset and require a distinct new peak.
// This guard is for answers only, never the wake cue or post-answer listening.
static inline int dialog_barge_floor(int ambient, int configured, int caller)
{
    if (ambient < 224) return configured;
    int floor = ambient * 3;
    if (floor < caller * 3 / 4) floor = caller * 3 / 4;
    return floor > configured ? floor : configured;
}

static inline bool dialog_barge_ready(int ambient, int64_t elapsed_us)
{
    return ambient < 224 || elapsed_us >= 768000;
}

// Reject speech too soft relative to the caller and room.
static inline int dialog_caller_floor(speech_focus_t focus, int room)
{
    int relative = focus.rms / 3;
    int ambient = room + room / 3 + 16;
    return ambient > relative ? ambient : relative;
}

// Starting a new recording needs a clear rise over the room. Once the
// user is speaking, keep softer parts of the same utterance. In a quiet
// room the caller may follow a loud wake with a much softer question.
static inline bool dialog_followup_speech(speech_focus_t focus, speech_observation_t frame, int room,
                                          bool starting)
{
    int floor = dialog_caller_floor(focus, room);
    if (starting) {
        int rise = room * 8 / 4 + 24;
        int relative = room >= 128 ? focus.rms * 6 / 10 :
                                     focus.rms / 3;
        if (rise > floor) floor = rise;
        if (relative > floor) floor = relative;
    }
    return frame.rms >= floor;
}

// A person may call loudly and then ask a much softer question. Never
// require that question to match a fixed fraction of the wake volume.
// The fast path still accepts a clear onset. The slower path needs 160 ms
// of speech in the last 256 ms.
enum { DIALOG_SOFT_HISTORY_MS = 256, DIALOG_SOFT_START_MS = 160,
       DIALOG_FOLLOWUP_LEAD_MS = 288, DIALOG_ASR_TAIL_MS = 320 };

// The idle noise estimator rejects speech and can stay below a busy room
// for a long time. Use the lower fifth of recent raw levels for follow-ups.
// Exclude the first syllable when deciding whether to start a recording.
static inline int dialog_recent_floor(const dialog_room_t *room, unsigned block_ms,
                                      bool starting, int fallback)
{
    if (!block_ms) return fallback;
    unsigned skip = starting ? DIALOG_SOFT_HISTORY_MS / block_ms : 0;
    if (room->count <= skip) return fallback;
    unsigned n = room->count - skip;
    if (n * block_ms < 320) return fallback;
    if (n > 800 / block_ms) n = 800 / block_ms;
    uint8_t bins[64] = {0};
    for (unsigned i = 0; i < n; ++i) {
        unsigned idx = (room->next + ROOM_HISTORY - 1 - skip - i) % ROOM_HISTORY;
        unsigned bin = room->level[idx] / 16;
        ++bins[bin < 64 ? bin : 63];
    }
    unsigned sum = 0;
    for (unsigned i = 0; i < 64; ++i) {
        sum += bins[i];
        if (sum * 5 >= n) {
            int floor = i * 16;
            return floor > fallback ? floor : fallback;
        }
    }
    return fallback;
}

// Background chatter may exceed the quiet-room gate every few frames.
// Only use this test for endpoint timing. Never gate the PCM sent to ASR.
// Bound the floor by this question's level, not a louder earlier wake.
static inline bool dialog_extends_question(int rms, int peak, int recent_floor)
{
    int threshold = recent_floor * 7 / 4 + 16;
    // Sparse bursts leave the lower room percentile almost unchanged.
    // Compare them with the current question, bounding the effect of a pop.
    int relative = peak > 3072 ? 768 : peak / 4;
    if (threshold < relative) threshold = relative;
    if (threshold > peak / 2) threshold = peak / 2;
    return rms >= threshold;
}

// A follow-up may get quieter after a pause. A sustained soft syllable
// extends it too, but isolated 32–64 ms background bursts do not.
typedef struct {
    int quiet_ms, run_ms, quiet_room_ms, gap_ms, gaps;
    int previous_rms, speech_rms;
    uint16_t recent, prominent;
    int age_ms, dips;
    uint64_t near_history, voice_history;
} question_tail_t;

static inline void dialog_question_step(question_tail_t *tail, bool voice, bool clear,
                                        int level, int block_ms)
{
    tail->recent = (tail->recent << 1) | (unsigned)voice;
    tail->run_ms = voice ? tail->run_ms + block_ms : 0;
    // Establish the question's own level from adjacent speech frames.
    // Neither an isolated pop nor a louder earlier wake sets this reference.
    int paired = level < tail->previous_rms ? level : tail->previous_rms;
    if (voice && paired > tail->speech_rms) tail->speech_rms = paired;
    tail->previous_rms = voice ? level : 0;
    int near = tail->speech_rms * 3 / 5;
    if (near > 1600) near = 1600;
    tail->prominent = (tail->prominent << 1) | (unsigned)(voice && level >= near);
    // Keep weak words separated by short consonant gaps. Both frame sizes
    // cover the same 256 ms lookback.
    unsigned mask = block_ms == 32 ? 0xff : 0xffff;
    bool sustained = __builtin_popcount(tail->recent & mask) * block_ms >= 128;
    bool resumed = clear && (tail->quiet_ms < 128 || tail->run_ms >= 64);
    if (voice && (sustained || resumed)) tail->quiet_ms = 0;
    else tail->quiet_ms += block_ms;

    // In chatter the VAD can stay active about half the time. Look for
    // another distinct syllable, or sustained quieter speech. In quiet
    // rooms retain the more permissive path even for broken-up soft words.
    // A TV or second talker can alternate loud syllables and pauses.
    // A single loud pair must not erase an entire second of pause evidence.
    tail->age_ms += block_ms;
    bool nearby = voice && level >= near;
    tail->near_history = (tail->near_history << 1) | (unsigned)nearby;
    tail->voice_history = (tail->voice_history << 1) | (unsigned)voice;
    bool distinct = __builtin_popcount(tail->prominent & mask) * block_ms >= 64;
    bool steady = __builtin_popcount(tail->recent & mask) * block_ms >= 224;
    tail->gap_ms = voice ? 0 : tail->gap_ms + block_ms;
    if (tail->gap_ms == 128) ++tail->dips;
    if (distinct || steady) tail->quiet_room_ms = tail->gaps = 0;
    else {
        tail->quiet_room_ms += block_ms;
        if (tail->gap_ms == 96) ++tail->gaps;
    }
}

static inline bool dialog_chatter_endpoint(const question_tail_t *tail, int ambient)
{
    // The room can get busy after the wake. Require repeated gaps then,
    // so a softer continuous word never hits a fixed utterance deadline.
    return tail->quiet_room_ms >= 800 && tail->gap_ms >= 64 &&
           (ambient >= 224 || tail->gaps >= 2);
}

static inline bool dialog_busy_pause(const question_tail_t *tail, int block_ms)
{
    // Use only on non-driving cloud questions after a real pause. A
    // continuous voice or a single pause in softer speech stays open.
    if (tail->age_ms < 1536 || tail->speech_rms < 480 || tail->dips < 3 ||
        tail->gap_ms < 128) return false;
    uint64_t mask = block_ms == 32 ? UINT32_MAX : UINT64_MAX;
    int near_ms = __builtin_popcountll(tail->near_history & mask) * block_ms;
    int voice_ms = __builtin_popcountll(tail->voice_history & mask) * block_ms;
    if (near_ms <= 128 && voice_ms <= 608) return true;
    return tail->age_ms >= 3008 && tail->gap_ms >= 224 &&
           near_ms <= 256 && voice_ms <= 576;
}

static inline int dialog_onset_noise(int recent, int ambient, int caller, int64_t elapsed_us)
{
    // Immediately after playback there is not yet a full second of fresh
    // room samples. Bridge that gap only in chatter, and cap it for soft calls.
    if (elapsed_us >= 1100000 || ambient < 224 || caller <= 0) return recent;
    int floor = ambient * 2 / 3;
    if (floor > caller / 5) floor = caller / 5;
    if (floor > 256) floor = 256;
    return recent > floor ? recent : floor;
}

static inline bool dialog_mono_caller(int rms, int noise, int gate, bool speech)
{
    return speech && rms >= gate && rms >= 2 * noise + 24;
}

static inline bool dialog_mono_syllable(int rms, int noise, int gate)
{
    return rms >= gate + gate / 4 && rms >= 3 * noise + 24;
}

static inline bool dialog_followup_step(dialog_window_t *w, int64_t now_us, bool eligible, bool strong,
                                        bool caller, bool clear, int block_ms, bool *soft)
{
    *soft = false;
    if (!eligible || now_us < w->opens_us || now_us >= w->expires_us) w->caller_frames = w->clear_frames = 0;
    else {
        unsigned frames = DIALOG_SOFT_HISTORY_MS / block_ms;
        if (frames > 16) frames = 16;
        unsigned mask = (1u << frames) - 1;
        w->caller_frames = ((w->caller_frames << 1) | (unsigned)caller) & mask;
        w->clear_frames = ((w->clear_frames << 1) | (unsigned)(caller && clear)) & mask;
    }
    if (dialog_wait_step(w, now_us, eligible, strong, block_ms)) return true;
    if (!caller || __builtin_popcount(w->caller_frames) * block_ms < DIALOG_SOFT_START_MS ||
        __builtin_popcount(w->clear_frames) * block_ms < 64) return false;
    *soft = true;
    *w = (dialog_window_t){0};
    return true;
}

// A single burst in the trailing silence must not extend a question by
// another full timeout. PCM is still retained across the pause.
static inline bool dialog_resume_voice(int quiet_ms, bool voiced, bool *pending)
{
    bool accepted = voiced && (quiet_ms < 160 || *pending);
    *pending = voiced && !accepted;
    return accepted;
}

// Track speech after the keyword independently of recording VAD. The first
// 64 ms can belong to the wake syllable. All samples, including these, still
// go to the command decoder and ASR buffer from the start of the turn.
typedef struct {
    int elapsed_ms, run_ms, clear_ms, gap_ms, quiet_ms;
    bool continued;
} wake_tail_t;

typedef enum { WAKE_NO_SPEECH, WAKE_SOFT_SPEECH, WAKE_CLEAR_SPEECH } wake_evidence_t;

static inline wake_evidence_t dialog_wake_evidence(bool voiced, bool speech_like, bool above_floor,
                                                  speech_focus_t focus, speech_observation_t frame,
                                                  int room)
{
    if (!voiced && !(speech_like && above_floor)) return WAKE_NO_SPEECH;
    if (frame.rms < dialog_caller_floor(focus, room)) return WAKE_NO_SPEECH;
    if (voiced && frame.rms * 5 >= focus.rms * 2 && frame.rms * 2 >= room * 3)
        return WAKE_CLEAR_SPEECH;
    return above_floor ? WAKE_SOFT_SPEECH : WAKE_NO_SPEECH;
}

static inline void dialog_wake_step(wake_tail_t *tail, wake_evidence_t evidence, int block_ms)
{
    tail->elapsed_ms += block_ms;
    tail->quiet_ms += block_ms;
    if (tail->elapsed_ms <= 64) return;
    if (evidence == WAKE_NO_SPEECH) {
        // Tolerate one short gap inside a syllable, never join isolated hits.
        tail->gap_ms += block_ms;
        if (tail->run_ms < 64 || tail->gap_ms > block_ms)
            tail->run_ms = tail->clear_ms = tail->gap_ms = 0;
        return;
    }
    tail->run_ms += block_ms;
    if (evidence == WAKE_CLEAR_SPEECH) tail->clear_ms += block_ms;
    // WakeNet can fire before the final “智” has finished. Require
    // evidence beyond that tail, without discarding any of its PCM.
    if (tail->elapsed_ms >= 256 &&
        ((tail->run_ms >= 160 && tail->clear_ms >= 96) || tail->run_ms >= 192))
        tail->continued = true;
    if (tail->continued && tail->run_ms >= 64) tail->quiet_ms = 0;
}

static inline bool dialog_wake_ack_due(const wake_tail_t *tail)
{
    // Allow a real word beginning at the boundary to complete its onset.
    // Repeated speculative onsets cannot move the deadline indefinitely.
    return !tail->continued && tail->elapsed_ms >= DIALOG_WAKE_ACK_MS &&
           (!tail->run_ms || tail->elapsed_ms >= DIALOG_WAKE_PENDING_LIMIT_MS);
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

// Only compact, unambiguous utterances bypass transcription. Some MN7
// results have no unconstrained string, so demand a stronger graph then.
static inline bool dialog_local_move(int score, int body_ms, int syllables, int tail_ms,
                                     bool raw_match, bool bare_forward)
{
    if (!dialog_motion_confirmed(score, body_ms, syllables) ||
        body_ms < 128 || body_ms > 180 + 260 * syllables || tail_ms > 64) return false;
    // “前景” competes with “前进”. A local hit needs a wider safety margin.
    if (bare_forward) return score >= (raw_match ? 70 : 85);
    return score >= (raw_match ? 50 : 70);
}

static inline bool dialog_forward_corroboration(int score, int body_ms, int tail_ms)
{
    if (tail_ms > 96) return false;
    // The full, exact ASR command is checked separately. For a strong
    // acoustic match, silence or a late VAD endpoint adds no spoken content.
    return body_ms > 0 && (score >= 65 || dialog_motion_confirmed(score, body_ms, 2));
}
