#pragma once
#include <stdbool.h>

enum {
    BARGE_VOICE_START_MS = 160,
    BARGE_VOICE_GAPS_MS = 64,
    BARGE_VOICE_CONFIRM_MS = 96,
    BARGE_ECHO_SETTLE_MS = 96,
    BARGE_RENDER_QUIET_MS = 80,
    BARGE_CHECK_LIMIT_MS = 352,
    BARGE_ECHO_LEARN_MS = 128,
    BARGE_QUIET_REJECT_MS = 64,
};

typedef struct {
    bool wake_reply;
    int echo_rms, playback_rms, started_ms, candidate_ms, candidate_gaps_ms, candidate_peak;
    int silence_ms, render_quiet_ms, confirmed_ms, silent_mic_ms, retry_ms;
} barge_in_t;

static inline void barge_in_reference(barge_in_t *state, int rms, int block_ms)
{
    // Retain recent render peaks across quiet gaps and a brief echo tail.
    int decay = state->playback_rms * 3 / 4;
    state->playback_rms = rms > decay ? rms : decay;
    state->render_quiet_ms = state->silence_ms && rms < 12 ? state->render_quiet_ms + block_ms : 0;
}

static inline bool barge_in_near_mic(const barge_in_t *state)
{
    // Up to 96 ms can already be queued to TX. A soft wake-reply probe
    // must hear near-end speech after the queued audio and acoustic tail.
    if (state->wake_reply) return state->silence_ms >= 216 && state->render_quiet_ms >= 120;
    return state->silence_ms >= BARGE_ECHO_SETTLE_MS && state->render_quiet_ms >= BARGE_RENDER_QUIET_MS;
}

static inline int barge_in_confirm_level(int threshold)
{
    return threshold - threshold / 3;
}

static inline bool barge_in_step(barge_in_t *state, int rms, bool speech, int threshold, int block_ms)
{
    if (state->silence_ms) {
        bool near = barge_in_near_mic(state);
        bool heard = near && speech && rms >= barge_in_confirm_level(threshold);
        state->confirmed_ms = heard ? state->confirmed_ms + block_ms : 0;
        state->silent_mic_ms = near && !heard ? state->silent_mic_ms + block_ms : 0;
        if (state->confirmed_ms >= BARGE_VOICE_CONFIRM_MS) return true;
        state->silence_ms += block_ms;
        if (state->silence_ms <= BARGE_CHECK_LIMIT_MS && state->silent_mic_ms < BARGE_QUIET_REJECT_MS) return false;
        state->silence_ms = state->render_quiet_ms = state->confirmed_ms = state->candidate_ms = 0;
        state->silent_mic_ms = state->candidate_gaps_ms = 0;
        if (state->candidate_peak > state->echo_rms) state->echo_rms = state->candidate_peak;
        state->candidate_peak = 0;
        state->retry_ms = state->wake_reply ? 384 : 1200;
        return false;
    }

    // Learn residual playback energy between speech candidates. A transient
    // alone must never end playback. Confirm it with the speaker paused.
    int echo_margin = state->echo_rms / 2 + threshold / 8;
    // After an explicit wake a soft AEC onset can pause its acknowledgement.
    // Only speech confirmed with the speaker quiet can start recognition.
    bool onset = state->wake_reply ? rms >= threshold :
        state->started_ms >= BARGE_ECHO_LEARN_MS && rms >= threshold + 2 * state->playback_rms &&
        rms >= state->echo_rms + echo_margin;
    bool candidate = state->retry_ms <= 0 && speech && onset;
    if (candidate) {
        state->candidate_ms += block_ms;
        if (rms > state->candidate_peak) state->candidate_peak = rms;
        if (state->candidate_ms >= (state->wake_reply ? 64 : BARGE_VOICE_START_MS)) {
            state->silence_ms = block_ms;
        }
    } else {
        if (state->started_ms < BARGE_ECHO_LEARN_MS) state->started_ms += block_ms;
        state->retry_ms -= state->retry_ms > 0 ? block_ms : 0;
        if (state->candidate_ms) {
            state->candidate_gaps_ms += block_ms;
            if (state->candidate_gaps_ms <= BARGE_VOICE_GAPS_MS) return false;
        }
        state->echo_rms = (state->echo_rms * 7 + rms) / 8;
        state->candidate_ms = state->candidate_gaps_ms = state->candidate_peak = 0;
    }
    return false;
}
