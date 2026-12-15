#include "robot.h"
#include "crash_trace.h"
#include "reset_reason.h"
#include "barge_in.h"
#include "cloud.h"
#include "cues.h"
#include "dialog_window.h"
#include "nav.h"
#include "rover_control.h"
#include "speaker_tx.h"
#include "playback_buffer.h"
#include "esp_wn_models.h"
#include "model_path.h"
#include <math.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_attr.h"
#include "esp_aec.h"
#include "esp_heap_caps.h"
#include "esp_vad.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define PREROLL 9
#define WAKE_PREROLL_MS 960
#define WAKE_FOCUS_MS 720
#define EXPLICIT_WAKE_WAIT_MS 6000
#define MIN_CAPTURE_VOICE_MS DIALOG_TRIGGER_MS
#define CAPTURE_LIMIT_MS 11900
#define COMMAND_DRAIN_LIMIT_US 1500000
#define BARGE_PREROLL_LEAD_MS 64
#define BARGE_PREROLL_MS (BARGE_PREROLL_LEAD_MS + BARGE_VOICE_START_MS + BARGE_VOICE_GAPS_MS + BARGE_CHECK_LIMIT_MS)
#define TEST_TONE_ID UINT32_MAX
#define WAKE_CUE_ID (UINT32_MAX - 1)
#define TEST_TONE_SAMPLES (SAMPLE_RATE / 2)
#define PLAY_IDLE_US 8000000
#define ECHO_TAIL_US 250000
#define WAKE_CUE_TAIL_US 120000
#define WAKE_DRAIN_US 950000

const wake_option_t *audio_selected_wake(void)
{
    return &wake_options[wake_option_index(robot_config.wake_choice)];
}

static i2s_chan_handle_t rx, tx;
static aec_handle_t *aec;
static TaskHandle_t capture_worker;
static TaskHandle_t input_worker;
static QueueHandle_t mic_ready, mic_free;
static vad_handle_t vad;
static const esp_wn_iface_t *wake;
static model_iface_data_t *wake_model;
static int wake_frame, wake_used;
typedef enum { LISTEN_NONE, LISTEN_CONVERSATION, LISTEN_ASR_ONLY } listen_mode_t;
static listen_mode_t force_listen;
static uint32_t interrupted_id;
static int frame;
static bool initialized;
static atomic_bool local_commands_available;

bool audio_local_commands_ready(void)
{
    return atomic_load(&local_commands_available);
}
static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE reference_lock = portMUX_INITIALIZER_UNLOCKED;
static audio_status_t telemetry;
static uint32_t rx_at_ms, tx_at_ms;
static atomic_int volume;
static uint32_t turn_id;
static uint32_t next_id;
static bool dialog_active;
static dialog_window_t dialog_window;
static bool response_pending;
static unsigned reset_capture;
static struct {
    const uint8_t *clip;
    size_t read, length, start_samples;
    uint32_t id, wake_dialog_id, paused_id;
    int64_t first_rx, last_rx, buffer_since, longest_gap_us;
    size_t buffer_initial_samples;
    uint32_t generation, submitted_eof;
    unsigned tone_sample;
    bool active, ended, started, isolated, buffering, in_flight, cloud_stream;
} play;
static int16_t *play_pcm;
// Four completed frames implement the configured 0..3 frame AEC delay. The
// ISR owns one write slot. Capture can hold two retired slots across preemption.
enum { REF_HISTORY = 4, REF_SLOTS = REF_HISTORY + 3 };
static int16_t references[REF_SLOTS][MAX_FRAME];
static uint8_t reference_recent[REF_HISTORY] = {0, 1, 2, 3};
static unsigned reference_write = REF_HISTORY;
static unsigned reference_free = (1u << (REF_HISTORY + 1)) | (1u << (REF_HISTORY + 2));
static unsigned reference_pinned, reference_used;
static int speaker_pcm_peak;
static uint32_t tx_queue_overruns, rx_queue_overruns, tx_eof;
static unsigned tx_dma_depth, tx_dma_frames;
static unsigned preroll_capacity;
static int16_t *preroll;
static speech_observation_t *preroll_meta;
typedef struct {
    int16_t mic[MAX_FRAME], ref[MAX_FRAME];
    int peak;
    bool ok;
} mic_block_t;
// Five slots cover transient contention at the onset of streamed speech.
// The consumer processes the first available slot without a prefill.
enum { MIC_SLOTS = 5 };
// Task-side buffers. The I2S driver owns separate DMA buffers in internal RAM.
static struct {
    mic_block_t slots[MIC_SLOTS];
    int32_t rx[MAX_FRAME * 2], tx[MAX_FRAME * 2];
    int16_t wake[2048] __attribute__((aligned(16)));
    int16_t mono[MAX_FRAME] __attribute__((aligned(16)));
    int16_t reference[MAX_FRAME] __attribute__((aligned(16)));
    int16_t clean[MAX_FRAME] __attribute__((aligned(16)));
    int16_t outgoing[MAX_FRAME];
} *audio_buffers;
static speaker_output_t speaker_output;

audio_status_t audio_status(bool stack_usage)
{
    taskENTER_CRITICAL(&state_lock);
    audio_status_t copy = telemetry;
    bool workers_ready = initialized;
    int64_t now = esp_timer_get_time();
    copy.up_ms = (uint32_t)(now / 1000);
    copy.rx_age_ms = copy.up_ms - rx_at_ms;
    copy.tx_age_ms = copy.up_ms - tx_at_ms;
    int64_t remaining_us = now >= dialog_window.opens_us ? dialog_window.expires_us - now : 0;
    copy.followup_ms = remaining_us > 0 ? (int)((remaining_us + 999) / 1000) : 0;
    taskEXIT_CRITICAL(&state_lock);
    if (!copy.boot_reason) copy.boot_reason = reset_name(esp_reset_reason());
    taskENTER_CRITICAL(&reference_lock);
    copy.i2s_tx_queue_overruns = tx_queue_overruns;
    copy.i2s_rx_queue_overruns = rx_queue_overruns;
    copy.speaker_pcm_peak = speaker_pcm_peak;
    taskEXIT_CRITICAL(&reference_lock);
    copy.command_queue_overruns = voice_commands_overruns();
    if (stack_usage && workers_ready) {
        // IDF reports the smallest free stack in bytes since each task started.
        copy.capture_stack_free = uxTaskGetStackHighWaterMark(capture_worker);
    }
    return copy;
}

const char *playback_result_name(playback_result_t result)
{
    const char *names[] = {"none", "complete", "wake_word", "manual", "i2s_error", "timeout",
                           "network_lost", "cloud_error", "voice"};
    return names[result >= PLAYBACK_NONE && result <= PLAYBACK_VOICE ? result : PLAYBACK_NONE];
}

static bool send_event(uplink_type_t type, uint32_t id);

static void clear_play(playback_result_t result)
{
    if (play.active) {
        telemetry.playback_result = result;
        ++play.generation;
    }
    play.active = false;
    play.clip = NULL;
    play.length = 0;
    play.wake_dialog_id = 0;
    play.paused_id = 0;
    play.ended = false;
    play.started = false;
    play.in_flight = false;
    play.cloud_stream = false;
    telemetry.speaking = false;
}

static void interrupt_audio(playback_result_t result)
{
    taskENTER_CRITICAL(&state_lock);
    // Disconnection still cancels capture and incomplete cloud transfers.
    // Once all PCM has arrived, the output no longer needs the network.
    if (result == PLAYBACK_NETWORK_LOST && play.active && (play.ended || !play.cloud_stream) &&
        !telemetry.listening && force_listen == LISTEN_NONE) {
        play.paused_id = 0;
        taskEXIT_CRITICAL(&state_lock);
        return;
    }
    interrupted_id = turn_id;
    force_listen = LISTEN_NONE;
    clear_play(result);
    ++reset_capture;
    turn_id = 0;
    dialog_active = false;
    dialog_window = (dialog_window_t){0};
    response_pending = false;
    telemetry.listening = false;
    taskEXIT_CRITICAL(&state_lock);
}

void audio_interrupt(void)
{
    interrupt_audio(PLAYBACK_MANUAL);
}

void audio_network_lost(void)
{
    interrupt_audio(PLAYBACK_NETWORK_LOST);
}

bool audio_listen_once(bool asr_only)
{
    if (!network_ready()) return false;
    taskENTER_CRITICAL(&state_lock);
    bool accepted = initialized && !telemetry.listening && !force_listen;
    if (accepted) {
        if (!asr_only) force_listen = LISTEN_CONVERSATION;
        else force_listen = LISTEN_ASR_ONLY;
    }
    taskEXIT_CRITICAL(&state_lock);
    return accepted;
}

static uint32_t next_turn_locked(void)
{
    if (++next_id > INT32_MAX) next_id = 1;
    return next_id;
}

uint32_t audio_begin_debug_turn(void)
{
    taskENTER_CRITICAL(&state_lock);
    uint32_t id = 0;
    if (initialized && !telemetry.listening && !force_listen && !play.active) {
        id = turn_id = next_turn_locked();
        // A failed debug request must not inherit another turn's 'complete'.
        telemetry.playback_result = PLAYBACK_NONE;
        dialog_active = false;
        dialog_window = (dialog_window_t){0};
        response_pending = true;
    }
    taskEXIT_CRITICAL(&state_lock);
    return id;
}

void audio_cancel_turn(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    if (turn_id == id && id != 0) {
        turn_id = 0;
        dialog_active = false;
        dialog_window = (dialog_window_t){0};
        response_pending = false;
        ++reset_capture;
        telemetry.listening = false;
    }
    if (play.active && play.id == id) clear_play(PLAYBACK_CLOUD_ERROR);
    taskEXIT_CRITICAL(&state_lock);
}

void audio_end_dialog(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    if (id && turn_id == id) {
        dialog_active = false;
        dialog_window = (dialog_window_t){0};
        response_pending = false;
    }
    taskEXIT_CRITICAL(&state_lock);
}

static void open_dialog_window(int64_t now, int delay_us, bool after_wake)
{
    if (robot_config.wake_mode == VOICE_WAKE_EVERY_TURN && !after_wake) {
        dialog_window = (dialog_window_t){0};
        response_pending = false;
        return;
    }
    int64_t opens = now + delay_us;
    int wait_ms = robot_config.wake_mode == VOICE_WAKE_EVERY_TURN ? EXPLICIT_WAKE_WAIT_MS : DIALOG_WAIT_MS;
    dialog_window = (dialog_window_t){.opens_us = opens, .expires_us = opens + wait_ms * 1000};
    response_pending = false;
}

void audio_offer_followup(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    if (id && turn_id == id && dialog_active && !play.active && !telemetry.listening) {
        open_dialog_window(esp_timer_get_time(), ECHO_TAIL_US, false);
    }
    taskEXIT_CRITICAL(&state_lock);
}

void audio_recover_playback(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    if (id && turn_id == id && !telemetry.listening) {
        if (play.active && play.id == id) clear_play(PLAYBACK_CLOUD_ERROR);
        if (dialog_active && !play.active) open_dialog_window(esp_timer_get_time(), ECHO_TAIL_US, false);
    }
    taskEXIT_CRITICAL(&state_lock);
}

bool audio_prepare_playback_retry(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    bool retry = id && turn_id == id && !telemetry.listening && !force_listen &&
                 (!play.active || play.id == id) &&
                 !(play.id == id && telemetry.playback_result == PLAYBACK_I2S_ERROR);
    if (retry) {
        if (play.active) clear_play(PLAYBACK_CLOUD_ERROR);
        dialog_window = (dialog_window_t){0};
        response_pending = true;
    }
    taskEXIT_CRITICAL(&state_lock);
    return retry;
}

bool audio_turn_is_current(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    bool current = id && id == turn_id && !telemetry.listening;
    taskEXIT_CRITICAL(&state_lock);
    return current;
}

static bool begin_play(uint32_t id, bool isolated, size_t start_samples, bool cloud_stream, const atomic_bool *cancelled)
{
    taskENTER_CRITICAL(&state_lock);
    bool accepted = (!cancelled || !atomic_load(cancelled)) && initialized && !telemetry.listening && !force_listen && !play.active &&
                    (id == 0 || id == TEST_TONE_ID || id == WAKE_CUE_ID || id == turn_id);
    if (accepted) {
        play.id = id;
        play.read = play.length = 0;
        play.start_samples = start_samples;
        play.first_rx = play.buffer_since = play.longest_gap_us = 0;
        play.buffer_initial_samples = 0;
        play.tone_sample = 0;
        play.last_rx = esp_timer_get_time();
        play.active = true;
        play.started = false;
        play.isolated = isolated;
        play.cloud_stream = cloud_stream;
        play.ended = id == TEST_TONE_ID;
        play.buffering = id != TEST_TONE_ID;
    }
    taskEXIT_CRITICAL(&state_lock);
    return accepted;
}

bool audio_begin_play(uint32_t id, bool isolated)
{
    return begin_play(id, isolated, PLAY_START_SAMPLES, false, NULL);
}

bool audio_begin_cloud_play(uint32_t id, bool websocket, bool brief)
{
    size_t threshold = websocket ? STREAM_PLAY_START_SAMPLES : PLAY_START_SAMPLES;
    return begin_play(id, false, brief ? CLOUD_HOLD_SAMPLES : threshold, true, NULL);
}

void audio_release_short_hold(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    if (play.active && play.id == id && play.cloud_stream && !play.started &&
        play.start_samples == CLOUD_HOLD_SAMPLES)
        play.start_samples = STREAM_PLAY_START_SAMPLES;
    taskEXIT_CRITICAL(&state_lock);
}

bool audio_begin_local_play(uint32_t id, const atomic_bool *cancelled)
{
    return begin_play(id, false, LOCAL_PLAY_START_SAMPLES, false, cancelled);
}

bool audio_test_tone(void)
{
    return audio_begin_play(TEST_TONE_ID, true);
}

void audio_set_volume(int value)
{
    if (value < 0) value = 0;
    if (value > SPEAKER_MAX_VOLUME) value = SPEAKER_MAX_VOLUME;
    atomic_store(&volume, value);
}

int audio_volume(void)
{
    return atomic_load(&volume);
}

static size_t play_room_locked(uint32_t id)
{
    if (!play.active || play.id != id || play.ended) return 0;
    // Once cloud playback starts, let fast bursts fill the existing ring.
    // The startup watermark stays independent of the read-ahead capacity.
    bool prefetch = play.cloud_stream && play.started;
    size_t capacity = prefetch || play.start_samples == CLOUD_HOLD_SAMPLES ? PLAY_CAPACITY : SAMPLE_RATE * 2;
    return play.length < capacity ? capacity - play.length : 0;
}

size_t audio_play_room(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    size_t samples = play_room_locked(id);
    taskEXIT_CRITICAL(&state_lock);
    return samples;
}

static bool push_play(uint32_t id, const void *data, size_t size, const atomic_bool *cancelled)
{
    if (!size || size % 2 || size > MAX_WIRE_BYTES) return false;
    taskENTER_CRITICAL(&state_lock);
    size_t count = size / sizeof(int16_t);
    bool accepted = (!cancelled || !atomic_load(cancelled)) && count <= play_room_locked(id);
    if (accepted) {
        size_t start = (play.read + play.length) % PLAY_CAPACITY;
        size_t first = PLAY_CAPACITY - start;
        if (first > count) first = count;
        memcpy(play_pcm + start, data, first * 2);
        if (count > first) memcpy(play_pcm, (const uint8_t *)data + first * 2, (count - first) * 2);
        play.length += count;
        int64_t now = esp_timer_get_time();
        if (!play.first_rx) play.first_rx = play.buffer_since = now;
        if (play.buffering) {
            // A single network burst can arrive as many back-to-back PCM writes.
            if (!play.started && now - play.buffer_since < 32000)
                play.buffer_initial_samples = play.length;
            int64_t previous = play.last_rx > play.buffer_since ? play.last_rx : play.buffer_since;
            if (now - previous > play.longest_gap_us) play.longest_gap_us = now - previous;
        }
        play.last_rx = now;
    }
    taskEXIT_CRITICAL(&state_lock);
    return accepted;
}

bool audio_push_play(uint32_t id, const void *data, size_t size)
{
    return push_play(id, data, size, NULL);
}

bool audio_push_local_play(uint32_t id, const void *data, size_t size, const atomic_bool *cancelled)
{
    return push_play(id, data, size, cancelled);
}

void audio_end_play(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    if (play.active && play.id == id) play.ended = true;
    taskEXIT_CRITICAL(&state_lock);
}

#define CUE(key, file, text) \
    extern const uint8_t file##_start[] asm("_binary_" #file "_pcm_start"); \
    extern const uint8_t file##_end[] asm("_binary_" #file "_pcm_end");
#include "cues.def"
#undef CUE
static const struct { const uint8_t *start, *end; } clips[CUE_COUNT] = {
#define CUE(key, file, text) [CUE_##key] = {file##_start, file##_end},
#include "cues.def"
#undef CUE
};

static bool start_cue_locked(const uint8_t *start, const uint8_t *end)
{
    size_t bytes = end - start;
    bool accepted = initialized && !play.active && !telemetry.listening && !force_listen && bytes && bytes % 2 == 0;
    if (accepted) {
        play.clip = start;
        play.id = WAKE_CUE_ID;
        play.wake_dialog_id = 0;
        play.read = 0;
        play.length = bytes / sizeof(int16_t);
        play.first_rx = play.last_rx = esp_timer_get_time();
        play.cloud_stream = false;
        telemetry.playback_result = PLAYBACK_NONE;
        play.active = play.ended = play.isolated = true;
        play.started = play.buffering = false;
    }
    return accepted;
}

static bool reply_locked(uint32_t turn, cue_t cue)
{
    if (!turn || turn != turn_id || !audio_volume() || cue <= CUE_NONE || cue >= CUE_COUNT ||
        !start_cue_locked(clips[cue].start, clips[cue].end)) return false;
    // Read straight from flash. Use the ordinary turn ID for barge-in, TX
    // completion and follow-up timing, never the special wake-only window.
    play.id = turn;
    play.isolated = false;
    dialog_window = (dialog_window_t){0};
    response_pending = dialog_active;
    return true;
}

bool audio_reply(uint32_t turn, cue_t cue)
{
    taskENTER_CRITICAL(&state_lock);
    bool played = reply_locked(turn, cue);
    taskEXIT_CRITICAL(&state_lock);
    if (!played) audio_offer_followup(turn);
    return played;
}

void audio_navigation_result(uint32_t turn, cue_t cue)
{
    taskENTER_CRITICAL(&state_lock);
    // A late arrival must not interrupt a new question or revive a timed-out dialog.
    bool expired = !response_pending && dialog_window.expires_us <= esp_timer_get_time();
    if (!dialog_window.voice.voiced_ms && !dialog_window.caller_frames &&
        reply_locked(turn, cue) && expired) {
        dialog_active = response_pending = false;
    }
    taskEXIT_CRITICAL(&state_lock);
}

void audio_volume_preview(void)
{
    if (!audio_volume() || motion_status().moving || nav_continuous_active()) return;
    taskENTER_CRITICAL(&state_lock);
    if (!response_pending && dialog_window.expires_us <= esp_timer_get_time())
        start_cue_locked(clips[CUE_VOLUME].start, clips[CUE_VOLUME].end);
    taskEXIT_CRITICAL(&state_lock);
}

static bool wake_feedback_locked(void)
{
    unsigned clip = CUE_WAKE_1 + telemetry.wake_cue % (CUE_WAKE_4 - CUE_WAKE_1 + 1);
    if (!start_cue_locked(clips[clip].start, clips[clip].end)) return false;
    ++telemetry.wake_cue;
    return true;
}

bool audio_wake_feedback(void)
{
    taskENTER_CRITICAL(&state_lock);
    bool accepted = wake_feedback_locked();
    taskEXIT_CRITICAL(&state_lock);
    return accepted;
}

void audio_gamepad_paired(void)
{
    extern const uint8_t paired_start[] asm("_binary_gamepad_paired_pcm_start");
    extern const uint8_t paired_end[] asm("_binary_gamepad_paired_pcm_end");
    taskENTER_CRITICAL(&state_lock);
    if (audio_volume() && !force_listen && !response_pending && dialog_window.expires_us <= esp_timer_get_time())
        start_cue_locked(paired_start, paired_end);
    taskEXIT_CRITICAL(&state_lock);
}

bool audio_rewake_for_turn(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    bool accepted = initialized && id && turn_id == id && !play.active && !telemetry.listening && !force_listen;
    if (accepted) {
        dialog_active = true;
        dialog_window = (dialog_window_t){0};
        response_pending = false;
        bool played = audio_volume() && aec && wake_feedback_locked();
        if (played) {
            play.wake_dialog_id = id;
        } else {
            open_dialog_window(esp_timer_get_time(), 0, true);
        }
    }
    taskEXIT_CRITICAL(&state_lock);
    return accepted;
}

static bool send_event(uplink_type_t type, uint32_t id)
{
    uplink_t packet = {.type = type, .id = id};
    return cloud_uplink(&packet);
}

static bool send_pcm(uint32_t id, const int16_t *pcm)
{
    uplink_t packet = {.type = UP_AUDIO, .id = id, .bytes = (uint16_t)(2 * frame),
                       .pcm = pcm};
    return cloud_uplink(&packet);
}

// Called only by the TX ISR under reference_lock. Pinned slots may leave
// history while the capture task is preempted, but cannot become writable.
static void IRAM_ATTR publish_reference(void)
{
    reference_free |= 1u << reference_recent[3];
    reference_recent[3] = reference_recent[2];
    reference_recent[2] = reference_recent[1];
    reference_recent[1] = reference_recent[0];
    reference_recent[0] = reference_write;
    unsigned available = reference_free & ~reference_pinned;
    unsigned next = 0;
    while (!(available & (1u << next))) ++next;
    reference_free &= ~(1u << next);
    reference_write = next;
}

static bool IRAM_ATTR tx_complete(i2s_chan_handle_t handle, i2s_event_data_t *event, void *unused)
{
    (void)handle;
    (void)unused;
    const size_t sample_bytes = 2 * sizeof(int32_t);
    if (!event->dma_buf || event->size % sample_bytes) return false;
    const int32_t *samples = event->dma_buf;
    size_t count = event->size / sample_bytes;
    // IDF clears this descriptor after our callback. Preserve only the left
    // sample of the actual transmitted stereo data before returning it.
    while (count) {
        size_t take = frame - reference_used;
        if (take > count) take = count;
        int16_t *dst = references[reference_write] + reference_used;
        for (size_t i = 0; i < take; ++i) dst[i] = (int16_t)(samples[i * 2] >> 16);
        samples += take * 2;
        reference_used += take;
        count -= take;
        if (reference_used == (unsigned)frame) {
            reference_used = 0;
            portENTER_CRITICAL_ISR(&reference_lock);
            publish_reference();
            portEXIT_CRITICAL_ISR(&reference_lock);
        }
    }
    portENTER_CRITICAL_ISR(&reference_lock);
    ++tx_eof;
    portEXIT_CRITICAL_ISR(&reference_lock);
    return false;
}

// Capture is the only reader of PCM slots. Hold ownership across the copy and
// peak scan, so neither core has to hold a spinlock while accessing PSRAM.
static int read_reference(int16_t *delayed, unsigned delay)
{
    taskENTER_CRITICAL(&reference_lock);
    unsigned latest = reference_recent[0];
    unsigned back = reference_recent[delay < REF_HISTORY ? delay : 0];
    reference_pinned = (1u << latest) | (delayed ? 1u << back : 0);
    taskEXIT_CRITICAL(&reference_lock);
    if (delayed) memcpy(delayed, references[back], frame * sizeof(*delayed));
    int peak = 0;
    for (int i = 0; i < frame; ++i) {
        int sample = references[latest][i];
        int magnitude = sample < 0 ? -sample : sample;
        if (magnitude > peak) peak = magnitude;
    }
    taskENTER_CRITICAL(&reference_lock);
    reference_pinned = 0;
    speaker_pcm_peak = peak;
    taskEXIT_CRITICAL(&reference_lock);
    return peak;
}

static bool IRAM_ATTR tx_queue_overflow(i2s_chan_handle_t handle, i2s_event_data_t *event, void *unused)
{
    (void)handle;
    (void)event;
    (void)unused;
    portENTER_CRITICAL_ISR(&reference_lock);
    ++tx_queue_overruns;
    portEXIT_CRITICAL_ISR(&reference_lock);
    return false;
}

static bool IRAM_ATTR rx_queue_overflow(i2s_chan_handle_t handle, i2s_event_data_t *event, void *unused)
{
    (void)handle;
    (void)event;
    (void)unused;
    portENTER_CRITICAL_ISR(&reference_lock);
    ++rx_queue_overruns;
    portEXIT_CRITICAL_ISR(&reference_lock);
    return false;
}

static uint32_t completed_descriptors(void)
{
    taskENTER_CRITICAL(&reference_lock);
    uint32_t completed = tx_eof;
    taskEXIT_CRITICAL(&reference_lock);
    return completed;
}

typedef struct {
    uint32_t generation, first_turn;
    bool pcm, first_wake_reply;
} speaker_block_t;

static speaker_block_t fill_output(int64_t now)
{
    uint32_t completed = TEST_TONE_ID;
    bool drained = false;
    unsigned tone = 0;
    size_t samples = 0;
    bool starts = false, ends = false, tone_active = false;
    uint32_t eof = completed_descriptors();
    speaker_block_t block = {0};
    // A producer can close a stream after its last full PCM block was
    // submitted. The renderer then emits the release on the next silent block.
    bool release_pending = speaker_output.release || (speaker_output.attack && speaker_output.last);
    taskENTER_CRITICAL(&state_lock);
    // A voice check temporarily outputs silence and keeps the queued PCM intact.
    if (play.active && (!play.paused_id || play.id != play.paused_id)) {
        bool finished = play.ended && !play.length && !play.in_flight &&
            (!play.started || (!release_pending && speaker_dma_drained(eof, play.submitted_eof, tx_dma_depth)));
        // Flash can still be generating text while the cloud PCM queue is empty.
        // The network producer owns the stall timeout for that stream.
        bool timed_out = !play.cloud_stream && now - play.last_rx > PLAY_IDLE_US;
        if (play.id != TEST_TONE_ID && !play.ended && play.started &&
            !play.buffering && play.length < (size_t)frame) {
            play.buffering = true;
            play.buffer_since = now;
            play.longest_gap_us = 0;
            play.buffer_initial_samples = play.length;
            ++telemetry.playback_underruns;
        }
        if (play.buffering) {
            int64_t last_gap = now - (play.last_rx > play.buffer_since ? play.last_rx : play.buffer_since);
            int64_t longest = play.longest_gap_us > last_gap ? play.longest_gap_us : last_gap;
            size_t target = playback_buffer_target(play.start_samples, play.started,
                play.length, play.buffer_initial_samples, now - play.buffer_since, longest);
            if (play.ended || play.length >= target) play.buffering = false;
        }
        if (play.id == TEST_TONE_ID && play.tone_sample < TEST_TONE_SAMPLES) {
            tone_active = true;
            tone = play.tone_sample;
            samples = TEST_TONE_SAMPLES - tone;
            if (samples > (size_t)frame) samples = frame;
            play.tone_sample += samples;
            starts = !play.started;
            ends = play.tone_sample == TEST_TONE_SAMPLES;
            play.started = true;
        } else if (play.length && !play.buffering) {
            samples = play.length < (size_t)frame ? play.length : (size_t)frame;
            size_t first = play.clip ? samples : PLAY_CAPACITY - play.read;
            if (first > samples) first = samples;
            const uint8_t *pcm = play.clip ? play.clip : (const uint8_t *)play_pcm;
            memcpy(audio_buffers->outgoing, pcm + play.read * sizeof(int16_t), first * sizeof(int16_t));
            if (samples > first) {
                memcpy(audio_buffers->outgoing + first, pcm, (samples - first) * sizeof(int16_t));
            }
            play.length -= samples;
            play.read = play.clip ? play.read + samples : (play.read + samples) % PLAY_CAPACITY;
            starts = !play.started;
            ends = play.ended && !play.length;
            if (!play.started) {
                if (play.id != WAKE_CUE_ID) block.first_turn = play.id;
                else block.first_wake_reply = play.wake_dialog_id != 0;
            }
            play.started = true;
        } else if (finished || timed_out) {
            completed = play.id;
            drained = finished;
            if ((drained || play.clip) && dialog_active) {
                if (completed == WAKE_CUE_ID && play.wake_dialog_id && play.wake_dialog_id == turn_id) {
                    open_dialog_window(now, WAKE_CUE_TAIL_US, true);
                } else if (!play.isolated && completed && completed == turn_id) {
                    open_dialog_window(now, ECHO_TAIL_US, false);
                }
            }
            clear_play(drained ? PLAYBACK_COMPLETE : PLAYBACK_TIMEOUT);
        }
    }
    if (play.active && play.started && (samples || release_pending)) {
        block.pcm = play.in_flight = true;
        block.generation = play.generation;
    }
    telemetry.speaking = play.active && play.started;
    taskEXIT_CRITICAL(&state_lock);

    if (completed != TEST_TONE_ID && completed != WAKE_CUE_ID) {
        send_event(drained ? UP_PLAY_DONE : UP_PLAY_ABORT, completed);
    }
    if (tone_active) {
        // One 500 Hz sine cycle at 16 kHz; harmonics in a triangular test signal sound buzzy.
        static const int16_t cycle[32] = {
            0, 874, 1714, 2489, 3168, 3725, 4139, 4394, 4480, 4394, 4139, 3725, 3168, 2489, 1714, 874,
            0, -874, -1714, -2489, -3168, -3725, -4139, -4394, -4480, -4394, -4139, -3725, -3168, -2489, -1714, -874,
        };
        for (size_t i = 0; i < samples; ++i) {
            audio_buffers->outgoing[i] = cycle[(tone + i) % 32];
        }
    }
    pcm_speaker_render(&speaker_output, audio_buffers->outgoing, samples, frame,
                       starts, ends, audio_volume(), audio_buffers->tx);
    return block;
}

static int16_t mic_sample(int32_t value)
{
    int32_t sample = value >> 14;
    if (sample > INT16_MAX) return INT16_MAX;
    if (sample < INT16_MIN) return INT16_MIN;
    return (int16_t)sample;
}

static int16_t capture_right(const int32_t *pair)
{
    return mic_sample(pair[1]);
}

// Keep RX draining even while WakeNet is computing. Pair each frame with
// the TX history at receive time. Only pointers cross the RTOS queues.
static void input_task(void *unused)
{
    (void)unused;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    size_t wanted = frame * 2 * sizeof(int32_t);
    while (true) {
        size_t bytes = 0;
        bool ok = i2s_channel_read(rx, audio_buffers->rx, wanted, &bytes, 100) == ESP_OK && bytes == wanted;
        mic_block_t *slot;
        if (!ok || !uxQueueMessagesWaiting(mic_free)) {
            // Do not let a late recognizer act on a discontinuous phrase.
            // The consumer may own one slot and must be allowed to finish it.
            while (xQueueReceive(mic_ready, &slot, 0) == pdTRUE) {
                xQueueSend(mic_free, &slot, 0);
            }
            if (ok) {
                taskENTER_CRITICAL(&reference_lock);
                ++rx_queue_overruns;
                taskEXIT_CRITICAL(&reference_lock);
            }
        }
        if (xQueueReceive(mic_free, &slot, portMAX_DELAY) != pdTRUE) continue;
        slot->ok = ok;
        if (ok) {
            slot->peak = read_reference(aec ? slot->ref : NULL, (unsigned)robot_config.ref_delay);
            for (int i = 0; i < frame; ++i)
                slot->mic[i] = capture_right(audio_buffers->rx + 2 * i);
        }
        xQueueSend(mic_ready, &slot, 0);
        if (!ok) vTaskDelay(1);
    }
}

static bool next_input(int *peak)
{
    mic_block_t *slot;
    if (xQueueReceive(mic_ready, &slot, portMAX_DELAY) != pdTRUE) return false;
    bool ok = slot->ok;
    if (ok) {
        *peak = slot->peak;
        memcpy(audio_buffers->mono, slot->mic, frame * sizeof(int16_t));
        if (aec) memcpy(audio_buffers->reference, slot->ref, frame * sizeof(int16_t));
    }
    xQueueSend(mic_free, &slot, 0);
    return ok;
}

static bool signal_is_speech(const int16_t *pcm, bool gap, int gain_floor)
{
    if (!vad) return true;
    static int16_t chunk[160];
    static size_t filled;
    static bool speech;
    if (gap) {
        filled = 0;
        speech = false;
        vad_reset_trigger(vad);
    }
    unsigned speech_chunks = 0, chunks = 0;
    for (int offset = 0; offset < frame;) {
        size_t count = sizeof(chunk) / sizeof(chunk[0]) - filled;
        if (count > frame - offset) count = frame - offset;
        memcpy(chunk + filled, pcm + offset, count * sizeof(int16_t));
        filled += count;
        offset += count;
        if (filled == sizeof(chunk) / sizeof(chunk[0])) {
            ++chunks;
            if (gain_floor) pcm_raise_wake(chunk, filled, gain_floor);
            speech_chunks += vad_process(vad, chunk, SAMPLE_RATE, 10) == VAD_SPEECH;
            filled = 0;
        }
    }
    if (chunks) speech = speech_chunks * 2 >= chunks;
    return speech;
}

static voice_command_t current_voice_command(voice_match_t match, bool driving)
{
    if (driving && match.stop_variant) return VOICE_CMD_STOP;
    voice_command_t command = match.command;
    action_t refused = match.refused_action;
    if (command == VOICE_CMD_NON_MOTION && refused != STOP) {
        motion_status_t chassis = motion_status();
        if ((chassis.moving || chassis.result == MOTION_RUNNING) && chassis.action == refused) return VOICE_CMD_STOP;
    }
    return command;
}

static void note_stop_locked(uint32_t id, const char *result, int peak, int gate, voice_match_t match)
{
    telemetry.voice_stop = (voice_stop_status_t){
        .result = result, .turn = id, .at_ms = (uint32_t)(esp_timer_get_time() / 1000),
        .peak_rms = peak, .gate_rms = gate, .candidate = match.graph_command, .score = match.graph_score,
    };
}

// The ASR worker can finish after a later wake or a new local command.
void audio_stop_result(uint32_t id, const char *result)
{
    taskENTER_CRITICAL(&state_lock);
    if (id && id == turn_id) {
        if (telemetry.voice_stop.turn != id)
            note_stop_locked(id, result, telemetry.capture_peak_rms, telemetry.voice_gate_rms, (voice_match_t){0});
        else telemetry.voice_stop.result = result;
    }
    taskEXIT_CRITICAL(&state_lock);
}

static void brake_on_wake(uint32_t id, int level, int gate)
{
    if (!control_voice_capture(true)) return;
    taskENTER_CRITICAL(&state_lock);
    note_stop_locked(id, "wake", level, gate, (voice_match_t){0});
    taskEXIT_CRITICAL(&state_lock);
}

static unsigned candidate_frame_count(unsigned previous, const dialog_voice_t *voice)
{
    // Consecutive VAD votes can have short silent gaps between them.
    return voice->voiced_ms ? previous + 1 : 1;
}

static void setup_wake(srmodel_list_t *models)
{
    const wake_option_t *choice = audio_selected_wake();
    const char *name = models ? esp_srmodel_filter(models, ESP_WN_PREFIX, choice->model) : NULL;
    wake = name ? esp_wn_handle_from_name(name) : NULL;
    if (wake) wake_model = wake->create(name, DET_MODE_95);
    if (wake_model) wake_frame = wake->get_samp_chunksize(wake_model);
    if (!wake_model || wake_frame <= 0 || wake_frame > sizeof(audio_buffers->wake) / sizeof(audio_buffers->wake[0]) ||
        wake->get_channel_num(wake_model) != 1 || wake->get_samp_rate(wake_model) != SAMPLE_RATE) {
        if (wake_model) wake->destroy(wake_model);
        wake_model = NULL;
        ESP_LOGE("audio", "WakeNet unavailable. Check that srmodels.bin was flashed.");
    } else {
        if (wake->get_det_threshold && wake->set_det_threshold) {
            float original = wake->get_det_threshold(wake_model, 1);
            if (original > 0.6f && original <= 1.0f)
                wake->set_det_threshold(wake_model, original - 0.035f, 1);
        }
        ESP_LOGI("audio", "WakeNet ready: %s (%s)", choice->phrase, name);
    }
}

// The capture task owns the only WakeNet instance and its model timeline.
static bool keyword_detected(const int16_t *pcm, int gain_floor_rms)
{
    if (!wake_model) return false;
    // Flush the previous utterance with silence instead of WN9's unsafe
    // clean() callback. Once silent, stop spending DSP time on zeros during
    // long TTS playback. Real microphone samples always resume immediately.
    static unsigned silence_samples, recent_signal;
    if (pcm) silence_samples = 0;
    else {
        recent_signal = 0;
        if (silence_samples >= SAMPLE_RATE * 3 / 2) return false;
        // During playback the only inputs to this branch are synthetic
        // zeros. Let the live AEC frames catch up before flushing more.
        // Always finish a partially filled real frame first.
        if (!wake_used && uxQueueMessagesWaiting(mic_ready)) return false;
        silence_samples += frame;
    }
    bool detected = false;
    for (int offset = 0; offset < frame;) {
        int count = wake_frame - wake_used;
        if (count > frame - offset) count = frame - offset;
        if (pcm) memcpy(audio_buffers->wake + wake_used, pcm + offset, count * sizeof(int16_t));
        else memset(audio_buffers->wake + wake_used, 0, count * sizeof(int16_t));
        wake_used += count;
        offset += count;
        if (wake_used == wake_frame) {
            // A partial first flush frame can still contain real samples.
            if (pcm || silence_samples < (unsigned)(wake_frame + frame))
                pcm_raise_keyword(audio_buffers->wake, wake_frame, gain_floor_rms, &recent_signal);
            detected |= wake->detect(wake_model, audio_buffers->wake) > 0;
            wake_used = 0;
        }
    }
    return detected;
}

static speech_focus_t focus_from_wake(unsigned ring, unsigned available, int block_ms)
{
    speech_observation_t recent[64];
    unsigned count = (WAKE_FOCUS_MS + block_ms - 1) / block_ms;
    if (count > available) count = available;
    if (count > sizeof(recent) / sizeof(recent[0])) count = sizeof(recent) / sizeof(recent[0]);
    for (unsigned i = 0; i < count; ++i) {
        recent[i] = preroll_meta[(ring + preroll_capacity - count + i) % preroll_capacity];
    }
    return speech_focus_select(recent, count);
}

static void capture_io_fault(uint32_t capture, bool overrun)
{
    taskENTER_CRITICAL(&state_lock);
    if (!overrun) ++telemetry.i2s_rx_errors;
    // A lost mic frame invalidates an interruption probe. TX can keep
    // playing, even if the next RX read fails too.
    play.paused_id = 0;
    if (capture && capture == turn_id)
        telemetry.capture_result = overrun ? "capture_overrun" : "capture_io_error";
    taskEXIT_CRITICAL(&state_lock);
    if (capture) {
        send_event(UP_ABORT, capture);
        audio_cancel_turn(capture);
    }
}

static void restore_speaker_tail(int16_t last)
{
    // A discarded part of a staged block never reached DMA. Ramp from the
    // last sample actually accepted by the driver, including on a short write.
    speaker_output = (speaker_output_t){.last = last, .attack = last ? SPEAKER_FADE_SAMPLES : 0,
                                       .gain_q8 = audio_volume() * 256};
}

static bool write_output(speaker_block_t block, int16_t *last, bool *submitted_pcm)
{
    bool valid = block.pcm;
    const size_t sample_bytes = 2 * sizeof(audio_buffers->tx[0]);
    for (unsigned at = 0; at < (unsigned)frame; at += tx_dma_frames) {
        int32_t *pcm = audio_buffers->tx + 2 * at;
        if (valid) {
            taskENTER_CRITICAL(&state_lock);
            valid = play.active && play.generation == block.generation;
            taskEXIT_CRITICAL(&state_lock);
            if (!valid) {
                restore_speaker_tail(*last);
                pcm_speaker_render(&speaker_output, NULL, 0, frame - at, false, false, audio_volume(), pcm);
            }
        }
        size_t samples = frame - at;
        if (samples > tx_dma_frames) samples = tx_dma_frames;
        size_t bytes = 0;
        bool ok = speaker_write_frame(tx, pcm, samples * sample_bytes, &bytes);
        if (bytes >= sample_bytes) {
            *last = pcm[2 * (bytes / sample_bytes - 1)] >> 16;
            if (valid) *submitted_pcm = true;
        }
        if (!ok) {
            restore_speaker_tail(*last);
            return false;
        }
    }
    return true;
}

static void output_result(speaker_block_t block, bool ok, bool submitted_pcm)
{
    // The TX task continuously submits silence while idle. Those successful
    // submissions are heartbeats too. Only real PCM needs a drain checkpoint.
    uint32_t eof = block.pcm ? completed_descriptors() : 0;
    uint32_t begin = 0, abort = 0;
    taskENTER_CRITICAL(&state_lock);
    if (ok) tx_at_ms = (uint32_t)(esp_timer_get_time() / 1000);
    else ++telemetry.i2s_tx_errors;
    if (block.pcm && play.active && play.generation == block.generation) {
        play.in_flight = false;
        if (ok && submitted_pcm && block.first_wake_reply)
            telemetry.wake_cue_submit_ms = (esp_timer_get_time() - play.last_rx) / 1000;
        if (submitted_pcm && block.first_turn) {
            if (play.first_rx) telemetry.play_buffer_ms = (esp_timer_get_time() - play.first_rx) / 1000;
        }
        if (ok) {
            play.submitted_eof = eof;
            begin = block.first_turn;
        } else {
            if (play.id != TEST_TONE_ID && play.id != WAKE_CUE_ID) abort = play.id;
            if (dialog_active && play.wake_dialog_id && play.wake_dialog_id == turn_id)
                open_dialog_window(esp_timer_get_time(), WAKE_CUE_TAIL_US, true);
            else if (dialog_active && play.clip && play.id == turn_id)
                open_dialog_window(esp_timer_get_time(), ECHO_TAIL_US, false);
            clear_play(PLAYBACK_I2S_ERROR);
        }
    }
    taskEXIT_CRITICAL(&state_lock);
    if (begin) {
        uplink_t start = {.type = UP_PLAY_BEGIN, .id = begin, .at_ms = esp_timer_get_time() / 1000};
        cloud_uplink(&start);
    }
    if (abort) send_event(UP_PLAY_ABORT, abort);
}

static void speaker_task(void *unused)
{
    (void)unused;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    int16_t last = 0;
    while (true) {
        speaker_block_t block = fill_output(esp_timer_get_time());
        bool submitted_pcm = false;
        bool ok = write_output(block, &last, &submitted_pcm);
        output_result(block, ok, submitted_pcm);
        if (!ok) vTaskDelay(1);
    }
}

static void audio_task(void *unused)
{
    (void)unused;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    unsigned ring = 0, ring_size = 0, seen_reset = 0;
    int quiet_ms = 0, capture_ms = 0, speech_ms = 0, capture_peak = 0;
    question_tail_t question_tail = {0};
    wake_tail_t wake_tail = {0};
    dialog_room_t room = {0};
    int room_rms = 0, playback_ambient = 0;
    int64_t playback_start = 0;
    bool resume_pending = false;
    dialog_voice_t driving_voice = {0};
    unsigned driving_frames = 0, dialog_frames = 0;
    voice_noise_t voice_noise = {0};
    int raised_ms = 0;
    bool heard_wake = false;
    int64_t last_keyword_at = 0;
    speech_focus_t focus = {0};
    pcm_highpass_t mic_filter = {0};
    unsigned noise_cut = 0;
    int block_ms = frame * 1000 / SAMPLE_RATE;
    int64_t echo_until = 0, isolated_until = 0, next_wake = 0;
    uint32_t barge_id = 0, wake_reply_turn = 0;
    barge_in_t barge = {0};
    uint32_t last_speech_ms = 0;
    bool was_speaking = false, was_wake_cue = false;
    uint32_t active = 0;
    bool capture_can_rewake = false, capture_uploaded = false, capture_local = false, capture_only_stop = false;
    bool capture_followup = false;
    unsigned decode_end = 0;
    int64_t decode_deadline = 0;
    uint32_t probe_turn = 0;
    int capture_preroll_ms = 0, wake_at_ms = 0;
    int command_lead_ms = 0;
    int probe_ms = 0, probe_quiet_ms = 0, probe_peak = 0, probe_gate = 0;
    int capture_gate = 0;
    int weak_probe_ms = 0, weak_probe_peak = 0;
    voice_match_t rejected_stop = {0};
    uint32_t seen_overruns = 0;
    bool input_gap = false, vad_gap = true;
    const bool local_commands = audio_local_commands_ready();
    while (true) {
        int render_peak = 0;
        if (!next_input(&render_peak)) {
            input_gap = true;
            capture_io_fault(active, false);
            active = 0;
            continue;
        }
        taskENTER_CRITICAL(&reference_lock);
        uint32_t overruns = rx_queue_overruns;
        taskEXIT_CRITICAL(&reference_lock);
        if (seen_overruns != overruns) {
            seen_overruns = overruns;
            input_gap = true;
            capture_io_fault(active, true);
            active = 0;
            // A split 512-sample read may span the missing descriptor.
            continue;
        }
        if (input_gap) {
            ring_size = wake_used = 0;
            room.count = room.next = 0;
            raised_ms = 0;
            probe_ms = probe_quiet_ms = 0;
            driving_frames = dialog_frames = 0;
            driving_voice = (dialog_voice_t){0};
            barge = (barge_in_t){0};
            voice_commands_reset();
            mic_filter = (pcm_highpass_t){0};
            noise_cut = 0;
            // Losing DMA samples breaks a partial onset, but should not erase
            // the established caller while waiting for ASR or playing a reply.
            // An interrupted recording is cancelled by capture_io_fault().
            next_wake = esp_timer_get_time() + WAKE_DRAIN_US;
            taskENTER_CRITICAL(&state_lock);
            if (!dialog_active) focus = (speech_focus_t){0};
            play.paused_id = 0;
            dialog_window.voice = (dialog_voice_t){0};
            dialog_window.caller_frames = dialog_window.clear_frames = 0;
            taskEXIT_CRITICAL(&state_lock);
        }
        int64_t now = esp_timer_get_time();
        taskENTER_CRITICAL(&state_lock);
        uint32_t playback_id = play.active ? play.id : 0;
        uint32_t observed_turn = turn_id;
        bool playing = play.active, speaking = telemetry.speaking, isolated = playing && play.isolated;
        uint32_t reply_turn = playing && playback_id == WAKE_CUE_ID ? play.wake_dialog_id : 0;
        bool dialog_playing = dialog_active && playback_id && playback_id == turn_id;
        bool dialog_waiting = dialog_active && dialog_window.expires_us > now;
        int64_t since_open = now - dialog_window.opens_us;
        bool followup_window = dialog_waiting && turn_id == wake_reply_turn;
        taskEXIT_CRITICAL(&state_lock);

        trace_audio(active ? TRACE_RECORD : playback_id == WAKE_CUE_ID ? TRACE_CUE :
                    playing ? TRACE_PLAY : dialog_waiting ? TRACE_FOLLOWUP : TRACE_SILENT, now);

        for (int i = 0; i < frame; ++i) {
            audio_buffers->mono[i] = pcm_highpass(&mic_filter, audio_buffers->mono[i]);
        }
        if (was_speaking && !speaking) echo_until = now + (was_wake_cue ? WAKE_CUE_TAIL_US : ECHO_TAIL_US);
        if (!was_speaking && speaking) {
            playback_start = now;
            playback_ambient = dialog_room_percentile(&room, block_ms, 0, voice_noise.rms);
        }
        was_speaking = speaking;
        was_wake_cue = playback_id == WAKE_CUE_ID;
        if (isolated) isolated_until = now + (was_wake_cue ? WAKE_CUE_TAIL_US : ECHO_TAIL_US);
        bool allow_voice_trigger = now >= isolated_until;
        bool echo_path = speaking || now < echo_until;
        if (reply_turn) wake_reply_turn = reply_turn;
        bool wake_reply = !active && aec && (reply_turn || (!playing && followup_window &&
            (echo_path || barge.candidate_ms || barge.silence_ms)));
        if (echo_path || wake_reply) {
            if (aec) aec_process(aec, audio_buffers->mono, audio_buffers->reference, audio_buffers->clean);
        }
        bool moving = motion_status().moving;
        bool driving = nav_continuous_active();
        bool ready = network_ready();
        bool can_barge = wake_reply ? ready || local_commands :
            dialog_playing && ready && aec && speaking && !isolated && allow_voice_trigger &&
            robot_config.barge && robot_config.wake_mode != VOICE_WAKE_EVERY_TURN &&
            dialog_barge_ready(playback_ambient, now - playback_start);
        uint32_t probe_id = wake_reply ? wake_reply_turn : playback_id;
        if (!can_barge || probe_id != barge_id || wake_reply != barge.wake_reply) {
            barge = (barge_in_t){.wake_reply = wake_reply};
            barge_id = can_barge ? probe_id : 0;
        }
        int render_level = wake_reply ? render_peak : can_barge ? pcm_rms(audio_buffers->reference, frame) : 0;
        barge_in_reference(&barge, render_level, block_ms);
        bool near_check = barge_in_near_mic(&barge);
        const int16_t *voice = audio_buffers->mono;
        if ((echo_path || wake_reply) && aec && !near_check) voice = audio_buffers->clean;
        int level = pcm_rms(voice, frame);
        int mic_rms = voice == audio_buffers->mono ? level : pcm_rms(audio_buffers->mono, frame);
        if (!active && !playing && !echo_path) {
            bool raised = !moving && voice_noise.count >= 16 &&
                voice_wake_signal_present(&voice_noise, mic_rms);
            if (voice_sample_background(&raised_ms, raised, block_ms)) {
                voice_noise_sample(&voice_noise, level);
            }
        } else raised_ms = 0;
        listen_mode_t forced;
        uint32_t old = 0;
        bool reset = false;
        taskENTER_CRITICAL(&state_lock);
        bool focused_dialog = wake_reply || (active ? (heard_wake || capture_followup) :
            now >= dialog_window.opens_us && now < dialog_window.expires_us);
        int focus_rms = focused_dialog ? focus.rms : 0;
        int voice_gate = active || focus_rms ? voice_capture_gate(&voice_noise, robot_config.vad_rms, focus_rms) :
                                             voice_noise_gate(&voice_noise, robot_config.vad_rms);
        if (seen_reset != reset_capture) {
            seen_reset = reset_capture;
            reset = true;
            old = interrupted_id;
            interrupted_id = 0;
        }
        forced = force_listen;
        force_listen = LISTEN_NONE;
        rx_at_ms = (uint32_t)(now / 1000);
        telemetry.mic_rms = mic_rms;
        telemetry.speech_rms = level;
        telemetry.noise_rms = voice_noise.rms;
        telemetry.voice_gate_rms = voice_gate;
        taskEXIT_CRITICAL(&state_lock);
        // Idle WakeNet consumes the live PCM independently. VAD has no
        // consumer until a turn, follow-up, interruption or stop probe.
        int wake_floor = voice_wake_gain_floor(&voice_noise);
        // Keep telemetry, VAD thresholds and the noise estimator in raw
        // units. Never attenuate the AEC input or a moving stop probe.
        if (voice == audio_buffers->mono && !echo_path && !wake_reply && !moving && !driving &&
            voice_noise.count >= 16) {
            pcm_reduce_floor(audio_buffers->mono, frame, level, voice_noise.rms, &noise_cut);
        } else noise_cut = 0;
        int vad_floor = !moving && !playing && !echo_path ? wake_floor : 0;
        bool need_vad = active || dialog_waiting || can_barge || moving || driving;
        bool speech_like = need_vad && signal_is_speech(voice, input_gap || vad_gap, vad_floor);
        vad_gap = !need_vad;
        input_gap = false;
        bool voiced = speech_like && level >= voice_gate;
        int stop_gate = voice_stop_gate(&voice_noise, robot_config.vad_rms);
        bool stop_voice = speech_like && level >= stop_gate;
        if (reset) {
            if (active) send_event(UP_ABORT, active);
            if (old) send_event(UP_INTERRUPT, old);
            voice_commands_reset();
            active = 0;
            probe_ms = 0;
            focus = (speech_focus_t){0};
            driving_voice = (dialog_voice_t){0};
            capture_can_rewake = false;
            heard_wake = false;
            barge = (barge_in_t){0};
            ring_size = 0;
            wake_used = 0;
            next_wake = now + WAKE_DRAIN_US;
        }

        bool clean_input = !playing && !echo_path && allow_voice_trigger;
        speech_observation_t observation = {.rms = clean_input ? level : 0};
        // Collect room levels through network buffering, but never include
        // the speaker output or give buffered audio to the follow-up VAD.
        bool buffering_reply = dialog_playing && !speaking && !echo_path && !isolated && !reply_turn;
        if (clean_input || buffering_reply) dialog_room_push(&room, mic_rms);
        else room.count = room.next = 0;
        if (moving) focus = (speech_focus_t){0};
        if (!active && !playing && echo_path && !wake_reply) {
            ring_size = 0;
        } else if (!active || (capture_can_rewake && !heard_wake)) {
            preroll_meta[ring] = observation;
            // An active capture already owns its PCM. A repeated wake only
            // needs the rolling level history for focus_from_wake().
            if (!active) memcpy(preroll + ring * frame, voice, frame * sizeof(int16_t));
            ring = (ring + 1) % preroll_capacity;
            if (ring_size < preroll_capacity) ++ring_size;
        }

        // The automatic follow-up VAD begins recording before the full wake
        // phrase is spoken. Keep feeding that same real audio into WakeNet.
        // Never use playback or its echo tail as keyword input.
        bool check_keyword = allow_voice_trigger && !playing && !echo_path &&
                             (active ? capture_ms < CAPTURE_LIMIT_MS && capture_can_rewake && !heard_wake : now >= next_wake);
        const int16_t *wake_input = check_keyword ? audio_buffers->mono : NULL;
        bool detected = keyword_detected(wake_input, wake_floor);
        bool keyword = check_keyword && detected;
        if (keyword) {
            last_keyword_at = esp_timer_get_time();
            trace_audio(TRACE_WAKE, last_keyword_at);
            room_rms = dialog_room_level(&room, block_ms, voice_noise.rms);
        }
        if (keyword && !forced && (!active || !heard_wake)) focus = focus_from_wake(ring, ring_size, block_ms);
        // Compensate weak speech after the designated speaker has woken the
        // device. Keep the normal floor for always-on parking detection.
        bool quiet_focus = !moving && focus.rms > 0 && focus.rms < 400;
        bool rejected = !forced && speech_focus_rejects(focus, observation, !active);
        bool quiet_tail = active && voiced && !forced && !moving &&
            speech_focus_quiet_tail(focus, observation, quiet_ms);
        taskENTER_CRITICAL(&state_lock);
        if (keyword) {
            ++telemetry.wake_hits;
            telemetry.last_wake_ms = (uint32_t)(last_keyword_at / 1000);
        }
        telemetry.focus_rms = focus.rms;
        if (quiet_tail) ++telemetry.quiet_tail_frames;
        if (rejected && voiced && (active || (now >= dialog_window.opens_us && now < dialog_window.expires_us))) {
            ++telemetry.focus_rejected;
        }
        taskEXIT_CRITICAL(&state_lock);
        if (rejected || quiet_tail) voiced = false;
        int nearby_noise = voice_noise.rms;
        // A silent frame cannot start either of the follow-up paths.
        if (speech_like && level >= voice_gate && !moving && clean_input && !active && dialog_waiting) {
            nearby_noise = dialog_recent_floor(&room, block_ms, true, nearby_noise);
            int ambient = followup_window ? room_rms : playback_ambient;
            nearby_noise = dialog_onset_noise(nearby_noise, ambient, focus.rms, since_open);
        }
        bool live_caller = !moving && clean_input &&
            dialog_mono_caller(level, nearby_noise, voice_gate, speech_like);
        if (active && capture_followup && !heard_wake && !moving && clean_input) {
            if (live_caller) voiced = true;
            if (!live_caller && !dialog_followup_speech(focus, observation, room_rms, false)) voiced = false;
            voiced = dialog_resume_voice(quiet_ms, voiced, &resume_pending);
        } else resume_pending = false;
        if (active) {
            // Only the stop-only turn may use the lower driving threshold.
            if (capture_only_stop && !heard_wake && !keyword) voiced = stop_voice;
            // At the recording cap, preserve the exact PCM endpoint and keep
            // reading DMA while the worker finishes that last submitted frame.
            if (capture_ms < CAPTURE_LIMIT_MS) {
                if (capture_local && keyword && !heard_wake) {
                    voice_commands_reset();
                    decode_end = 0;
                } else if (capture_local) {
                    voice_commands_feed(voice, quiet_focus, voiced,
                                        capture_uploaded && ready && !moving && !driving && !capture_only_stop);
                }
                bool new_keyword = capture_can_rewake && keyword && !heard_wake;
                if (new_keyword) {
                    // VAD can start a stop-only recording before WakeNet
                    // finishes the phrase. This is a real wake too.
                    brake_on_wake(active, level, stop_gate);
                    capture_only_stop = false;
                    capture_followup = false;
                    taskENTER_CRITICAL(&state_lock);
                    if (turn_id == active) dialog_active = true;
                    taskEXIT_CRITICAL(&state_lock);
                    wake_at_ms = capture_ms;
                    wake_tail = (wake_tail_t){0};
                    decode_deadline = 0;
                    last_speech_ms = now / 1000;
                    heard_wake = true;
                }
                capture_ms += block_ms;
                if (level > capture_peak) capture_peak = level;
                if (voiced) {
                    decode_end = 0;
                    last_speech_ms = now / 1000;
                    speech_ms += block_ms;
                }
                quiet_ms = dialog_trailing_quiet_ms(quiet_ms, voiced, new_keyword, block_ms);
                // Keep the original VAD, audio and timing for local commands.
                // Measure joined questions from the new keyword, never
                // from a speculative recording that started before it.
                int onset = heard_wake ? wake_at_ms : capture_preroll_ms;
                bool question = (heard_wake ? wake_tail.continued : capture_followup) &&
                    capture_uploaded && !capture_only_stop && !moving && clean_input && capture_ms - onset >= 480;
                if (!question) question_tail = (question_tail_t){0};
                else {
                    bool speaking_now = speech_like && level >= voice_gate;
                    bool clear = speaking_now && dialog_extends_question(level, capture_peak,
                        dialog_recent_floor(&room, block_ms, false, nearby_noise));
                    dialog_question_step(&question_tail, speaking_now, clear, level, block_ms);
                }
                if (heard_wake && !new_keyword) {
                    bool above_floor = mic_rms >= wake_floor;
                    wake_evidence_t evidence = dialog_wake_evidence(voiced, speech_like && !rejected && !quiet_tail,
                                                                    above_floor, focus, observation, room_rms);
                    // A loud wake may be followed by a much quieter word.
                    // Require sustained energy over a quiet room, never a
                    // single tail frame, before treating it as joined speech.
                    if (evidence == WAKE_NO_SPEECH && wake_tail.elapsed_ms >= 160 &&
                        room_rms < 224 && live_caller && level >= 3 * room_rms + 24)
                        evidence = WAKE_SOFT_SPEECH;
                    dialog_wake_step(&wake_tail, evidence, block_ms);
                }
                if (capture_uploaded && !(ready && send_pcm(active, voice))) {
                    send_event(UP_ABORT, active);
                    capture_uploaded = false;
                }
            }
            voice_match_t match = capture_local ? voice_commands_snapshot() : (voice_match_t){0};
            voice_command_t candidate = current_voice_command(match, (moving || driving) && !echo_path);
            bool parking = voice_command_stops(candidate);
            int voiced_after_match_ms = (int)match.voiced_after_match_ms;
            bool short_candidate = candidate != VOICE_CMD_NONE && candidate != VOICE_CMD_NON_MOTION;
            bool standalone_wake = heard_wake && !wake_tail.continued && candidate == VOICE_CMD_NONE;
            int ending_quiet_ms = heard_wake && wake_tail.continued ? wake_tail.quiet_ms : quiet_ms;
            int silence = dialog_capture_silence_ms(heard_wake, speech_ms, short_candidate);
            if (candidate == VOICE_CMD_NONE && !question_tail.run_ms && question_tail.quiet_ms >= silence + 128)
                ending_quiet_ms = question_tail.quiet_ms;
            if (candidate == VOICE_CMD_NONE && dialog_chatter_endpoint(&question_tail, room_rms))
                ending_quiet_ms = question_tail.quiet_room_ms;
            if (candidate == VOICE_CMD_NONE && dialog_busy_pause(&question_tail, block_ms))
                ending_quiet_ms = silence;
            bool capped = capture_ms >= CAPTURE_LIMIT_MS;
            bool ending = parking || capped || (standalone_wake ? dialog_wake_ack_due(&wake_tail) :
                                                     (ending_quiet_ms >= silence && !resume_pending));
            if (!ending) {
                // MultiNet stops consuming PCM after *any* terminal result,
                // including a different word or a timeout. Keep listening for
                // a subsequent stop without truncating the ASR recording.
                if (capture_only_stop && match.done) {
                    if (match.graph_command) rejected_stop = match;
                    voice_commands_reset();
                }
                decode_end = 0;
                decode_deadline = 0;
            } else if (!decode_deadline) {
                // Keep the long local decoder deadline for offline control and
                // parking. An online question already has an ASR fallback.
                bool cloud_question = capture_uploaded && capture_followup && !capture_only_stop &&
                                      !heard_wake && candidate == VOICE_CMD_NONE && !moving;
                decode_deadline = now + (standalone_wake ? DIALOG_WAKE_ACK_DRAIN_US :
                                         cloud_question ? 192000 : COMMAND_DRAIN_LIMIT_US);
            }
            // A stalled model must not hold an entire offline turn forever.
            // A pending decoder cannot already have a command (matches are terminal).
            if ((!capture_local && !capture_uploaded) ||
                (ending && (!capture_local || voice_commands_settled(match, &decode_end) ||
                            now >= decode_deadline))) {
                // Wait for the utterance to end. Leave longer phrases and
                // continued speech to ASR even if the decoder found a word.
                int max_command_ms = heard_wake ? WAKE_PREROLL_MS + 1360 : 1550;
                if (candidate == VOICE_CMD_TRAVEL_LEFT || candidate == VOICE_CMD_TRAVEL_RIGHT || candidate == VOICE_CMD_SUSTAIN) max_command_ms += 450;
                int body_start = heard_wake ? wake_at_ms : command_lead_ms;
                int body_ms = capture_ms - quiet_ms - (body_start > 0 ? body_start : 0);
                int syllables = match.syllables;
                // Only starts need the whole utterance. A terminal parking
                // match must survive continued ambient speech and work offline.
                bool confirmed = parking || (short_candidate && quiet_ms >= 256 &&
                    capture_ms - quiet_ms <= max_command_ms && voiced_after_match_ms <= 96 &&
                    voice_commands_local(match, body_ms, ready));
                voice_command_t command = confirmed ? candidate : VOICE_CMD_NONE;
                // For a less certain “前进”, require independent ASR confirmation.
                bool bare_forward = candidate == VOICE_CMD_FORWARD && syllables == 2;
                bool acoustic_forward = bare_forward && quiet_ms >= 256 &&
                    dialog_forward_corroboration(match.score, body_ms, voiced_after_match_ms);
                // Do not let a transcription missing “别” turn a refusal into a move.
                // A refusal of an active direction has already become a STOP above.
                if (candidate == VOICE_CMD_NON_MOTION && match.refused_action != STOP)
                    command = VOICE_CMD_NON_MOTION;
                taskENTER_CRITICAL(&state_lock);
                telemetry.listening = false;
                bool same = turn_id == active;
                bool valid = same && capture_uploaded && speech_ms >= MIN_CAPTURE_VOICE_MS;
                bool stop_only = capture_only_stop && !heard_wake;
                if (!same || (stop_only && !parking))
                    command = VOICE_CMD_NONE;
                if (same && (parking || stop_only || voice_command_stops(match.graph_command))) {
                    voice_match_t observed = stop_only && !parking && !match.graph_command ? rejected_stop : match;
                    const char *outcome = parking ? "dispatch" : (stop_only && valid) ? "asr_pending" :
                        voice_command_stops(observed.graph_command) ? "mismatch" : "no_match";
                    note_stop_locked(active, outcome, capture_peak, capture_gate, observed);
                }
                telemetry.capture_ms = capture_ms;
                telemetry.voiced_ms = speech_ms;
                telemetry.capture_peak_rms = capture_peak;
                telemetry.command_candidate = candidate;
                telemetry.command_score = match.score;
                telemetry.command_graph_candidate = match.graph_command;
                telemetry.command_graph_score = match.graph_score;
                telemetry.command_body_ms = body_ms;
                telemetry.command_tail_ms = voiced_after_match_ms;
                telemetry.command_span_ms = capture_ms - quiet_ms;
                telemetry.capture_result = command != VOICE_CMD_NONE ? "capture_command" :
                    same && standalone_wake ? "capture_wake" :
                    valid ? "capture_sent" : capture_local && !ready ? "capture_offline" :
                    capture_uploaded ? "capture_quiet" : "capture_interrupted";
                if (valid && (dialog_active || (stop_only && command == VOICE_CMD_NONE))) response_pending = true;
                taskEXIT_CRITICAL(&state_lock);
                if (heard_wake) {
                    ESP_LOGI("audio", "Wake endpoint: room=%d focus=%d continued=%d captured=%d voiced=%d",
                             room_rms, focus.rms, wake_tail.continued, capture_ms, speech_ms);
                }
                // Standalone wake can end with enough voiced tail to look
                // like a follow-up. Offline, give an explicit wake one more
                // chance if the local decoder did not find a command.
                bool can_ack_wake = standalone_wake ||
                    (heard_wake && capture_local && !ready);
                bool wake_only = same && command == VOICE_CMD_NONE && can_ack_wake &&
                                 (capture_uploaded || capture_local) && audio_rewake_for_turn(active);
                int keep_tail_ms = capture_followup && !heard_wake && !stop_only ? DIALOG_ASR_TAIL_MS : 640;
                uplink_t end = {.type = UP_END, .id = active, .at_ms = last_speech_ms,
                                .wake_detected = heard_wake,
                                .stop_only = stop_only, .acoustic_forward = acoustic_forward,
                                .followup = capture_followup,
                                .tail_ms = quiet_ms > keep_tail_ms ? quiet_ms - keep_tail_ms : 0, .wake_at_ms = wake_at_ms};
                if (command != VOICE_CMD_NONE) {
                    cloud_local_voice_command(active, command, match.move);
                } else if (wake_only) {
                    taskENTER_CRITICAL(&state_lock);
                    int64_t ack_at = esp_timer_get_time();
                    uint32_t latency = (uint32_t)((ack_at - last_keyword_at) / 1000);
                    telemetry.wake_ack_ms = latency;
                    taskEXIT_CRITICAL(&state_lock);
                    ESP_LOGI("voice_cmd", "Wake acknowledged in %lu ms",
                             (unsigned long)latency);
                    send_event(UP_LOCAL_REWAKE, active);
                } else if (same && capture_local && !ready) {
                    audio_offer_followup(active);
                } else if (!valid || !cloud_uplink(&end)) {
                    if (valid && stop_only) audio_stop_result(active, "asr_unavailable");
                    send_event(UP_ABORT, active);
                    if (same && stop_only) audio_end_dialog(active);
                    else if (same && ready) audio_offer_followup(active);
                    else audio_cancel_turn(active);
                }
                if (capture_local) voice_commands_reset();
                active = 0;
                capture_can_rewake = false;
                heard_wake = false;
                ring_size = 0;
                next_wake = now + 350000;
            }
            continue;
        }

        bool stop_probe = local_commands && !forced && !keyword &&
            (moving || driving) && allow_voice_trigger &&
            (!echo_path || (speaking && aec && !isolated));
        bool probe_voice = stop_probe && speech_like && (echo_path ?
            (near_check ? pcm_rms(audio_buffers->clean, frame) : level) >= robot_config.barge_rms :
            level >= stop_gate);
        // A quiet VAD hit is only diagnostic. Never call it a recognized
        // word, send it to ASR, or overwrite a pending decision.
        if (stop_probe && !probe_ms && clean_input && speech_like && !probe_voice && level > voice_noise.rms) {
            if (weak_probe_ms < DIALOG_START_MS) {
                weak_probe_ms += block_ms;
                if (level > weak_probe_peak) weak_probe_peak = level;
                if (weak_probe_ms >= DIALOG_START_MS) {
                    taskENTER_CRITICAL(&state_lock);
                    if (!response_pending && turn_id == observed_turn)
                        note_stop_locked(0, "quiet", weak_probe_peak, stop_gate, (voice_match_t){0});
                    taskEXIT_CRITICAL(&state_lock);
                }
            }
        } else weak_probe_ms = weak_probe_peak = 0;
        if (probe_ms && (!stop_probe || probe_turn != observed_turn)) {
            voice_commands_reset();
            probe_ms = 0;
        }
        if (stop_probe && (probe_ms || probe_voice)) {
            if (!probe_ms) {
                voice_commands_reset();
                probe_turn = observed_turn;
                decode_end = 0;
                probe_quiet_ms = 0;
                probe_gate = echo_path ? robot_config.barge_rms : stop_gate;
                probe_peak = 0;
                if (!echo_path && ring_size > 1) {
                    unsigned previous = (ring + preroll_capacity - 2) % preroll_capacity;
                    voice_commands_feed(preroll + previous * frame, false, false, false);
                }
            }
            probe_ms += block_ms;
            if (level > probe_peak) probe_peak = level;
            probe_quiet_ms = probe_voice ? 0 : probe_quiet_ms + block_ms;
            voice_commands_feed(echo_path ? audio_buffers->clean : voice, false, probe_voice, false);
            if (probe_voice) decode_end = 0;
            voice_match_t match = voice_commands_snapshot();
            voice_command_t recognized = current_voice_command(match, !echo_path && !playing);
            bool stop = voice_command_stops(recognized);
            if (stop || match.done || (probe_quiet_ms >= 288 && voice_commands_settled(match, &decode_end)) ||
                (probe_ms >= 3600 && probe_quiet_ms < 288)) {
                probe_ms = 0;
                if (stop) {
                    taskENTER_CRITICAL(&state_lock);
                    if (seen_reset != reset_capture || probe_turn != turn_id || force_listen != LISTEN_NONE) {
                        taskEXIT_CRITICAL(&state_lock);
                        continue;
                    }
                    uint32_t previous = turn_id;
                    clear_play(PLAYBACK_VOICE);
                    uint32_t id = turn_id = next_turn_locked();
                    note_stop_locked(id, "dispatch", probe_peak, probe_gate, match);
                    taskEXIT_CRITICAL(&state_lock);
                    if (previous) send_event(UP_INTERRUPT, previous);
                    cloud_local_voice_command(id, recognized, VOICE_MOVE_AUTO);
                    ring_size = 0;
                    continue;
                }
                taskENTER_CRITICAL(&state_lock);
                if (probe_turn == turn_id && seen_reset == reset_capture)
                    note_stop_locked(0, voice_command_stops(match.graph_command) ? "mismatch" : "no_match",
                                     probe_peak, probe_gate, match);
                taskEXIT_CRITICAL(&state_lock);
            }
        }

        int threshold = wake_reply ? voice_gate :
            dialog_barge_floor(playback_ambient, robot_config.barge_rms, focus.rms);
        if (can_barge && threshold < room_rms * 3 / 2) threshold = room_rms * 3 / 2;
        int min_level = near_check ? barge_in_confirm_level(threshold) : threshold;
        bool barge_speech = can_barge && speech_like && mic_rms >= min_level / 2;
        if (near_check && barge_speech && level >= min_level)
            barge_speech = !speech_focus_rejects(focus, (speech_observation_t){.rms = level}, true);
        bool was_checking = barge.silence_ms != 0;
        bool voice_barge = can_barge && barge_in_step(&barge, level, barge_speech,
                                                      threshold, block_ms);
        taskENTER_CRITICAL(&state_lock);
        bool same_play = play.active && play.id == playback_id;
        play.paused_id = same_play && (!wake_reply || play.wake_dialog_id == wake_reply_turn) &&
            barge.silence_ms ? playback_id : 0;
        if (!was_checking && play.paused_id) ++telemetry.barge_checks;
        if (seen_reset != reset_capture) {
            taskEXIT_CRITICAL(&state_lock);
            continue;
        }
        bool same_reply = wake_reply && turn_id == wake_reply_turn && dialog_active &&
            (play.wake_dialog_id == wake_reply_turn || (!play.active && dialog_window.expires_us > now));
        voice_barge = voice_barge && (wake_reply ? same_reply : same_play);
        // Only an explicit wake can supersede pending ASR/Flash. Ordinary
        // VAD opens another turn when a follow-up window has actually opened.
        // Offline the stop probe already has the same samples. Starting a
        // second recording here would reset that decoder mid-command.
        bool drive_question = ready && driving && !response_pending && now >= next_wake &&
            !playing && !echo_path && allow_voice_trigger && !forced && !keyword;
        driving_frames = candidate_frame_count(driving_frames, &driving_voice);
        dialog_frames = candidate_frame_count(dialog_frames, &dialog_window.voice);
        bool driving_speech = dialog_voice_step(&driving_voice, drive_question, stop_voice, block_ms,
            DIALOG_START_MS);
        bool followup_voice = voiced && dialog_followup_speech(focus, observation, room_rms, true);
        bool soft_start;
        bool clear_syllable = dialog_mono_syllable(level, nearby_noise, voice_gate);
        // After an answer, use the 160 ms rolling onset with its full
        // lookback. Retain the faster path after a wake and for moving stops.
        bool after_answer = !followup_window && !moving && !driving;
        // The rolling soft path must not bypass the measured occupied-room
        // level on the first syllable after “在呢”. Preserve quieter callers
        // by bounding the required rise by the wake's own level.
        if (followup_window && !moving && room_rms >= 224 && since_open < 1100000) {
            int rise = room_rms * 5 / 4;
            if (rise > focus.rms * 3 / 5) rise = focus.rms * 3 / 5;
            clear_syllable = clear_syllable && level >= rise;
        }
        bool next_question = dialog_followup_step(&dialog_window, now,
            (ready || local_commands) && !playing && !echo_path && allow_voice_trigger && !forced && !keyword,
            followup_voice && !after_answer, live_caller && !driving, clear_syllable || (after_answer && followup_voice),
            block_ms, &soft_start);
        if (soft_start) ++telemetry.soft_followups;
        bool reply_command = !forced && !keyword && same_reply &&
            (voice_barge || (next_question && (barge.candidate_ms || barge.silence_ms)));
        bool after_reply = next_question && !forced && !keyword && !play.active &&
            wake_reply_turn && wake_reply_turn == turn_id;
        if (forced || keyword || voice_barge || next_question || driving_speech) {
            if (forced) focus = (speech_focus_t){0};
            bool new_wake = keyword && !forced;
            uint32_t previous = turn_id;
            clear_play(forced ? PLAYBACK_MANUAL : voice_barge && !keyword ? PLAYBACK_VOICE : PLAYBACK_WAKE_WORD);
            turn_id = 0;
            dialog_window = (dialog_window_t){0};
            response_pending = false;
            capture_local = local_commands && !forced && (!voice_barge || reply_command);
            capture_only_stop = driving_speech && !next_question;
            rejected_stop = (voice_match_t){0};
            capture_followup = next_question || reply_command;
            capture_gate = capture_only_stop ? stop_gate : voice_gate;
            if (forced || keyword || voice_barge || driving) {
                dialog_active = !forced && !capture_only_stop && (ready || capture_local);
            }
            if (ready || capture_local) {
                active = turn_id = next_turn_locked();
                telemetry.capture_id = active;
                telemetry.listening = true;
            }
            taskEXIT_CRITICAL(&state_lock);
            // A speculative follow-up is not yet a command to the chassis.
            if (new_wake) brake_on_wake(active, level, voice_gate);
            else if (forced) control_voice_capture(false);
            if (!next_question && (previous || echo_path)) send_event(UP_INTERRUPT, previous);
            if (new_wake && !active && audio_volume()) {
                audio_wake_feedback();
            } else if (active) {
                // Do not throw away in-flight MultiNet frames when the
                // independent ASR fallback opens after 96 ms of speech.
                bool keep_probe = capture_only_stop && probe_ms && probe_turn == previous;
                probe_ms = 0;
                if (!keep_probe) voice_commands_reset();
                decode_end = 0;
                decode_deadline = 0;
                capture_can_rewake = !forced && (new_wake || capture_followup || driving_speech);
                // Record immediately so "你好小智，前进" keeps the command.
                // If no new speech follows a wake, acknowledge it locally at utterance end.
                heard_wake = new_wake;
                uplink_t wake_packet = {.type = UP_WAKE, .id = active,
                                    .asr_only = forced == LISTEN_ASR_ONLY};
                trace_audio(TRACE_RECORD, now);
                capture_uploaded = ready && cloud_uplink(&wake_packet);
                unsigned retained = 0;
                unsigned onset_frames = (DIALOG_START_MS + block_ms - 1) / block_ms;
                unsigned command_preroll = onset_frames;
                if (next_question || driving_speech) {
                    onset_frames = soft_start ? (DIALOG_SOFT_HISTORY_MS + block_ms - 1) / block_ms :
                                   next_question ? dialog_frames : driving_frames;
                    command_preroll = onset_frames + (BARGE_PREROLL_LEAD_MS + block_ms - 1) / block_ms;
                }
                if (!forced) {
                    unsigned limit = new_wake ? (WAKE_PREROLL_MS + block_ms - 1) / block_ms :
                                                PREROLL;
                    if (soft_start) {
                        unsigned ms = DIALOG_SOFT_HISTORY_MS + DIALOG_FOLLOWUP_LEAD_MS;
                        limit = (ms + block_ms - 1) / block_ms;
                    }
                    if (limit < command_preroll) limit = command_preroll;
                    if (voice_barge || reply_command) {
                        // Include speech that led up to the probe without sending
                        // unrelated earlier audio from the speaker to recognition.
                        limit = (barge.silence_ms + barge.candidate_ms + barge.candidate_gaps_ms +
                                 BARGE_PREROLL_LEAD_MS +
                                 block_ms - 1) / block_ms;
                    }
                    retained = ring_size < limit ? ring_size : limit;
                    // WakeNet can finish just after the command starts.
                    // Carry a small boundary into MultiNet as well as ASR.
                    // A soft onset can hide an earlier negation ("别"). Give
                    // both recognizers the same lead-in on that path.
                    unsigned local_preroll = reply_command || after_reply || soft_start ? retained : command_preroll;
                    for (unsigned i = 0; i < retained; ++i) {
                        unsigned index = (ring + preroll_capacity - retained + i) % preroll_capacity;
                        const int16_t *pcm = preroll + index * frame;
                        if (capture_uploaded) capture_uploaded = send_pcm(active, pcm);
                        if (capture_local && !keep_probe && retained - i <= local_preroll) {
                            voice_commands_feed(pcm, quiet_focus, false, false);
                        }
                    }
                }
                if (!capture_uploaded && ready) send_event(UP_ABORT, active);
                if (!capture_uploaded && !capture_local) {
                    audio_cancel_turn(active);
                    active = 0;
                }
                capture_ms = capture_preroll_ms = (int)retained * block_ms;
                command_lead_ms = reply_command ? BARGE_PREROLL_LEAD_MS : capture_preroll_ms - (int)onset_frames * block_ms;
                if (reply_command) {
                    ESP_LOGI("audio", "Wake reply interrupted: %d ms preroll, %d ms rendered quiet",
                             capture_preroll_ms, barge.render_quiet_ms);
                }
                wake_at_ms = new_wake ? capture_ms : 0;
                resume_pending = false;
                question_tail = (question_tail_t){0};
                quiet_ms = 0;
                wake_tail = (wake_tail_t){0};
                capture_peak = level;
                speech_ms = voice_barge ? BARGE_VOICE_START_MS + BARGE_VOICE_CONFIRM_MS :
                            new_wake || next_question || driving_speech ? DIALOG_TRIGGER_MS : 0;
                last_speech_ms = now / 1000;
            }
            if (!next_question && !driving_speech) wake_used = 0;
            driving_voice = (dialog_voice_t){0};
            barge = (barge_in_t){0};
            ring_size = 0;
            next_wake = now + WAKE_DRAIN_US;
        } else {
            taskEXIT_CRITICAL(&state_lock);
        }
    }
}

void audio_prepare_pins(void)
{
    // Set the latches before enabling the pads. A hardware pull-down on
    // SD_MODE is needed for the earlier interval before app_main runs.
    gpio_set_level(PIN_AMP_ENABLE, 0);
    gpio_set_level(PIN_SPEAKER, 0);
    gpio_set_level(PIN_BCLK, 0);
    gpio_set_level(PIN_WS, 0);
    const gpio_config_t pins = {
        .pin_bit_mask = (1ULL << PIN_AMP_ENABLE) | (1ULL << PIN_SPEAKER) |
                        (1ULL << PIN_BCLK) | (1ULL << PIN_WS),
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_config(&pins));
    ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_hold_dis(PIN_SPEAKER));
}

// The preloaded ring is all zero and neither audio task is running yet.
// Keep DIN low during the GPIO matrix handoff, even on boards with SD open.
// Never gate BCLK and WS individually; the microphone shares the same bus.
static bool release_amplifier(uint32_t first_eof)
{
    int64_t deadline = esp_timer_get_time() + 150000;
    while (completed_descriptors() == first_eof) {
        if (esp_timer_get_time() >= deadline) return false;
        vTaskDelay(1);
    }
    if (gpio_hold_dis(PIN_SPEAKER) != ESP_OK ||
        gpio_set_level(PIN_AMP_ENABLE, 1) != ESP_OK) return false;
    // MAX98357A turn-on is up to 7.5 ms. Allow at least 10 ms of silence
    // beyond the enable edge, independent of tick alignment.
    vTaskDelay(pdMS_TO_TICKS(10) + 1);
    return true;
}

bool audio_start(void)
{
    trace_stage(5);
    taskENTER_CRITICAL(&state_lock);
    telemetry.boot_reason = reset_name(esp_reset_reason());
    taskEXIT_CRITICAL(&state_lock);
    ESP_LOGI("audio", "Startup reset reason: %s", telemetry.boot_reason);
    TaskHandle_t playback_task = NULL;
    bool tx_enabled = false, rx_enabled = false;
    srmodel_list_t *models = NULL;
    audio_set_volume(robot_config.volume);

    // The TX writer runs at the DMA cadence. Keep its stack in internal RAM.
    if (xTaskCreatePinnedToCoreWithCaps(audio_task, "audio", 12288, NULL, 6, &capture_worker,
                                        1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        ESP_LOGE("audio", "Could not allocate capture task stack");
        goto failed;
    }
    // The TX writer preempts the capture task while it runs recognition.
    if (xTaskCreatePinnedToCore(speaker_task, "audio_tx", 4096, NULL, 7, &playback_task, 1) != pdPASS) {
        ESP_LOGE("audio", "Could not allocate playback task stack");
        goto failed;
    }

    aec_config_t echo = {
        .mic_num = 1, .ref_num = 1, .out_num = 1, .filter_length = 4, .sample_rate = SAMPLE_RATE,
        .caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, .mode = AEC_MODE_FD_LOW_COST,
        .nlp_level = AEC_NLP_LEVEL_NORMAL,
    };
    aec = aec_create_from_config(&echo);
    vad = vad_create(VAD_MODE_1);
    frame = aec ? aec_get_chunksize(aec) : 256;
    if (frame <= 0 || frame > MAX_FRAME) goto failed;
    int retained_ms = WAKE_PREROLL_MS > BARGE_PREROLL_MS ? WAKE_PREROLL_MS : BARGE_PREROLL_MS;
    preroll_capacity = (SAMPLE_RATE * retained_ms / 1000 + frame - 1) / frame;
    // The application queue is copied into internal DMA buffers before use.
    // Keep its storage in PSRAM so TLS and the WebSocket task can start.
    play_pcm = heap_caps_malloc(PLAY_CAPACITY * sizeof(*play_pcm), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    preroll = heap_caps_malloc(preroll_capacity * frame * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    preroll_meta = heap_caps_calloc(preroll_capacity, sizeof(*preroll_meta), MALLOC_CAP_SPIRAM);
    audio_buffers = heap_caps_aligned_calloc(16, 1, sizeof(*audio_buffers), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!play_pcm || !preroll || !preroll_meta || !audio_buffers) goto failed;
    mic_ready = xQueueCreate(MIC_SLOTS, sizeof(mic_block_t *));
    mic_free = xQueueCreate(MIC_SLOTS, sizeof(mic_block_t *));
    if (!mic_ready || !mic_free) goto failed;
    for (unsigned i = 0; i < MIC_SLOTS; ++i) {
        mic_block_t *slot = &audio_buffers->slots[i];
        if (xQueueSend(mic_free, &slot, 0) != pdTRUE) goto failed;
    }
    if (xTaskCreatePinnedToCoreWithCaps(input_task, "audio_rx", 4096, NULL, 7, &input_worker,
                                        1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) goto failed;
    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    // Stereo 32-bit samples take 8 bytes. A 512-sample AEC block does
    // not fit a 4092-byte descriptor, so use two equal 256-sample buffers.
    bool split_dma_block = frame * 8 > 4092;
    // One extra 16 ms descriptor absorbs brief stalls as cloud playback
    // starts. TX drain accounting uses the actual ring depth below.
    chan.dma_desc_num = split_dma_block ? 7 : 3;
    chan.dma_frame_num = split_dma_block ? frame / 2 : frame;
    tx_dma_depth = chan.dma_desc_num;
    tx_dma_frames = chan.dma_frame_num;
    // The EOF callback records actual transmitted PCM for AEC. Clear after
    // sampling it so a starved writer sends silence on the next rotation.
    chan.auto_clear_before_cb = false;
    chan.auto_clear_after_cb = true;
    if (i2s_new_channel(&chan, &tx, &rx) != ESP_OK) goto failed;
    i2s_std_config_t config = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {.mclk = I2S_GPIO_UNUSED, .bclk = PIN_BCLK, .ws = PIN_WS,
                     .dout = PIN_SPEAKER, .din = PIN_MIC},
    };
    config.slot_cfg.slot_mask = I2S_STD_SLOT_BOTH;
    i2s_event_callbacks_t callbacks = {.on_sent = tx_complete, .on_send_q_ovf = tx_queue_overflow};
    i2s_event_callbacks_t capture_callbacks = {.on_recv_q_ovf = rx_queue_overflow};
    if (gpio_hold_en(PIN_SPEAKER) != ESP_OK ||
        i2s_channel_init_std_mode(tx, &config) != ESP_OK ||
        i2s_channel_init_std_mode(rx, &config) != ESP_OK ||
        i2s_channel_register_event_callback(tx, &callbacks, NULL) != ESP_OK ||
        i2s_channel_register_event_callback(rx, &capture_callbacks, NULL) != ESP_OK) goto failed;

    // The speaker task is waiting, so the TX staging buffer still contains silence.
    size_t descriptor_bytes = chan.dma_frame_num * 2 * sizeof(audio_buffers->tx[0]);
    for (unsigned i = 0; i < chan.dma_desc_num; ++i) {
        size_t loaded = 0;
        if (i2s_channel_preload_data(tx, audio_buffers->tx, descriptor_bytes, &loaded) != ESP_OK ||
            loaded != descriptor_bytes) goto failed;
    }

    // The I2S buffers and tasks are in place before starting recognition.
    trace_stage(6);
    if (!heap_caps_check_integrity_all(true)) abort();
    models = esp_srmodel_init("model");
    setup_wake(models);
    trace_stage(7);
    bool commands_ready = wake_model && voice_commands_init(models, frame, preroll_capacity);
    if (!heap_caps_check_integrity_all(true)) abort();
    if (!commands_ready) ESP_LOGW("audio", "Local command recognition unavailable");
    cloud_prepare_capture();
    // Start the clocks only when both tasks are ready to service DMA.
    trace_stage(8);
    uint32_t before_clocks = completed_descriptors();
    if (i2s_channel_enable(tx) != ESP_OK) goto failed;
    tx_enabled = true;
    if (i2s_channel_enable(rx) != ESP_OK) goto failed;
    rx_enabled = true;
    if (!release_amplifier(before_clocks)) {
        ESP_LOGE("audio", "Silent I2S startup failed; keeping amplifier disabled");
        goto failed;
    }
    ESP_LOGI("audio", "Silent I2S startup complete, optional SD GPIO%d enabled", PIN_AMP_ENABLE);

    atomic_store(&local_commands_available, commands_ready);
    taskENTER_CRITICAL(&state_lock);
    telemetry.local_commands_ready = commands_ready;
    telemetry.aec = aec != NULL;
    telemetry.wake_ready = wake_model != NULL;
    initialized = true;
    taskEXIT_CRITICAL(&state_lock);
    xTaskNotifyGive(playback_task);
    xTaskNotifyGive(input_worker);
    xTaskNotifyGive(capture_worker);
    const uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    ESP_LOGI("audio", "%s INMP441, %d-sample frames, %lu-sample DMA, AEC %s, internal heap %zu (largest %zu)",
             "Right", frame, (unsigned long)chan.dma_frame_num, aec ? "ready" : "unavailable",
             heap_caps_get_free_size(internal), heap_caps_get_largest_free_block(internal));
    return true;

failed:
    gpio_set_level(PIN_AMP_ENABLE, 0);
    if (rx_enabled) i2s_channel_disable(rx);
    if (tx_enabled) i2s_channel_disable(tx);
    if (playback_task) vTaskDelete(playback_task);
    if (input_worker) vTaskDeleteWithCaps(input_worker);
    if (mic_ready) vQueueDelete(mic_ready);
    if (mic_free) vQueueDelete(mic_free);
    input_worker = NULL;
    mic_ready = mic_free = NULL;
    if (capture_worker) {
        vTaskDeleteWithCaps(capture_worker);
        capture_worker = NULL;
    }
    if (rx) i2s_del_channel(rx);
    if (tx) i2s_del_channel(tx);
    audio_prepare_pins();
    voice_commands_deinit();
    if (wake_model) wake->destroy(wake_model);
    if (models) esp_srmodel_deinit(models);
    if (vad) vad_destroy(vad);
    if (aec) aec_destroy(aec);
    vad = NULL;
    aec = NULL;
    wake_model = NULL;
    rx = tx = NULL;
    free(play_pcm);
    free(preroll);
    free(preroll_meta);
    free(audio_buffers);
    play_pcm = preroll = NULL;
    preroll_meta = NULL;
    audio_buffers = NULL;
    taskENTER_CRITICAL(&state_lock);
    telemetry.capture_result = "audio_init_failed";
    taskEXIT_CRITICAL(&state_lock);
    return false;
}
