#include "robot.h"
#include "barge_in.h"
#include "cloud.h"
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
#include "esp_afe_sr_models.h"
#include "esp_vad.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define PLAY_CAPACITY (2 * SAMPLE_RATE)
#define ARRAY_MAX_CHUNK (MAX_FRAME * 2)
#define ARRAY_DELAY_FRAMES 3
#define PREROLL 9
#define WAKE_PREROLL_MS 960
#define WAKE_FOCUS_MS 720
#define WAKE_CAPTURE_FOCUS_GRACE_MS 1600
#define FOCUS_SHIFT_CONFIRM_MS 128
#define EXPLICIT_WAKE_WAIT_MS 6000
#define MIN_CAPTURE_VOICE_MS DIALOG_TRIGGER_MS
#define CAPTURE_LIMIT_MS 11900
#define NAME_PROBE_LIMIT_MS 3600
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
static const esp_afe_sr_iface_t *array_afe;
static esp_afe_sr_data_t *array_data;
static int array_feed_samples;
typedef struct {
    uint32_t sequence;
    int16_t samples[MAX_FRAME * 2];
    bool live;
} array_mic_frame_t;
typedef struct {
    uint32_t sequence;
    int16_t samples[MAX_FRAME] __attribute__((aligned(16)));
} array_voice_frame_t;
static QueueHandle_t array_inputs, array_outputs;
static TaskHandle_t array_worker, capture_worker;
static vad_handle_t vad;
static const esp_wn_iface_t *wake;
static model_iface_data_t *wake_model;
static int wake_frame, wake_used;
static const int16_t wake_silence[MAX_FRAME];
typedef enum { LISTEN_NONE, LISTEN_CONVERSATION, LISTEN_ASR_ONLY, LISTEN_ASR_COMPARE } listen_mode_t;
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
static atomic_int volume;
static uint32_t turn_id;
static uint32_t next_id;
static bool dialog_active, dialog_hands_free;
static uint32_t bearing_turn;
static int bearing_degrees;
static dialog_window_t dialog_window;
static bool response_pending;
static unsigned reset_capture;
static struct {
    const uint8_t *clip;
    size_t read, length, start_samples;
    uint32_t id, wake_dialog_id, paused_id, approach_id;
    int64_t first_rx, last_rx, buffer_since, longest_gap_us;
    size_t buffer_initial_samples;
    uint32_t generation, submitted_eof;
    unsigned tone_sample;
    bool active, ended, started, isolated, buffering, in_flight, cloud_stream;
} play;
static uint32_t finished_approach_prompt;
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
static int16_t *preroll, *unseparated_preroll;
static struct {
    speech_observation_t observation;
    bool has_raw_copy, voiced;
} *preroll_meta;

static const int16_t *raw_preroll_frame(unsigned index)
{
    return (preroll_meta[index].has_raw_copy ? unseparated_preroll : preroll) + index * frame;
}
// Task-side buffers. The I2S driver owns separate DMA buffers in internal RAM.
static struct {
    int32_t rx[MAX_FRAME * 2], tx[MAX_FRAME * 2];
    int16_t wake[2048] __attribute__((aligned(16)));
    int16_t wake_aligned[MAX_FRAME];
    int16_t mic_l[MAX_FRAME], mic_r[MAX_FRAME];
    int16_t mono[MAX_FRAME] __attribute__((aligned(16)));
    int16_t reference[MAX_FRAME] __attribute__((aligned(16)));
    int16_t clean[MAX_FRAME] __attribute__((aligned(16)));
    int16_t outgoing[MAX_FRAME];
    array_voice_frame_t array_output;
    // Queue copies owned by the array worker, separate from the capture task.
    array_mic_frame_t worker_input;
    array_voice_frame_t worker_output;
} *audio_buffers;
static int16_t *array_input;
static array_mic_frame_t *array_history;
static speaker_output_t speaker_output;

const char *direction_name(direction_t direction)
{
    const char *names[] = {"unknown", "left", "center", "right"};
    return direction >= DIR_UNKNOWN && direction <= DIR_RIGHT ? names[direction] : "unknown";
}

audio_status_t audio_status(bool stack_usage)
{
    taskENTER_CRITICAL(&state_lock);
    audio_status_t copy = telemetry;
    bool workers_ready = initialized;
    int64_t now = esp_timer_get_time();
    int64_t remaining_us = now >= dialog_window.opens_us ? dialog_window.expires_us - now : 0;
    copy.followup_ms = remaining_us > 0 ? (int)((remaining_us + 999) / 1000) : 0;
    taskEXIT_CRITICAL(&state_lock);
    taskENTER_CRITICAL(&reference_lock);
    copy.i2s_tx_queue_overruns = tx_queue_overruns;
    copy.i2s_rx_queue_overruns = rx_queue_overruns;
    copy.speaker_pcm_peak = speaker_pcm_peak;
    taskEXIT_CRITICAL(&reference_lock);
    copy.command_queue_overruns = voice_commands_overruns();
    if (stack_usage && workers_ready) {
        // IDF reports the smallest free stack in bytes since each task started.
        copy.capture_stack_free = uxTaskGetStackHighWaterMark(capture_worker);
        if (array_worker) copy.array_stack_free = uxTaskGetStackHighWaterMark(array_worker);
    }
    return copy;
}

const char *playback_result_name(playback_result_t result)
{
    const char *names[] = {"none", "complete", "wake_word", "manual", "i2s_error", "timeout",
                           "network_lost", "cloud_error", "voice"};
    return names[result >= PLAYBACK_NONE && result <= PLAYBACK_VOICE ? result : PLAYBACK_NONE];
}

static bool send_event(uplink_type_t type, uint32_t id, direction_t direction);

static void clear_play(playback_result_t result)
{
    if (play.approach_id) {
        finished_approach_prompt = play.approach_id;
        if (turn_id == play.approach_id) response_pending = false;
        play.approach_id = 0;
    }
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

bool audio_listen_once(bool asr_only, bool compare_asr)
{
    if (!network_ready()) return false;
    taskENTER_CRITICAL(&state_lock);
    bool accepted = initialized && !telemetry.listening && !force_listen;
    if (accepted) {
        if (!asr_only) force_listen = LISTEN_CONVERSATION;
        else force_listen = compare_asr ? LISTEN_ASR_COMPARE : LISTEN_ASR_ONLY;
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
        dialog_active = false;
        dialog_hands_free = false;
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

int audio_turn_bearing(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    int angle = id && id == turn_id && id == bearing_turn ? bearing_degrees : 0;
    taskEXIT_CRITICAL(&state_lock);
    return angle;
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

bool audio_begin_cloud_play(uint32_t id, bool websocket)
{
    return begin_play(id, false, websocket ? STREAM_PLAY_START_SAMPLES : PLAY_START_SAMPLES, true, NULL);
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

static bool push_play(uint32_t id, const void *data, size_t size, const atomic_bool *cancelled)
{
    if (!size || size % 2 || size > MAX_WIRE_BYTES) return false;
    taskENTER_CRITICAL(&state_lock);
    size_t count = size / sizeof(int16_t);
    bool accepted = (!cancelled || !atomic_load(cancelled)) && play.active && play.id == id && !play.ended &&
                    count <= PLAY_CAPACITY - play.length;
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

#define CUE_ASSET(n) \
    extern const uint8_t cue_##n##_start[] asm("_binary_wake_" #n "_pcm_start"); \
    extern const uint8_t cue_##n##_end[] asm("_binary_wake_" #n "_pcm_end")
CUE_ASSET(1);
CUE_ASSET(2);
CUE_ASSET(3);
CUE_ASSET(4);
#undef CUE_ASSET

static bool start_cue_locked(const uint8_t *start, const uint8_t *end)
{
    size_t bytes = end - start;
    bool accepted = initialized && !play.active && !telemetry.listening && bytes && bytes % 2 == 0;
    if (accepted) {
        play.clip = start;
        play.id = WAKE_CUE_ID;
        play.wake_dialog_id = 0;
        play.read = 0;
        play.length = bytes / sizeof(int16_t);
        play.last_rx = esp_timer_get_time();
        play.active = play.ended = play.isolated = true;
        play.started = play.buffering = false;
    }
    return accepted;
}

static bool wake_feedback_locked(void)
{
    static const struct { const uint8_t *start, *end; } clips[] = {
        {cue_1_start, cue_1_end}, {cue_2_start, cue_2_end},
        {cue_3_start, cue_3_end}, {cue_4_start, cue_4_end},
    };
    unsigned clip = telemetry.wake_cue % (sizeof(clips) / sizeof(clips[0]));
    if (!start_cue_locked(clips[clip].start, clips[clip].end)) return false;
    ++telemetry.wake_cue;
    return true;
}

bool audio_approach_prompt(uint32_t id)
{
    extern const uint8_t start[] asm("_binary_approach_prompt_pcm_start");
    extern const uint8_t end[] asm("_binary_approach_prompt_pcm_end");
    taskENTER_CRITICAL(&state_lock);
    bool accepted = audio_volume() && id && turn_id == id && !force_listen && start_cue_locked(start, end);
    if (accepted) play.approach_id = id;
    taskEXIT_CRITICAL(&state_lock);
    return accepted;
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

static bool acknowledge_for_turn(uint32_t id, bool named, bool missing_direction)
{
    extern const uint8_t direction_start[] asm("_binary_approach_prompt_pcm_start");
    extern const uint8_t direction_end[] asm("_binary_approach_prompt_pcm_end");
    taskENTER_CRITICAL(&state_lock);
    bool accepted = initialized && id && turn_id == id && !play.active && !telemetry.listening && !force_listen;
    if (accepted) {
        dialog_active = true;
        dialog_window = (dialog_window_t){0};
        response_pending = false;
        bool played = false;
        if (audio_volume()) {
            if (named) played = missing_direction ? start_cue_locked(direction_start, direction_end) :
                               start_cue_locked(cue_2_start, cue_2_end);
            else if (aec) played = wake_feedback_locked();
        }
        if (played) {
            play.wake_dialog_id = id;
        } else {
            open_dialog_window(esp_timer_get_time(), 0, true);
        }
    }
    taskEXIT_CRITICAL(&state_lock);
    return accepted;
}

bool audio_rewake_for_turn(uint32_t id)
{
    return acknowledge_for_turn(id, false, false);
}

static bool send_event(uplink_type_t type, uint32_t id, direction_t direction)
{
    uplink_t packet = {.type = type, .id = id, .direction = direction};
    return cloud_uplink(&packet);
}

static bool send_pcm(uint32_t id, const int16_t *pcm, const int16_t *unseparated)
{
    uplink_t packet = {.type = UP_AUDIO, .id = id, .bytes = (uint16_t)(2 * frame),
                       .pcm = pcm, .unseparated_pcm = unseparated};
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
            if (drained && dialog_active) {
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
    uint32_t approach = finished_approach_prompt;
    finished_approach_prompt = 0;
    taskEXIT_CRITICAL(&state_lock);

    if (approach) nav_approach_prompt_done(approach, now + WAKE_CUE_TAIL_US);
    if (completed != TEST_TONE_ID && completed != WAKE_CUE_ID) {
        send_event(drained ? UP_PLAY_DONE : UP_PLAY_ABORT, completed, DIR_UNKNOWN);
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

static void disable_mic_array(void)
{
    if (array_worker) vTaskDeleteWithCaps(array_worker);
    if (array_inputs) vQueueDeleteWithCaps(array_inputs);
    if (array_outputs) vQueueDeleteWithCaps(array_outputs);
    if (array_data) array_afe->destroy(array_data);
    array_worker = NULL;
    array_inputs = array_outputs = NULL;
    array_data = NULL;
    free(array_input);
    free(array_history);
    array_input = NULL;
    array_history = NULL;
    free(unseparated_preroll);
    unseparated_preroll = NULL;
}

static void mic_array_task(void *unused)
{
    (void)unused;
    array_mic_frame_t *input = &audio_buffers->worker_input;
    array_voice_frame_t *output = &audio_buffers->worker_output;
    uint32_t next_input = 0;
    int used = 0;
    while (xQueueReceive(array_inputs, input, portMAX_DELAY) == pdTRUE) {
        if (input->sequence != next_input) {
            // Keep the enhanced output on the same timeline as its raw input.
            array_afe->reset_buffer(array_data);
            used = 0;
            output->sequence = input->sequence;
        }
        next_input = input->sequence + 1;
        memcpy(array_input + 2 * used, input->samples, 2 * frame * sizeof(int16_t));
        used += frame;
        if (used < array_feed_samples) continue;
        used = 0;
        array_afe->feed(array_data, array_input);
        for (int fetched = 0; fetched < array_feed_samples; fetched += frame) {
            afe_fetch_result_t *result = array_afe->fetch_with_delay(array_data, 0);
            if (!result || result->ret_value != ESP_OK || !result->data) break;
            if (result->data_size != frame * sizeof(int16_t)) break;
            memcpy(output->samples, result->data, frame * sizeof(int16_t));
            xQueueSend(array_outputs, output, 0);
            ++output->sequence;
        }
        vTaskDelay(1);
    }
    vTaskDeleteWithCaps(NULL);
}

static void setup_mic_array(srmodel_list_t *models)
{
    afe_config_t *config = afe_config_init("MM", models, AFE_TYPE_SR, AFE_MODE_LOW_COST);
    if (!config) {
        ESP_LOGW("audio", "Microphone array config unavailable");
        return;
    }
    // WakeNet uses the original mix and the rover supplies synchronized AEC.
    // This AFE only separates the two microphones for speech processing.
    config->aec_init = config->vad_init = config->wakenet_init = false;
    config->ns_init = config->agc_init = false;
    config->se_init = true;
    config->fixed_output_channel = false;
    config->afe_perferred_core = 0;
    config->afe_ringbuf_size = 8;
    config->memory_alloc_mode = AFE_MEMORY_ALLOC_MORE_PSRAM;
    array_input = heap_caps_aligned_alloc(16, ARRAY_MAX_CHUNK * 2 * sizeof(int16_t),
                                          MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    array_history = heap_caps_calloc(ARRAY_DELAY_FRAMES + 1, sizeof(*array_history), MALLOC_CAP_SPIRAM);
    array_afe = esp_afe_handle_from_config(config);
    if (array_afe && array_input && array_history) array_data = array_afe->create_from_config(config);
    afe_config_free(config);
    if (!array_data) {
        ESP_LOGW("audio", "Microphone array initialization failed");
        disable_mic_array();
        return;
    }
    array_feed_samples = array_afe->get_feed_chunksize(array_data);
    int fetch = array_afe->get_fetch_chunksize(array_data);
    int channels = array_afe->get_feed_channel_num(array_data);
    if (array_feed_samples <= 0 || array_feed_samples > ARRAY_MAX_CHUNK ||
        array_feed_samples % frame || fetch != frame || channels != 2) {
        ESP_LOGW("audio", "Microphone array unsupported frame layout (%d in, %d out, %d channels)",
                 array_feed_samples, fetch, channels);
        disable_mic_array();
        return;
    }
    array_inputs = xQueueCreateWithCaps(ARRAY_DELAY_FRAMES, sizeof(array_mic_frame_t), MALLOC_CAP_SPIRAM);
    array_outputs = xQueueCreateWithCaps(ARRAY_DELAY_FRAMES + 1, sizeof(array_voice_frame_t), MALLOC_CAP_SPIRAM);
    if (!array_inputs || !array_outputs ||
        xTaskCreatePinnedToCoreWithCaps(mic_array_task, "mic_array", 7168, NULL, 2, &array_worker,
                                        0, MALLOC_CAP_SPIRAM) != pdPASS) {
        ESP_LOGW("audio", "Microphone array worker unavailable");
        disable_mic_array();
        return;
    }
    ESP_LOGI("audio", "Microphone array enhancement ready (%d in, %d out)", array_feed_samples, fetch);
}

static bool enhance_mic_array(bool live_mics, bool run_afe, bool gap)
{
    static uint32_t sequence;
    static unsigned buffered, skipped;
    static bool pending_output;
    const unsigned slots = ARRAY_DELAY_FRAMES + 1;
    if (gap) {
        sequence += slots;
        buffered = skipped = 0;
        pending_output = false;
    }
    array_mic_frame_t *current = &array_history[sequence % slots];
    current->sequence = sequence++;
    current->live = live_mics;
    for (int i = 0; i < frame; ++i) {
        current->samples[2 * i] = audio_buffers->mic_l[i];
        current->samples[2 * i + 1] = audio_buffers->mic_r[i];
    }
    if (run_afe) {
        // Prime the first feed chunk from real history on an idle-to-speech
        // transition. Only previously skipped frames can be replayed.
        unsigned prime = array_feed_samples / frame - 1;
        if (prime > skipped) prime = skipped;
        for (unsigned back = prime; back; --back) {
            const array_mic_frame_t *old = &array_history[(current->sequence - back) % slots];
            if (!old->live) xQueueSend(array_inputs, old, 0);
        }
        xQueueSend(array_inputs, current, 0);
        skipped = 0;
    } else if (skipped < ARRAY_DELAY_FRAMES) {
        ++skipped;
    }
    // The recognizers get a fixed delay. If enhancement has not arrived by
    // this frame's deadline, supply the raw samples with the same timestamp.
    uint32_t expected = current->sequence - ARRAY_DELAY_FRAMES;
    const array_mic_frame_t *raw = buffered == ARRAY_DELAY_FRAMES ? &array_history[expected % slots] : NULL;
    bool take_delayed = !live_mics && raw && !raw->live;
    if (take_delayed) {
        for (int i = 0; i < frame; ++i) {
            audio_buffers->mic_l[i] = raw->samples[2 * i];
            audio_buffers->mic_r[i] = raw->samples[2 * i + 1];
            audio_buffers->mono[i] = (int16_t)(((int)audio_buffers->mic_l[i] + audio_buffers->mic_r[i]) / 2);
        }
    } else if (!live_mics) {
        // Also prime after leaving live capture. Replaying those three frames
        // would feed the speaker tail or the end of the previous turn twice.
        memset(audio_buffers->mic_l, 0, frame * sizeof(int16_t));
        memset(audio_buffers->mic_r, 0, frame * sizeof(int16_t));
        memset(audio_buffers->mono, 0, frame * sizeof(int16_t));
    }
    if (!raw) {
        ++buffered;
        return false;
    }
    while (pending_output || xQueueReceive(array_outputs, &audio_buffers->array_output, 0) == pdTRUE) {
        int32_t difference = (int32_t)(audio_buffers->array_output.sequence - expected);
        pending_output = difference > 0;
        if (pending_output) break;
        if (difference == 0) return take_delayed;
    }
    return false;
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

static voice_command_t current_voice_command(voice_match_t match)
{
    voice_command_t command = match.command;
    action_t refused = match.refused_action;
    if (command == VOICE_CMD_NON_MOTION && refused != STOP) {
        motion_status_t chassis = motion_status();
        if ((chassis.moving || chassis.result == MOTION_RUNNING) && chassis.action == refused) return VOICE_CMD_STOP;
    }
    return command;
}

static bool capture_needs_raw(bool active, bool moving, bool stop_only,
                              int processed_rms, int raw_rms, int gate)
{
    return active && !moving && !stop_only && processed_rms < gate && raw_rms >= gate;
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
    // Keep model time moving through playback and forced recordings. The
    // WN9 quantized model crashes in its optional clean() implementation.
    if (!pcm) pcm = wake_silence;
    bool detected = false;
    for (int offset = 0; offset < frame;) {
        int count = wake_frame - wake_used;
        if (count > frame - offset) count = frame - offset;
        memcpy(audio_buffers->wake + wake_used, pcm + offset, count * sizeof(int16_t));
        wake_used += count;
        offset += count;
        if (wake_used == wake_frame) {
            pcm_raise_wake(audio_buffers->wake, wake_frame, gain_floor_rms);
            detected |= wake->detect(wake_model, audio_buffers->wake) > 0;
            wake_used = 0;
        }
    }
    return detected;
}

static direction_t direction_from_lag(int lag)
{
    if (lag == SPEECH_LAG_UNKNOWN) return DIR_UNKNOWN;
    return lag > 0 ? DIR_LEFT : lag < 0 ? DIR_RIGHT : DIR_CENTER;
}

static int speech_angle(const speech_bearing_t *bearing, int side)
{
    if (!side || side == SPEECH_LAG_UNKNOWN) return 0;
    return mic_bearing_degrees(speech_approach_offset(bearing, side), robot_config.mic_spacing_mm);
}

static speech_focus_t focus_from_wake(unsigned ring, unsigned available, int block_ms)
{
    speech_observation_t recent[64];
    unsigned count = (WAKE_FOCUS_MS + block_ms - 1) / block_ms;
    if (count > available) count = available;
    if (count > sizeof(recent) / sizeof(recent[0])) count = sizeof(recent) / sizeof(recent[0]);
    for (unsigned i = 0; i < count; ++i) {
        recent[i] = preroll_meta[(ring + preroll_capacity - count + i) % preroll_capacity].observation;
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
        send_event(UP_ABORT, capture, DIR_UNKNOWN);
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
    if (ok && !block.pcm) return;
    uint32_t eof = completed_descriptors();
    uint32_t begin = 0, abort = 0;
    taskENTER_CRITICAL(&state_lock);
    if (!ok) ++telemetry.i2s_tx_errors;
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
            clear_play(PLAYBACK_I2S_ERROR);
        }
    }
    taskEXIT_CRITICAL(&state_lock);
    if (begin) {
        uplink_t start = {.type = UP_PLAY_BEGIN, .id = begin, .at_ms = esp_timer_get_time() / 1000};
        cloud_uplink(&start);
    }
    if (abort) send_event(UP_PLAY_ABORT, abort, DIR_UNKNOWN);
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
    int quiet_ms = 0, wake_quiet_ms = 0, capture_ms = 0, speech_ms = 0, capture_peak = 0;
    dialog_voice_t driving_voice = {0};
    unsigned driving_frames = 0, dialog_frames = 0, nearby_frames = 0, name_frames = 0;
    dialog_voice_t nearby_voice = {0}, name_voice = {0};
    voice_noise_t voice_noise = {0}, wake_left_noise = {0}, wake_right_noise = {0}, wake_mix_noise = {0};
    int raised_ms = 0;
    wake_mic_t wake_mic = {0};
    wake_mix_t wake_mix = {0};
    bool heard_wake = false;
    int64_t last_keyword_at = 0;
    speech_focus_t focus = {0};
    pcm_highpass_t left_filter = {0}, right_filter = {0};
    int block_ms = frame * 1000 / SAMPLE_RATE;
    int64_t echo_until = 0, isolated_until = 0, next_wake = 0, direction_at = 0;
    uint32_t barge_id = 0, wake_reply_turn = 0;
    barge_in_t barge = {0};
    uint32_t last_speech_ms = 0;
    direction_t last_direction = DIR_UNKNOWN;
    speech_bearing_t command_bearing = {0}, approach_bearing = {0};
    bool approach_was_moving = false;
    bool was_speaking = false, was_wake_cue = false;
    unsigned direction_votes[DIR_RIGHT + 1] = {0};
    unsigned barge_votes[DIR_RIGHT + 1] = {0};
    uint32_t active = 0;
    bool capture_can_rewake = false, capture_uploaded = false, capture_local = false, capture_only_stop = false;
    bool capture_followup = false, capture_live_mics = false, capture_hands_free = false;
    bool capture_name_probe = false, capture_cross_speech = false;
    unsigned decode_end = 0;
    int64_t decode_deadline = 0;
    uint32_t probe_turn = 0;
    int focus_shift_ms = 0, capture_preroll_ms = 0, wake_at_ms = 0;
    int command_lead_ms = 0;
    int probe_ms = 0, probe_quiet_ms = 0;
    int array_hold_ms = ARRAY_SPEECH_HOLD_MS;
    bool prior_speech = false;
    uint32_t seen_overruns = 0;
    bool input_gap = false;
    const bool local_commands = audio_local_commands_ready();
    while (true) {
        size_t bytes = 0;
        if (i2s_channel_read(rx, audio_buffers->rx, frame * 8, &bytes, 100) != ESP_OK || bytes != frame * 8) {
            read_reference(NULL, 0);
            input_gap = true;
            capture_io_fault(active, false);
            active = 0;
            vTaskDelay(pdMS_TO_TICKS(10));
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
            wake_mix = (wake_mix_t){0};
            wake_mic = (wake_mic_t){0};
            raised_ms = 0;
            probe_ms = probe_quiet_ms = 0;
            driving_frames = dialog_frames = nearby_frames = name_frames = 0;
            nearby_voice = (dialog_voice_t){0};
            name_voice = (dialog_voice_t){0};
            driving_voice = (dialog_voice_t){0};
            command_bearing = approach_bearing = (speech_bearing_t){0};
            barge = (barge_in_t){0};
            memset(barge_votes, 0, sizeof(barge_votes));
            voice_commands_reset();
            left_filter = right_filter = (pcm_highpass_t){0};
            direction_at = 0;
            focus = (speech_focus_t){0};
            prior_speech = false;
            next_wake = esp_timer_get_time() + WAKE_DRAIN_US;
            taskENTER_CRITICAL(&state_lock);
            play.paused_id = 0;
            dialog_window.voice = (dialog_voice_t){0};
            taskEXIT_CRITICAL(&state_lock);
        }
        int64_t now = esp_timer_get_time();
        bool name_mode = robot_config.wake_mode == VOICE_WAKE_NAME;
        taskENTER_CRITICAL(&state_lock);
        uint32_t playback_id = play.active ? play.id : 0;
        uint32_t observed_turn = turn_id;
        bool playing = play.active, speaking = telemetry.speaking, isolated = playing && play.isolated;
        uint32_t reply_turn = playing && playback_id == WAKE_CUE_ID ? play.wake_dialog_id : 0;
        bool dialog_waiting = dialog_active && dialog_window.expires_us > now;
        bool followup_window = dialog_waiting && turn_id == wake_reply_turn;
        bool manual_listen = force_listen != LISTEN_NONE;
        bool restricted_play = dialog_hands_free && playback_id == turn_id;
        taskEXIT_CRITICAL(&state_lock);

        for (int i = 0; i < frame; ++i) {
            audio_buffers->mic_l[i] = pcm_highpass(&left_filter, mic_sample(audio_buffers->rx[i * 2]));
            audio_buffers->mic_r[i] = pcm_highpass(&right_filter, mic_sample(audio_buffers->rx[i * 2 + 1]));
            audio_buffers->mono[i] = ((int)audio_buffers->mic_l[i] + audio_buffers->mic_r[i]) / 2;
        }
        if (was_speaking && !speaking) echo_until = now + (was_wake_cue ? WAKE_CUE_TAIL_US : ECHO_TAIL_US);
        was_speaking = speaking;
        was_wake_cue = playback_id == WAKE_CUE_ID;
        if (isolated) isolated_until = now + (was_wake_cue ? WAKE_CUE_TAIL_US : ECHO_TAIL_US);
        bool allow_voice_trigger = now >= isolated_until;
        bool echo_path = speaking || now < echo_until;
        if (reply_turn) wake_reply_turn = reply_turn;
        bool wake_reply = !active && aec && (reply_turn || (!playing && followup_window &&
            (echo_path || barge.candidate_ms || barge.silence_ms)));
        bool use_reference = aec && (playing || echo_path || wake_reply);
        int render_peak = read_reference(use_reference ? audio_buffers->reference : NULL,
                                         (unsigned)robot_config.ref_delay);
        if (use_reference) {
            aec_process(aec, audio_buffers->mono, audio_buffers->reference, audio_buffers->clean);
        }
        // Ordinary TTS and wake acknowledgements both use the current DMA
        // frame for AEC, two-mic confirmation and the recording that follows.
        bool live_mics = playing || echo_path || wake_reply || (!active && dialog_waiting) ||
                         (active && capture_live_mics);
        uint32_t tracking_sound = nav_sound_turn();
        motion_status_t chassis = (local_commands || focus.rms || active || tracking_sound) ?
                                  motion_status() : (motion_status_t){0};
        bool moving = chassis.moving;
        bool listening = active || manual_listen || dialog_waiting || tracking_sound || moving || nav_continuous_active();
        bool run_afe = array_speech_needed(&array_hold_ms, block_ms, listening, prior_speech);
        bool enhanced = array_data && enhance_mic_array(live_mics, run_afe && !echo_path && !live_mics, input_gap);
        bool ready = network_ready();
        bool can_barge = !name_mode && (wake_reply ? ready || local_commands :
            ready && aec && speaking && !isolated && !restricted_play && allow_voice_trigger &&
            robot_config.barge && robot_config.wake_mode != VOICE_WAKE_EVERY_TURN);
        uint32_t probe_id = wake_reply ? wake_reply_turn : playback_id;
        if (!can_barge || probe_id != barge_id || wake_reply != barge.wake_reply) {
            barge = (barge_in_t){.wake_reply = wake_reply};
            memset(barge_votes, 0, sizeof(barge_votes));
            barge_id = can_barge ? probe_id : 0;
        }
        int render_level = wake_reply ? render_peak : can_barge ? pcm_rms(audio_buffers->reference, frame) : 0;
        barge_in_reference(&barge, render_level, block_ms);
        bool near_check = barge_in_near_mic(&barge);
        int left = pcm_rms(audio_buffers->mic_l, frame), right = pcm_rms(audio_buffers->mic_r, frame);
        const int16_t *voice = audio_buffers->mono;
        if ((echo_path || wake_reply) && aec && !near_check) voice = audio_buffers->clean;
        else if (!echo_path && left > right * 2) voice = audio_buffers->mic_l;
        else if (!echo_path && right > left * 2) voice = audio_buffers->mic_r;
        else if (!echo_path && enhanced && left > 12 && right > 12) {
            voice = audio_buffers->array_output.samples;
        }
        const int16_t *unseparated = voice == audio_buffers->array_output.samples ? audio_buffers->mono : voice;
        int level = voice == audio_buffers->mic_l ? left : voice == audio_buffers->mic_r ? right : pcm_rms(voice, frame);
        int focus_level = unseparated == voice ? level : pcm_rms(unseparated, frame);
        int mix_rms = unseparated == audio_buffers->mono ? focus_level : pcm_rms(audio_buffers->mono, frame);
        bool both_above_noise = voice_wake_signal_present(&wake_left_noise, left) &&
                                voice_wake_signal_present(&wake_right_noise, right);
        bool aligned = false;
        if (!playing && !echo_path) {
            // A delayed pair can cancel in mono before VAD ever opens a name
            // or follow-up capture. Share the aligned samples with WakeNet.
            int stronger = left > right ? left : right;
            int delay = 0;
            if (both_above_noise && stronger < 1400 && 2 * left <= 3 * right &&
                2 * right <= 3 * left && 5 * mix_rms < 4 * stronger) {
                delay = estimate_wake_mix_lag(audio_buffers->mic_l, audio_buffers->mic_r,
                                              frame, robot_config.mic_spacing_mm);
            }
            aligned = pcm_align_wake_mix(&wake_mix, audio_buffers->mic_l, audio_buffers->mic_r,
                                         frame, delay, audio_buffers->wake_aligned);
            if (aligned && !moving && unseparated == audio_buffers->mono) {
                unseparated = audio_buffers->wake_aligned;
                focus_level = pcm_rms(unseparated, frame);
                if (voice == audio_buffers->mono || level < focus_level) {
                    voice = unseparated;
                    level = focus_level;
                }
            }
        } else {
            wake_mix = (wake_mix_t){0};
        }
        if (!active && !playing && !echo_path) {
            bool raised = !moving && wake_mix_noise.count >= 16 &&
                (voice_wake_signal_present(&wake_mix_noise, mix_rms) || both_above_noise);
            if (voice_sample_background(&raised_ms, raised, block_ms)) {
                voice_noise_sample(&voice_noise, level);
                voice_noise_sample(&wake_left_noise, left);
                voice_noise_sample(&wake_right_noise, right);
                voice_noise_sample(&wake_mix_noise, mix_rms);
            }
        } else raised_ms = 0;
        listen_mode_t forced;
        uint32_t old = 0;
        bool reset = false;
        taskENTER_CRITICAL(&state_lock);
        bool focused_dialog = wake_reply || (active ? (heard_wake || capture_followup || capture_hands_free || capture_name_probe) :
            now >= dialog_window.opens_us && now < dialog_window.expires_us);
        int focus_rms = focused_dialog ? focus.rms : 0;
        int voice_gate = active || focus_rms ? voice_capture_gate(&voice_noise, robot_config.vad_rms, focus_rms) :
                                             voice_noise_gate(&voice_noise, robot_config.vad_rms);
        if (capture_needs_raw(active != 0, moving, capture_only_stop, level, focus_level, voice_gate)) {
            // Separation can attenuate the caller. Use the synchronized raw
            // track for this frame; VAD, speaker focus and the same gate apply.
            voice = unseparated;
            level = focus_level;
        }
        if (seen_reset != reset_capture) {
            seen_reset = reset_capture;
            reset = true;
            old = interrupted_id;
            interrupted_id = 0;
        }
        forced = force_listen;
        force_listen = LISTEN_NONE;
        if (voice == audio_buffers->array_output.samples) ++telemetry.array_frames;
        if (array_data && !echo_path && left > 12 && right > 12 && left <= right * 2 && right <= left * 2) {
            ++telemetry.array_eligible_frames;
        }
        telemetry.left_rms = left;
        telemetry.right_rms = right;
        telemetry.speech_rms = level;
        telemetry.noise_rms = voice_noise.rms;
        telemetry.voice_gate_rms = voice_gate;
        taskEXIT_CRITICAL(&state_lock);
        int vad_floor = !moving && !playing && !echo_path ? voice_wake_gain_floor(&voice_noise) : 0;
        bool speech_like = signal_is_speech(voice, input_gap, vad_floor);
        input_gap = false;
        prior_speech = speech_like && !echo_path;
        bool voiced = speech_like && level >= voice_gate;
        if (reset) {
            if (active) send_event(UP_ABORT, active, DIR_UNKNOWN);
            if (old) send_event(UP_INTERRUPT, old, DIR_UNKNOWN);
            voice_commands_reset();
            active = 0;
            probe_ms = 0;
            focus = (speech_focus_t){0};
            driving_voice = (dialog_voice_t){0};
            nearby_voice = (dialog_voice_t){0};
            name_voice = (dialog_voice_t){0};
            capture_can_rewake = false;
            heard_wake = false;
            barge = (barge_in_t){0};
            memset(barge_votes, 0, sizeof(barge_votes));
            ring_size = 0;
            wake_used = 0;
            next_wake = now + WAKE_DRAIN_US;
        }

        // Anchor direction and speaker focus to the unseparated audio track.
        bool clean_direction = !playing && !echo_path && allow_voice_trigger;
        speech_observation_t observation = {.rms = clean_direction ? focus_level : 0, .lag = SPEECH_LAG_UNKNOWN};
        int lag;
        bool bilateral_speech = clean_direction && speech_like && both_above_noise;
        bool located_level = focus_level >= voice_gate ||
            (level >= voice_gate && left >= voice_gate / 3 && right >= voice_gate / 3);
        located_level = located_level || bilateral_speech;
        if (clean_direction && speech_like && left > 12 && right > 12 && located_level &&
            estimate_speech_lag(audio_buffers->mic_l, audio_buffers->mic_r, frame, robot_config.mic_spacing_mm, &lag)) {
            observation.lag = lag;
            last_direction = direction_from_lag(lag);
            direction_at = now;
        }
        bool directed_speech = dialog_name_direction(focus, observation);
        bool quiet_caller = dialog_soft_speech(focus, observation, bilateral_speech, moving, name_mode, focused_dialog);
        if (quiet_caller || (bilateral_speech && active && capture_name_probe)) voiced = true;
        if (focus.rms && moving && (!tracking_sound || (name_mode && (chassis.action == LEFT || chassis.action == RIGHT))))
            focus = (speech_focus_t){0};
        if (!active && !playing && echo_path && !wake_reply) {
            ring_size = 0;
        } else {
            preroll_meta[ring].observation = observation;
            preroll_meta[ring].voiced = voiced || (name_mode && bilateral_speech && observation.lag != SPEECH_LAG_UNKNOWN);
            preroll_meta[ring].has_raw_copy = unseparated_preroll && unseparated != voice;
            memcpy(preroll + ring * frame, voice, frame * sizeof(int16_t));
            if (preroll_meta[ring].has_raw_copy) {
                memcpy(unseparated_preroll + ring * frame, unseparated, frame * sizeof(int16_t));
            }
            ring = (ring + 1) % preroll_capacity;
            if (ring_size < preroll_capacity) ++ring_size;
        }

        direction_t frame_direction = direction_from_lag(observation.lag);
        if (moving != approach_was_moving) approach_bearing = (speech_bearing_t){0};
        approach_was_moving = moving;
        if (!tracking_sound || chassis.braking || (moving && chassis.action != FORWARD) || !clean_direction) {
            approach_bearing = (speech_bearing_t){0};
        } else if (frame_direction != DIR_UNKNOWN && (!moving || voiced)) {
            speech_bearing_add(&approach_bearing, tracking_sound, now, observation.lag);
            int lag = speech_approach_lag(&approach_bearing, tracking_sound, now);
            if (lag != SPEECH_LAG_UNKNOWN) {
                bool near = !moving && abs(observation.lag) <= 1 && left <= 2 * right && right <= 2 * left &&
                    left >= voice_noise_gate(&wake_left_noise, 550) && right >= voice_noise_gate(&wake_right_noise, 550);
                nav_observe_sound(tracking_sound, speech_angle(&approach_bearing, lag), near, now);
            }
        }
        direction_t live_direction = direction_at && now - direction_at < 950000 ?
                                     last_direction : DIR_UNKNOWN;
        taskENTER_CRITICAL(&state_lock);
        telemetry.direction = !echo_path ? live_direction : DIR_UNKNOWN;
        taskEXIT_CRITICAL(&state_lock);

        // The automatic follow-up VAD begins recording before the full wake
        // phrase is spoken. Keep feeding that same real audio into WakeNet.
        // Never use playback or its echo tail as keyword input.
        bool check_keyword = !name_mode && allow_voice_trigger && !playing && !echo_path &&
                             (active ? capture_ms < CAPTURE_LIMIT_MS && capture_can_rewake && !heard_wake : now >= next_wake);
        int left_wake_floor = voice_wake_gain_floor(&wake_left_noise);
        int right_wake_floor = voice_wake_gain_floor(&wake_right_noise);
        int wake_floor = voice_wake_gain_floor(&wake_mix_noise);
        const int16_t *wake_input = NULL;
        if (check_keyword) {
            wake_mic_channel_t channel = wake_mic_select(&wake_mic, left, right, mix_rms,
                                                        left_wake_floor, right_wake_floor, block_ms);
            wake_input = audio_buffers->mono;
            if (channel == WAKE_MIC_MIX) {
                if (aligned) {
                    wake_input = audio_buffers->wake_aligned;
                    int side_floor = left_wake_floor > right_wake_floor ? left_wake_floor : right_wake_floor;
                    if (wake_floor < side_floor) wake_floor = side_floor;
                }
            } else {
                wake_input = channel == WAKE_MIC_LEFT ? audio_buffers->mic_l : audio_buffers->mic_r;
                wake_floor = channel == WAKE_MIC_LEFT ? left_wake_floor : right_wake_floor;
            }
        } else {
            wake_mic = (wake_mic_t){0};
        }
        bool detected = keyword_detected(wake_input, wake_floor);
        bool keyword = check_keyword && detected;
        if (keyword) last_keyword_at = esp_timer_get_time();
        if (keyword && !forced && (!active || !heard_wake)) focus = focus_from_wake(ring, ring_size, block_ms);
        // Compensate weak speech after the designated speaker has woken the
        // device. Keep the normal floor for always-on parking detection.
        bool quiet_focus = !moving && ((focus.rms > 0 && focus.rms < 400) || (quiet_caller && focus_level < 400));
        bool rejected = !forced && speech_focus_rejects(focus, observation, !active);
        if (quiet_caller) rejected = false;
        bool quiet_tail = active && voiced && !forced && !moving && !quiet_caller &&
            speech_focus_quiet_tail(focus, observation, quiet_ms);
        if (active) {
            if (capture_name_probe && !focus.located && capture_ms < 380 && voiced) {
                focus = focus_from_wake(ring, ring_size, block_ms);
            }
            // Wake recognition can finish while the next word is already
            // starting. Keep its acoustic tail even if the newly estimated
            // lag disagrees with the initial, short wake sample.
            bool wake_command = heard_wake && capture_ms - capture_preroll_ms < WAKE_CAPTURE_FOCUS_GRACE_MS;
            if (rejected && !wake_command) focus_shift_ms += block_ms;
            else focus_shift_ms = 0;
            rejected = focus_shift_ms >= FOCUS_SHIFT_CONFIRM_MS;
            if (name_mode && (capture_name_probe || capture_followup) && rejected && voiced &&
                observation.lag != SPEECH_LAG_UNKNOWN && focus.located) capture_cross_speech = true;
        }
        taskENTER_CRITICAL(&state_lock);
        if (keyword) ++telemetry.unseparated_wakes;
        telemetry.focus_direction = focus.located ? direction_from_lag(focus.lag) : DIR_UNKNOWN;
        telemetry.focus_rms = focus.rms;
        if (quiet_tail) ++telemetry.quiet_tail_frames;
        if (rejected && voiced && (active || (now >= dialog_window.opens_us && now < dialog_window.expires_us))) {
            ++telemetry.focus_rejected;
        }
        taskEXIT_CRITICAL(&state_lock);
        bool nearby_voiced = voiced;
        if (rejected || quiet_tail) voiced = false;
        if (active) {
            // At the recording cap, preserve the exact PCM endpoint and keep
            // reading DMA while the worker finishes that last submitted frame.
            if (capture_ms < CAPTURE_LIMIT_MS) {
                if (!rejected && !moving && clean_direction && frame_direction != DIR_UNKNOWN &&
                    !speech_focus_rejects(focus, observation, false)) {
                    ++direction_votes[frame_direction];
                    speech_bearing_add(&command_bearing, active, now, observation.lag);
                }
                if (capture_local && keyword && !heard_wake) {
                    voice_commands_reset();
                    decode_end = 0;
                } else if (capture_local) {
                    bool short_control = capture_name_probe || capture_followup || (capture_only_stop && !heard_wake);
                    const int16_t *command_audio = short_control ? unseparated : voice;
                    voice_commands_feed(rejected ? wake_silence : command_audio, quiet_focus, voiced);
                }
                bool new_keyword = capture_can_rewake && keyword && !heard_wake;
                if (new_keyword) {
                    wake_at_ms = capture_ms;
                    last_speech_ms = now / 1000;
                    heard_wake = true;
                    if (capture_hands_free) {
                        taskENTER_CRITICAL(&state_lock);
                        if (turn_id == active) dialog_hands_free = false;
                        taskEXIT_CRITICAL(&state_lock);
                    }
                }
                capture_ms += block_ms;
                if (level > capture_peak) capture_peak = level;
                if (voiced) {
                    decode_end = 0;
                    last_speech_ms = now / 1000;
                    speech_ms += block_ms;
                }
                quiet_ms = dialog_trailing_quiet_ms(quiet_ms, voiced, new_keyword, block_ms);
                if (heard_wake) {
                    // Use the clearer side as evidence for a faint continued command.
                    bool faint_voice = left >= left_wake_floor || right >= right_wake_floor;
                    wake_quiet_ms = dialog_wake_quiet_ms(wake_quiet_ms, voiced, speech_like && !rejected,
                                                        faint_voice, new_keyword, block_ms);
                }
                if (capture_uploaded && !(ready && send_pcm(active, rejected ? wake_silence : voice,
                                                            rejected ? wake_silence : unseparated))) {
                    send_event(UP_ABORT, active, DIR_UNKNOWN);
                    capture_uploaded = false;
                }
            }
            voice_match_t match = capture_local ? voice_commands_snapshot() : (voice_match_t){0};
            voice_command_t candidate = current_voice_command(match);
            int voiced_after_match_ms = (int)match.voiced_after_match_ms;
            bool short_candidate = candidate != VOICE_CMD_NONE && candidate != VOICE_CMD_NON_MOTION;
            int ending_quiet_ms = heard_wake ? wake_quiet_ms : quiet_ms;
            int wake_body_ms = capture_ms - ending_quiet_ms - wake_at_ms;
            bool standalone_wake = dialog_rewake_only(heard_wake, wake_body_ms, candidate != VOICE_CMD_NONE);
            int silence = dialog_capture_silence_ms(heard_wake, speech_ms, short_candidate);
            if (capture_name_probe && match.name_score && !short_candidate && match.voiced_after_name_ms <= 80) silence = 650;
            bool offline_ack = standalone_wake && !ready;
            if (standalone_wake) silence = offline_ack ? DIALOG_OFFLINE_ACK_QUIET_MS : DIALOG_WAKE_ACK_QUIET_MS;
            bool capped = capture_ms >= CAPTURE_LIMIT_MS || (capture_name_probe && !match.name_score &&
                candidate != VOICE_CMD_NAMED_APPROACH && capture_ms >= NAME_PROBE_LIMIT_MS);
            bool ending = capped || ending_quiet_ms >= silence;
            if (!ending) {
                decode_end = 0;
                decode_deadline = 0;
            } else if (!decode_deadline) {
                decode_deadline = now + (offline_ack ? DIALOG_OFFLINE_ACK_DRAIN_US : COMMAND_DRAIN_LIMIT_US);
            }
            // A stalled model must not hold an entire offline turn forever.
            // A pending decoder cannot already have a command (matches are terminal).
            if ((!capture_local && !capture_uploaded) ||
                (ending && (!capture_local || voice_commands_settled(match, &decode_end) ||
                            now >= decode_deadline))) {
                // Wait for the utterance to end. Leave longer phrases and
                // continued speech to ASR even if the decoder found a word.
                int max_command_ms = heard_wake ? WAKE_PREROLL_MS + 1360 : 1550;
                if (candidate == VOICE_CMD_APPROACH || candidate == VOICE_CMD_SUSTAIN) max_command_ms += 450;
                int body_start = heard_wake ? wake_at_ms : command_lead_ms;
                int body_ms = capture_ms - quiet_ms - (body_start > 0 ? body_start : 0);
                int syllables = match.syllables;
                bool confirmed = candidate == VOICE_CMD_STOP || candidate == VOICE_CMD_EMERGENCY ||
                    dialog_motion_confirmed(match.score, body_ms, syllables);
                direction_t whole = speech_direction(direction_votes);
                int corroboration = whole == DIR_CENTER ? 0 : whole == DIR_LEFT ? 1 :
                    whole == DIR_RIGHT ? -1 : heard_wake && focus.located ? focus.lag : SPEECH_LAG_UNKNOWN;
                int64_t speech_end = now - (int64_t)quiet_ms * 1000;
                int lag = speech_bearing_lag(&command_bearing, active, speech_end, corroboration);
                direction_t bearing = direction_from_lag(lag);
                bool call_approach = candidate == VOICE_CMD_APPROACH || candidate == VOICE_CMD_NAMED_APPROACH ||
                                     candidate == VOICE_CMD_CALL_APPROACH;
                if (call_approach && bearing == DIR_UNKNOWN) {
                    lag = speech_approach_lag(&command_bearing, active, speech_end);
                    bearing = direction_from_lag(lag);
                }
                if (whole != DIR_UNKNOWN && whole != bearing &&
                    !(call_approach && whole == DIR_CENTER &&
                      (bearing == DIR_LEFT || bearing == DIR_RIGHT))) bearing = DIR_UNKNOWN;
                if (candidate == VOICE_CMD_APPROACH && match.score < 50) confirmed = false;
                if (candidate == VOICE_CMD_SUSTAIN && match.score < 65) confirmed = false;
                voice_command_t command = short_candidate && confirmed && quiet_ms >= 256 &&
                    capture_ms - quiet_ms <= max_command_ms && voiced_after_match_ms <= 96 ?
                    candidate : VOICE_CMD_NONE;
                // 前景 can sound like 前进. A bare forward match never
                // starts motion until ASR independently confirms it.
                bool bare_forward = candidate == VOICE_CMD_FORWARD && syllables == 2;
                bool acoustic_forward = bare_forward && quiet_ms >= 256 &&
                    dialog_forward_corroboration(match.score, body_ms, voiced_after_match_ms);
                // An embedded "往前走" can be the end of a longer request. Online, let
                // ASR settle short/continuous unless both decoder outputs independently
                // match the short phrase and its duration fits. Offline the exact graph
                // command remains available when its unconstrained string is absent.
                if (candidate == VOICE_CMD_FORWARD && dialog_forward_needs_asr(syllables, body_ms,
                    capture_uploaded, match.raw_match)) command = VOICE_CMD_NONE;
                bool named_turn = capture_name_probe || (name_mode && capture_followup);
                voice_address_t address = NAME_IGNORE;
                if (named_turn) {
                    address = voice_address_result(match, body_ms, capture_followup, !capture_cross_speech, bearing);
                    if (address == NAME_APPROACH) command = VOICE_CMD_APPROACH;
                    else if (capture_name_probe || call_approach || candidate >= VOICE_CMD_NAME ||
                             (address == NAME_IGNORE && command != VOICE_CMD_STOP && command != VOICE_CMD_EMERGENCY))
                        command = VOICE_CMD_NONE;
                }
                int angle = bearing == DIR_UNKNOWN ? 0 : speech_angle(&command_bearing, lag);
                taskENTER_CRITICAL(&state_lock);
                telemetry.listening = false;
                bool same = turn_id == active;
                if (same) {
                    bearing_turn = active;
                    bearing_degrees = angle;
                }
                bool accepted_name = named_turn && address != NAME_IGNORE;
                if (same && accepted_name) dialog_active = true;
                if (same && capture_name_probe && accepted_name) ++telemetry.name_captures;
                bool valid = same && capture_uploaded && speech_ms >= MIN_CAPTURE_VOICE_MS &&
                             (!named_turn || address == NAME_CHAT);
                bool stop_only = capture_only_stop && !heard_wake;
                bool restricted = stop_only || (capture_hands_free && !heard_wake);
                if (!same || (restricted && command != VOICE_CMD_STOP && command != VOICE_CMD_EMERGENCY)) command = VOICE_CMD_NONE;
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
                    named_turn && address == NAME_IGNORE ? "capture_name_ignored" :
                    address == NAME_ACK ? "capture_wake" :
                    same && standalone_wake ? "capture_wake" :
                    valid ? "capture_sent" : capture_local && !ready ? "capture_offline" :
                    capture_uploaded ? "capture_quiet" : "capture_interrupted";
                if (valid && (dialog_active || (stop_only && command == VOICE_CMD_NONE))) response_pending = true;
                taskEXIT_CRITICAL(&state_lock);
                if (accepted_name && !focus.located && lag != SPEECH_LAG_UNKNOWN) {
                    focus.located = true;
                    focus.lag = (int)roundf(speech_approach_offset(&command_bearing, lag));
                }
                // Standalone wake can end with enough voiced tail to look
                // like a follow-up. Offline, give an explicit wake one more
                // chance if the local decoder did not find a command.
                bool can_ack_wake = standalone_wake ||
                    (heard_wake && capture_local && !ready);
                bool name_reply = address == NAME_ACK || address == NAME_LOCATE;
                bool wake_only = same && (name_reply ? acknowledge_for_turn(active, true, address == NAME_LOCATE) :
                    command == VOICE_CMD_NONE && can_ack_wake && (capture_uploaded || capture_local) &&
                    audio_rewake_for_turn(active));
                uplink_t end = {.type = UP_END, .id = active, .at_ms = last_speech_ms,
                                .direction = bearing, .wake_detected = heard_wake,
                                .stop_only = stop_only, .acoustic_forward = acoustic_forward,
                                .followup = capture_followup, .name_confirmed = accepted_name && address == NAME_CHAT,
                                .tail_ms = quiet_ms > 640 ? quiet_ms - 640 : 0, .wake_at_ms = wake_at_ms};
                if (command != VOICE_CMD_NONE) {
                    cloud_local_voice_command(active, command, end.direction, match.move);
                } else if (wake_only) {
                    taskENTER_CRITICAL(&state_lock);
                    int64_t ack_at = esp_timer_get_time();
                    telemetry.wake_ack_ms = name_reply ? (uint32_t)(ack_at / 1000) - last_speech_ms :
                                            (ack_at - last_keyword_at) / 1000;
                    taskEXIT_CRITICAL(&state_lock);
                    ESP_LOGI("voice_cmd", "%s acknowledged", name_reply ? "Name" : "Wake");
                    send_event(UP_LOCAL_REWAKE, active, DIR_UNKNOWN);
                } else if (named_turn) {
                    if (!valid || !cloud_uplink(&end)) {
                        send_event(UP_ABORT, active, DIR_UNKNOWN);
                        if (same && (accepted_name || capture_followup)) audio_offer_followup(active);
                    }
                } else if (same && capture_local && !ready) {
                    audio_offer_followup(active);
                } else if (!valid || !cloud_uplink(&end)) {
                    send_event(UP_ABORT, active, DIR_UNKNOWN);
                    if (same && stop_only) audio_end_dialog(active);
                    else if (same && ready) audio_offer_followup(active);
                    else audio_cancel_turn(active);
                }
                if (capture_local) voice_commands_reset();
                active = 0;
                capture_can_rewake = false;
                heard_wake = false;
                ring_size = 0;
                next_wake = now + (capture_name_probe && address == NAME_IGNORE ? 64000 : 350000);
            }
            continue;
        }

        bool stop_probe = local_commands && !forced && !keyword &&
            (moving || nav_continuous_active()) && allow_voice_trigger &&
            (!echo_path || (speaking && aec && !isolated));
        bool probe_voice = stop_probe && speech_like && (echo_path ?
            pcm_rms(audio_buffers->clean, frame) >= robot_config.barge_rms :
            focus_level >= voice_capture_gate(&voice_noise, robot_config.vad_rms, 0));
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
                if (!echo_path && ring_size > 1) {
                    unsigned previous = (ring + preroll_capacity - 2) % preroll_capacity;
                    voice_commands_feed(raw_preroll_frame(previous), false, false);
                }
            }
            probe_ms += block_ms;
            probe_quiet_ms = probe_voice ? 0 : probe_quiet_ms + block_ms;
            voice_commands_feed(echo_path ? audio_buffers->clean : unseparated, false, probe_voice);
            if (probe_voice) decode_end = 0;
            voice_match_t match = voice_commands_snapshot();
            if ((probe_quiet_ms >= 288 && voice_commands_settled(match, &decode_end)) ||
                (probe_ms >= 3600 && probe_quiet_ms < 288)) {
                voice_command_t recognized = current_voice_command(match);
                bool stop = probe_quiet_ms >= 288 && (recognized == VOICE_CMD_STOP || recognized == VOICE_CMD_EMERGENCY);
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
                    taskEXIT_CRITICAL(&state_lock);
                    if (previous) send_event(UP_INTERRUPT, previous, DIR_UNKNOWN);
                    cloud_local_voice_command(id, recognized, live_direction, VOICE_MOVE_AUTO);
                    ring_size = 0;
                    continue;
                }
            }
        }

        int threshold = wake_reply ? voice_gate : robot_config.barge_rms;
        int weaker_mic = left < right ? left : right;
        // AEC supplies the onset level. Both mics must hear the candidate,
        // but an uncertain angle should never hide a spoken interruption.
        int min_level = near_check ? barge_in_confirm_level(threshold) : threshold;
        bool barge_speech = can_barge && speech_like && weaker_mic >= min_level / 2;
        if (near_check && barge_speech && level >= min_level) {
            speech_observation_t near = {.rms = level, .lag = SPEECH_LAG_UNKNOWN};
            if (estimate_speech_lag(audio_buffers->mic_l, audio_buffers->mic_r, frame,
                                    robot_config.mic_spacing_mm, &lag)) near.lag = lag;
            barge_speech = !speech_focus_rejects(focus, near, true);
            if (barge_speech) ++barge_votes[direction_from_lag(near.lag)];
        }
        bool was_checking = barge.silence_ms != 0;
        bool voice_barge = can_barge && barge_in_step(&barge, level, barge_speech,
                                                      threshold, block_ms);
        if (was_checking && !barge.silence_ms) memset(barge_votes, 0, sizeof(barge_votes));
        bool listen_idle = (robot_config.wake_mode == VOICE_WAKE_NEARBY || (name_mode && local_commands)) &&
                           (ready || local_commands) && !playing && !echo_path && allow_voice_trigger &&
                           !forced && !keyword && control_hands_free_idle();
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
        bool driving = nav_continuous_active();
        bool drive_question = !name_mode && (ready || local_commands) && driving && !response_pending && now >= next_wake &&
            !playing && !echo_path && allow_voice_trigger && !forced && !keyword;
        driving_frames = candidate_frame_count(driving_frames, &driving_voice);
        dialog_frames = candidate_frame_count(dialog_frames, &dialog_window.voice);
        bool driving_speech = dialog_voice_step(&driving_voice, drive_question, voiced, block_ms,
            DIALOG_START_MS);
        bool next_question = dialog_wait_step(&dialog_window, now,
            (ready || local_commands) && !playing && !echo_path && allow_voice_trigger && !forced && !keyword,
            voiced && (!name_mode || directed_speech), block_ms);
        bool reply_command = !forced && !keyword && same_reply &&
            (voice_barge || (next_question && (barge.candidate_ms || barge.silence_ms)));
        bool after_reply = next_question && !forced && !keyword && !play.active &&
            wake_reply_turn && wake_reply_turn == turn_id;
        nearby_frames = candidate_frame_count(nearby_frames, &nearby_voice);
        bool hands_free = dialog_near_step(&nearby_voice, !name_mode && listen_idle && !play.active && !response_pending &&
            !next_question && !voice_barge && !driving_speech && now >= next_wake,
            nearby_voiced, observation.lag, left, right, &wake_left_noise, &wake_right_noise, block_ms);
        name_frames = candidate_frame_count(name_frames, &name_voice);
        bool name_probe = dialog_voice_step(&name_voice, name_mode && listen_idle && !play.active && !response_pending &&
            !dialog_waiting && !next_question && !driving_speech && now >= next_wake,
            nearby_voiced || (bilateral_speech && frame_direction != DIR_UNKNOWN), block_ms, DIALOG_START_MS);
        if (forced || keyword || voice_barge || next_question || driving_speech || hands_free || name_probe) {
            if (forced) focus = (speech_focus_t){0};
            if (hands_free || name_probe) {
                unsigned onset = name_probe ? name_frames : nearby_frames;
                unsigned available = onset < ring_size ? onset : ring_size;
                focus = focus_from_wake(ring, available, block_ms);
            }
            direction_t direction = voice_barge ? speech_direction(barge_votes) : !echo_path ? live_direction : DIR_UNKNOWN;
            bool new_wake = keyword && !forced;
            telemetry.direction = direction;
            uint32_t previous = turn_id;
            clear_play(forced ? PLAYBACK_MANUAL : voice_barge && !keyword ? PLAYBACK_VOICE : PLAYBACK_WAKE_WORD);
            turn_id = 0;
            dialog_window = (dialog_window_t){0};
            response_pending = false;
            dialog_hands_free = capture_hands_free = hands_free || (next_question && dialog_hands_free);
            capture_name_probe = name_probe;
            capture_cross_speech = false;
            capture_local = local_commands && !forced && (!voice_barge || reply_command);
            capture_only_stop = driving_speech && !next_question;
            capture_followup = next_question || reply_command;
            capture_live_mics = live_mics;
            if (name_probe) dialog_active = false;
            else if (forced || keyword || voice_barge || driving || hands_free) {
                dialog_active = !forced && !capture_only_stop && (ready || capture_local);
            }
            if (ready || capture_local) {
                active = turn_id = next_turn_locked();
                telemetry.capture_id = active;
                if (hands_free) ++telemetry.hands_free_captures;
                telemetry.listening = true;
            }
            taskEXIT_CRITICAL(&state_lock);
            if (!capture_hands_free && !name_probe) control_voice_capture();
            if (!next_question && (previous || echo_path)) send_event(UP_INTERRUPT, previous, DIR_UNKNOWN);
            if (new_wake && !active && audio_volume()) {
                audio_wake_feedback();
            } else if (active) {
                probe_ms = 0;
                voice_commands_reset();
                decode_end = 0;
                decode_deadline = 0;
                capture_can_rewake = !forced && (new_wake || capture_followup || driving_speech || hands_free);
                // Record immediately so "你好小智，前进" keeps the command.
                // If no new speech follows a wake, acknowledge it locally at utterance end.
                heard_wake = new_wake;
                if (voice_barge) memcpy(direction_votes, barge_votes, sizeof(direction_votes));
                else {
                    memset(direction_votes, 0, sizeof(direction_votes));
                    if (forced) ++direction_votes[frame_direction];
                }
                uplink_t wake_packet = {.type = UP_WAKE, .id = active, .direction = direction,
                                        .hands_free = capture_hands_free, .named_capture = name_probe || (name_mode && capture_followup),
                                        .asr_only = forced == LISTEN_ASR_ONLY || forced == LISTEN_ASR_COMPARE,
                                        .compare_asr = forced == LISTEN_ASR_COMPARE,
                                        .keep_unseparated = unseparated_preroll != NULL};
                capture_uploaded = ready && cloud_uplink(&wake_packet);
                unsigned retained = 0;
                unsigned onset_frames = (DIALOG_START_MS + block_ms - 1) / block_ms;
                unsigned command_preroll = onset_frames;
                if (next_question || driving_speech || hands_free || name_probe) {
                    onset_frames = name_probe ? name_frames : hands_free ? nearby_frames : next_question ? dialog_frames : driving_frames;
                    command_preroll = onset_frames + (BARGE_PREROLL_LEAD_MS + block_ms - 1) / block_ms;
                }
                if (!forced) {
                    unsigned limit = new_wake ? (WAKE_PREROLL_MS + block_ms - 1) / block_ms :
                                                hands_free || name_probe ? command_preroll : PREROLL;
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
                    unsigned local_preroll = reply_command || after_reply ? retained : command_preroll;
                    for (unsigned i = 0; i < retained; ++i) {
                        unsigned index = (ring + preroll_capacity - retained + i) % preroll_capacity;
                        const int16_t *pcm = preroll + index * frame;
                        const int16_t *raw = raw_preroll_frame(index);
                        // WakeNet can trigger just after the speaker stops.
                        // Include recent, located speech from this same utterance.
                        if (!voice_barge && (retained - i) * block_ms <= 320) {
                            speech_observation_t old = preroll_meta[index].observation;
                            if (old.lag != SPEECH_LAG_UNKNOWN && !speech_focus_rejects(focus, old, false)) {
                                ++direction_votes[direction_from_lag(old.lag)];
                                int64_t at = now - (int64_t)(retained - i - 1) * block_ms * 1000;
                                speech_bearing_add(&command_bearing, active, at, old.lag);
                            }
                        }
                        if (capture_uploaded) capture_uploaded = send_pcm(active, pcm, raw);
                        if (capture_local && retained - i <= local_preroll) {
                            bool name_audio = name_probe || (name_mode && capture_followup);
                            voice_commands_feed(name_audio || capture_followup || capture_only_stop ? raw : pcm,
                                quiet_focus, name_audio && preroll_meta[index].voiced);
                        }
                    }
                }
                if (!capture_uploaded && ready) send_event(UP_ABORT, active, DIR_UNKNOWN);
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
                focus_shift_ms = 0;
                quiet_ms = wake_quiet_ms = 0;
                capture_peak = level;
                speech_ms = voice_barge ? BARGE_VOICE_START_MS + BARGE_VOICE_CONFIRM_MS :
                            new_wake || next_question || driving_speech || hands_free || name_probe ? DIALOG_TRIGGER_MS : 0;
                last_speech_ms = now / 1000;
            }
            if (!next_question && !driving_speech && !hands_free) wake_used = 0;
            driving_voice = (dialog_voice_t){0};
            nearby_voice = (dialog_voice_t){0};
            name_voice = (dialog_voice_t){0};
            barge = (barge_in_t){0};
            memset(barge_votes, 0, sizeof(barge_votes));
            ring_size = 0;
            next_wake = now + WAKE_DRAIN_US;
        } else {
            taskEXIT_CRITICAL(&state_lock);
        }
    }
}

void audio_prepare_pins(void)
{
    // Hold the amplifier input and the shared clocks low until I2S owns them.
    gpio_set_level(PIN_SPEAKER, 0);
    gpio_set_level(PIN_BCLK, 0);
    gpio_set_level(PIN_WS, 0);
    const gpio_config_t pins = {
        .pin_bit_mask = (1ULL << PIN_SPEAKER) | (1ULL << PIN_BCLK) | (1ULL << PIN_WS),
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_config(&pins));
}

bool audio_start(void)
{
    TaskHandle_t playback_task = NULL;
    bool tx_enabled = false;
    srmodel_list_t *models = NULL;
    audio_set_volume(robot_config.volume);

    // The workers wait while I2S and the models start. Use PSRAM for
    // their stacks to leave internal memory for DMA, Wi-Fi and Bluetooth.
    if (xTaskCreatePinnedToCoreWithCaps(audio_task, "audio", 12288, NULL, 6, &capture_worker,
                                        1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        ESP_LOGE("audio", "Could not allocate capture task stack");
        goto failed;
    }
    // The TX writer preempts the capture task while it runs recognition.
    if (xTaskCreatePinnedToCoreWithCaps(speaker_task, "audio_tx", 4096, NULL, 7, &playback_task,
                                        1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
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
    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    // Stereo 32-bit samples take 8 bytes. A 512-sample AEC block does
    // not fit a 4092-byte descriptor, so use two equal 256-sample buffers.
    bool split_dma_block = frame * 8 > 4092;
    chan.dma_desc_num = split_dma_block ? 6 : 3;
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
    if (i2s_channel_init_std_mode(tx, &config) != ESP_OK ||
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

    // The I2S buffers and tasks are in place before adding recognition and enhancement.
    models = esp_srmodel_init("model");
    bool name_mode = robot_config.wake_mode == VOICE_WAKE_NAME;
    if (!name_mode) setup_wake(models);
    bool commands_ready = (wake_model || name_mode) && voice_commands_init(models, frame, preroll_capacity, name_mode);
    if (!commands_ready) ESP_LOGW("audio", "Local command recognition unavailable");
    setup_mic_array(models);
    if (array_data) {
        unseparated_preroll = heap_caps_malloc(preroll_capacity * frame * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    }
    // Start the clocks only when both tasks are ready to service DMA.
    if (i2s_channel_enable(tx) != ESP_OK) goto failed;
    tx_enabled = true;
    if (i2s_channel_enable(rx) != ESP_OK) goto failed;

    atomic_store(&local_commands_available, commands_ready);
    taskENTER_CRITICAL(&state_lock);
    telemetry.local_commands_ready = commands_ready;
    telemetry.aec = aec != NULL;
    telemetry.wake_ready = wake_model != NULL;
    initialized = true;
    taskEXIT_CRITICAL(&state_lock);
    xTaskNotifyGive(playback_task);
    xTaskNotifyGive(capture_worker);
    const uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    ESP_LOGI("audio", "Dual INMP441, %d-sample frames, %lu-sample DMA, AEC %s, internal heap %zu (largest %zu)",
             frame, (unsigned long)chan.dma_frame_num, aec ? "ready" : "unavailable",
             heap_caps_get_free_size(internal), heap_caps_get_largest_free_block(internal));
    return true;

failed:
    if (tx_enabled) i2s_channel_disable(tx);
    if (playback_task) vTaskDeleteWithCaps(playback_task);
    if (capture_worker) {
        vTaskDeleteWithCaps(capture_worker);
        capture_worker = NULL;
    }
    if (rx) i2s_del_channel(rx);
    if (tx) i2s_del_channel(tx);
    audio_prepare_pins();
    disable_mic_array();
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
