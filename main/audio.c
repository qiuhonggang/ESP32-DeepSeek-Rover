#include "robot.h"
#include "barge_in.h"
#include "cloud.h"
#include "dialog_window.h"
#include "nav.h"
#include "rover_control.h"
#include "esp_wn_models.h"
#include "model_path.h"
#include <math.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/i2s_std.h"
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

#define PLAY_CAPACITY 16384
#define ARRAY_MAX_CHUNK (MAX_FRAME * 2)
#define ARRAY_DELAY_FRAMES 3
#define ARRAY_WAKE_HISTORY 16
#define ARRAY_WAKE_LATE_FRAMES 4
#define PLAY_START_SAMPLES (SAMPLE_RATE * 680 / 1000)
#define STREAM_PLAY_START_SAMPLES (SAMPLE_RATE * 880 / 1000)
#define LOCAL_PLAY_START_SAMPLES (SAMPLE_RATE * 320 / 1000)
#define PLAY_REFILL_SAMPLES (SAMPLE_RATE * 896 / 1000)
#define PREROLL 9
#define WAKE_PREROLL_MS 960
#define WAKE_FOCUS_MS 720
#define WAKE_CAPTURE_FOCUS_GRACE_MS 1600
#define FOCUS_SHIFT_CONFIRM_MS 128
#define EXPLICIT_WAKE_WAIT_MS 6000
#define MIN_CAPTURE_VOICE_MS DIALOG_TRIGGER_MS
#define BARGE_PREROLL_LEAD_MS 64
#define BARGE_PREROLL_MS (BARGE_PREROLL_LEAD_MS + BARGE_VOICE_START_MS + BARGE_VOICE_GAPS_MS + BARGE_CHECK_LIMIT_MS)
#define REF_HISTORY 4
#define TEST_TONE_ID UINT32_MAX
#define WAKE_CUE_ID (UINT32_MAX - 1)
#define TEST_TONE_SAMPLES (SAMPLE_RATE / 2)
#define PLAY_DRAIN_US 130000
#define PLAY_IDLE_US 8000000
#define ECHO_TAIL_US 250000
#define WAKE_CUE_TAIL_US 120000
#define WAKE_DRAIN_US 950000

const wake_option_t *audio_selected_wake(void)
{
    unsigned choice = robot_config.wake_choice;
    return &wake_options[choice < wake_option_count ? choice : 0];
}

static i2s_chan_handle_t rx, tx;
static aec_handle_t *aec;
static const esp_afe_sr_iface_t *array_afe;
static esp_afe_sr_data_t *array_data;
static int array_feed_samples;
typedef struct {
    uint32_t sequence;
    uint16_t wake_floor_rms;
    int16_t samples[MAX_FRAME * 2];
} array_mic_frame_t;
typedef struct {
    uint32_t sequence;
    bool keyword;
    int16_t samples[MAX_FRAME] __attribute__((aligned(16)));
} array_voice_frame_t;
static QueueHandle_t array_inputs, array_outputs;
static TaskHandle_t array_worker;
static vad_handle_t vad;
static const esp_wn_iface_t *wake;
typedef struct {
    model_iface_data_t *data;
    int16_t *pcm;
    int used;
} wake_listener_t;
static wake_listener_t raw_wake, separated_wake;
static int wake_frame;
static int16_t wake_pcm[2048] __attribute__((aligned(16)));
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
static uint32_t turn_id, rendered_turn_id;
static uint32_t next_id;
static bool dialog_active;
static dialog_window_t dialog_window;
static bool response_pending;
static unsigned reset_capture;
static struct {
    const uint8_t *clip;
    size_t read, length, start_samples;
    uint32_t id, wake_dialog_id, paused_id;
    int64_t last_rx, drain_after;
    unsigned tone_sample;
    bool active, ended, started, isolated, buffering;
} play;
static int16_t *play_pcm;
static int16_t references[REF_HISTORY][MAX_FRAME];
static int16_t reference_pending[MAX_FRAME];
static unsigned reference_index, reference_used;
static uint32_t tx_queue_overruns;
static unsigned preroll_capacity;
static int16_t *preroll, *unseparated_preroll;
static speech_observation_t *preroll_observations;
static int32_t i2s_rx[MAX_FRAME * 2], i2s_tx[MAX_FRAME * 2];
static int16_t mic_l[MAX_FRAME], mic_r[MAX_FRAME];
static int16_t *array_input;
static array_mic_frame_t *array_history;
static array_voice_frame_t array_output;
static int16_t mono[MAX_FRAME] __attribute__((aligned(16)));
static int16_t reference[MAX_FRAME] __attribute__((aligned(16)));
static int16_t clean[MAX_FRAME] __attribute__((aligned(16)));
static int16_t outgoing[MAX_FRAME];
static speaker_output_t speaker_output;

const char *direction_name(direction_t direction)
{
    const char *names[] = {"unknown", "left", "center", "right"};
    return direction >= DIR_UNKNOWN && direction <= DIR_RIGHT ? names[direction] : "unknown";
}

audio_status_t audio_status(void)
{
    taskENTER_CRITICAL(&state_lock);
    audio_status_t copy = telemetry;
    int64_t now = esp_timer_get_time();
    int64_t remaining_us = now >= dialog_window.opens_us ? dialog_window.expires_us - now : 0;
    copy.followup_ms = remaining_us > 0 ? (int)((remaining_us + 999) / 1000) : 0;
    taskEXIT_CRITICAL(&state_lock);
    taskENTER_CRITICAL(&reference_lock);
    copy.i2s_tx_queue_overruns = tx_queue_overruns;
    taskEXIT_CRITICAL(&reference_lock);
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
    if (play.active && play.id != TEST_TONE_ID && play.id != WAKE_CUE_ID) {
        telemetry.playback_result = result;
    }
    play.active = false;
    play.clip = NULL;
    play.length = 0;
    play.wake_dialog_id = 0;
    play.paused_id = 0;
    play.ended = false;
    play.started = false;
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
    rendered_turn_id = 0;
    return next_id;
}

uint32_t audio_begin_debug_turn(void)
{
    taskENTER_CRITICAL(&state_lock);
    uint32_t id = 0;
    if (initialized && !telemetry.listening && !force_listen && !play.active) {
        id = turn_id = next_turn_locked();
        dialog_active = false;
        dialog_window = (dialog_window_t){0};
        response_pending = false;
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
    if (robot_config.require_wake && !after_wake) {
        dialog_window = (dialog_window_t){0};
        response_pending = false;
        return;
    }
    int64_t opens = now + delay_us;
    int wait_ms = robot_config.require_wake ? EXPLICIT_WAKE_WAIT_MS : DIALOG_WAIT_MS;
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

bool audio_discard_unheard_play(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    bool retry = id && turn_id == id && !telemetry.listening && rendered_turn_id != id &&
                 (!play.active || play.id == id);
    if (retry && play.active) clear_play(PLAYBACK_CLOUD_ERROR);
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

static bool begin_play(uint32_t id, bool isolated, size_t start_samples)
{
    taskENTER_CRITICAL(&state_lock);
    bool accepted = initialized && !telemetry.listening && !play.active &&
                    (id == 0 || id == TEST_TONE_ID || id == WAKE_CUE_ID || id == turn_id);
    if (accepted) {
        play.id = id;
        play.read = play.length = 0;
        play.start_samples = start_samples;
        play.tone_sample = 0;
        play.last_rx = esp_timer_get_time();
        play.drain_after = 0;
        play.active = true;
        play.started = false;
        play.isolated = isolated;
        play.ended = id == TEST_TONE_ID;
        play.buffering = id != TEST_TONE_ID;
    }
    taskEXIT_CRITICAL(&state_lock);
    return accepted;
}

bool audio_begin_play(uint32_t id, bool isolated)
{
    return begin_play(id, isolated, PLAY_START_SAMPLES);
}

bool audio_begin_stream_play(uint32_t id)
{
    return begin_play(id, false, STREAM_PLAY_START_SAMPLES);
}

bool audio_begin_local_play(uint32_t id)
{
    return begin_play(id, false, LOCAL_PLAY_START_SAMPLES);
}

bool audio_test_tone(void)
{
    return audio_begin_play(TEST_TONE_ID, true);
}

void audio_set_volume(int value)
{
    if (value < 0) value = 0;
    if (value > 75) value = 75;
    atomic_store(&volume, value);
}

int audio_volume(void)
{
    return atomic_load(&volume);
}

bool audio_push_play(uint32_t id, const void *data, size_t size)
{
    if (!size || size % 2 || size > MAX_WIRE_BYTES) return false;
    taskENTER_CRITICAL(&state_lock);
    size_t count = size / sizeof(int16_t);
    bool accepted = play.active && play.id == id && !play.ended && count <= PLAY_CAPACITY - play.length;
    if (accepted) {
        size_t start = (play.read + play.length) % PLAY_CAPACITY;
        size_t first = PLAY_CAPACITY - start;
        if (first > count) first = count;
        memcpy(play_pcm + start, data, first * 2);
        if (count > first) memcpy(play_pcm, (const uint8_t *)data + first * 2, (count - first) * 2);
        play.length += count;
        play.last_rx = esp_timer_get_time();
    }
    taskEXIT_CRITICAL(&state_lock);
    return accepted;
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

static bool wake_feedback_locked(void)
{
    static const struct { const uint8_t *start, *end; } clips[] = {
        {cue_1_start, cue_1_end}, {cue_2_start, cue_2_end},
        {cue_3_start, cue_3_end}, {cue_4_start, cue_4_end},
    };
    unsigned clip = telemetry.wake_cue % (sizeof(clips) / sizeof(clips[0]));
    size_t bytes = clips[clip].end - clips[clip].start;
    bool accepted = initialized && !play.active && !telemetry.listening && bytes <= PLAY_CAPACITY * sizeof(*play_pcm);
    if (accepted) {
        play.clip = clips[clip].start;
        play.id = WAKE_CUE_ID;
        play.wake_dialog_id = 0;
        play.read = 0;
        play.length = bytes / sizeof(int16_t);
        play.last_rx = esp_timer_get_time();
        play.drain_after = 0;
        play.active = play.ended = play.isolated = true;
        play.started = play.buffering = false;
        ++telemetry.wake_cue;
    }
    return accepted;
}

bool audio_wake_feedback(void)
{
    taskENTER_CRITICAL(&state_lock);
    bool accepted = wake_feedback_locked();
    taskEXIT_CRITICAL(&state_lock);
    return accepted;
}

bool audio_rewake_for_turn(uint32_t id)
{
    taskENTER_CRITICAL(&state_lock);
    bool accepted = initialized && id && turn_id == id && !play.active && !telemetry.listening && !force_listen;
    if (accepted) {
        dialog_active = true;
        dialog_window = (dialog_window_t){0};
        response_pending = false;
        if (audio_volume() && wake_feedback_locked()) {
            play.wake_dialog_id = id;
        } else {
            open_dialog_window(esp_timer_get_time(), 0, true);
        }
    }
    taskEXIT_CRITICAL(&state_lock);
    return accepted;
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

static bool tx_complete(i2s_chan_handle_t handle, i2s_event_data_t *event, void *unused)
{
    (void)handle;
    (void)unused;
    const size_t sample_bytes = 2 * sizeof(int32_t);
    if (!event->dma_buf || event->size % sample_bytes) return false;
    const int32_t *samples = event->dma_buf;
    size_t count = event->size / sample_bytes;
    portENTER_CRITICAL_ISR(&reference_lock);
    for (size_t i = 0; i < count; ++i) {
        reference_pending[reference_used++] = (int16_t)(samples[i * 2] >> 16);
        if (reference_used == frame) {
            unsigned index = ++reference_index % REF_HISTORY;
            memcpy(references[index], reference_pending, frame * sizeof(int16_t));
            reference_used = 0;
        }
    }
    portEXIT_CRITICAL_ISR(&reference_lock);
    return false;
}

static bool tx_queue_overflow(i2s_chan_handle_t handle, i2s_event_data_t *event, void *unused)
{
    (void)handle;
    (void)event;
    (void)unused;
    portENTER_CRITICAL_ISR(&reference_lock);
    ++tx_queue_overruns;
    portEXIT_CRITICAL_ISR(&reference_lock);
    return false;
}

static uint32_t fill_output(int64_t now)
{
    uint32_t completed = TEST_TONE_ID;
    bool drained = false;
    unsigned tone = 0;
    size_t samples = 0;
    bool starts = false, ends = false, tone_active = false;
    uint32_t first_pcm = 0;
    taskENTER_CRITICAL(&state_lock);
    // A voice check temporarily outputs silence and keeps the queued PCM intact.
    if (play.active && (!play.paused_id || play.id != play.paused_id)) {
        if (play.id != TEST_TONE_ID && !play.ended && play.started &&
            !play.buffering && play.length < (size_t)frame) {
            play.buffering = true;
            ++telemetry.playback_underruns;
        }
        size_t target = play.started ? PLAY_REFILL_SAMPLES : play.start_samples;
        if (play.ended || play.length >= target) play.buffering = false;
        if (play.id == TEST_TONE_ID && play.tone_sample < TEST_TONE_SAMPLES) {
            tone_active = true;
            tone = play.tone_sample;
            samples = TEST_TONE_SAMPLES - tone;
            if (samples > (size_t)frame) samples = frame;
            play.tone_sample += samples;
            starts = !play.started;
            ends = play.tone_sample == TEST_TONE_SAMPLES;
            play.drain_after = now + PLAY_DRAIN_US;
            play.started = true;
        } else if (play.length && !play.buffering) {
            samples = play.length < (size_t)frame ? play.length : (size_t)frame;
            size_t first = PLAY_CAPACITY - play.read;
            if (first > samples) first = samples;
            const uint8_t *pcm = play.clip ? play.clip : (const uint8_t *)play_pcm;
            memcpy(outgoing, pcm + play.read * sizeof(int16_t), first * sizeof(int16_t));
            if (samples > first) memcpy(outgoing + first, pcm, (samples - first) * sizeof(int16_t));
            play.length -= samples;
            play.read = (play.read + samples) % PLAY_CAPACITY;
            starts = !play.started;
            ends = play.ended && !play.length;
            play.drain_after = now + PLAY_DRAIN_US;
            if (!play.started && play.id != WAKE_CUE_ID) first_pcm = rendered_turn_id = play.id;
            play.started = true;
        } else if ((play.ended && !play.length && now >= play.drain_after) ||
                   now - play.last_rx > PLAY_IDLE_US) {
            completed = play.id;
            drained = play.ended && !play.length && now >= play.drain_after;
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
    telemetry.speaking = play.active && play.started;
    taskEXIT_CRITICAL(&state_lock);

    if (completed != TEST_TONE_ID && completed != WAKE_CUE_ID) {
        send_event(drained ? UP_PLAY_DONE : UP_PLAY_ABORT, completed, DIR_UNKNOWN);
    }
    if (tone_active) {
        for (size_t i = 0; i < samples; ++i) {
            unsigned phase = (tone + i) % 32;
            int triangle = phase < 16 ? (int)phase : 32 - (int)phase;
            outgoing[i] = (int16_t)((triangle - 8) * 560);
        }
    }
    pcm_speaker_render(&speaker_output, outgoing, samples, frame, starts, ends, audio_volume(), i2s_tx);
    return first_pcm;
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
    if (separated_wake.data) wake->destroy(separated_wake.data);
    free(separated_wake.pcm);
    separated_wake = (wake_listener_t){0};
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

static bool keyword_detected(wake_listener_t *listener, const int16_t *pcm, int gain_floor_rms);

static void mic_array_task(void *unused)
{
    (void)unused;
    array_mic_frame_t input;
    array_voice_frame_t output = {0};
    struct { uint32_t sequence; uint16_t floor; } wake_history[ARRAY_WAKE_HISTORY] = {0};
    uint32_t next_input = 0;
    int64_t wake_resume = 0;
    int used = 0;
    while (xQueueReceive(array_inputs, &input, portMAX_DELAY) == pdTRUE) {
        if (input.sequence != next_input) {
            // Keep the enhanced output on the same timeline as its raw input.
            array_afe->reset_buffer(array_data);
            used = 0;
            output.sequence = input.sequence;
            separated_wake.used = 0;
            wake_resume = esp_timer_get_time() + WAKE_DRAIN_US;
        }
        next_input = input.sequence + 1;
        unsigned input_slot = input.sequence % ARRAY_WAKE_HISTORY;
        wake_history[input_slot].sequence = input.sequence;
        wake_history[input_slot].floor = input.wake_floor_rms;
        memcpy(array_input + 2 * used, input.samples, 2 * frame * sizeof(int16_t));
        used += frame;
        if (used < array_feed_samples) continue;
        used = 0;
        array_afe->feed(array_data, array_input);
        for (int fetched = 0; fetched < array_feed_samples; fetched += frame) {
            afe_fetch_result_t *result = array_afe->fetch_with_delay(array_data, 0);
            if (!result || result->ret_value != ESP_OK || !result->data) break;
            if (result->data_size != frame * sizeof(int16_t)) break;
            memcpy(output.samples, result->data, frame * sizeof(int16_t));
            unsigned output_slot = output.sequence % ARRAY_WAKE_HISTORY;
            int floor = wake_history[output_slot].sequence == output.sequence ? wake_history[output_slot].floor : 0;
            if (esp_timer_get_time() < wake_resume) floor = 0;
            bool detected = keyword_detected(&separated_wake, floor ? output.samples : wake_silence, floor ? floor : 280);
            output.keyword = floor && detected;
            xQueueSend(array_outputs, &output, 0);
            ++output.sequence;
        }
        // Let the core idle even when processing fell behind the producer.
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
    // Keep rover's synchronized AEC and its selected WakeNet/VAD. The AFE
    // only handles microphone separation before wake and speech recognition.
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

static bool enhance_mic_array(int wake_floor_rms, bool *keyword)
{
    static uint32_t sequence;
    static unsigned buffered;
    const unsigned slots = ARRAY_DELAY_FRAMES + 1;
    array_mic_frame_t *current = &array_history[sequence % slots];
    current->sequence = sequence++;
    current->wake_floor_rms = wake_floor_rms;
    for (int i = 0; i < frame; ++i) {
        current->samples[2 * i] = mic_l[i];
        current->samples[2 * i + 1] = mic_r[i];
    }
    xQueueSend(array_inputs, current, 0);
    if (buffered < ARRAY_DELAY_FRAMES) {
        ++buffered;
        return false;
    }
    // The recognizers get a fixed delay. If enhancement has not arrived by
    // this frame's deadline, supply the raw samples with the same timestamp.
    uint32_t expected = current->sequence - ARRAY_DELAY_FRAMES;
    const array_mic_frame_t *raw = &array_history[expected % slots];
    for (int i = 0; i < frame; ++i) {
        mic_l[i] = raw->samples[2 * i];
        mic_r[i] = raw->samples[2 * i + 1];
        mono[i] = (int16_t)(((int)mic_l[i] + mic_r[i]) / 2);
    }
    while (xQueuePeek(array_outputs, &array_output, 0) == pdTRUE) {
        int32_t difference = (int32_t)(array_output.sequence - expected);
        if (difference > 0) break;
        xQueueReceive(array_outputs, &array_output, 0);
        // Discard late audio so capture stays aligned, but retain a recent
        // keyword event when the worker missed that frame's audio deadline.
        if (difference >= -ARRAY_WAKE_LATE_FRAMES) *keyword |= array_output.keyword;
        if (difference == 0) return true;
    }
    return false;
}

static bool signal_is_speech(const int16_t *pcm)
{
    if (!vad) return true;
    static int16_t chunk[160];
    static size_t filled;
    static bool speech;
    unsigned speech_chunks = 0, chunks = 0;
    for (int offset = 0; offset < frame;) {
        size_t count = sizeof(chunk) / sizeof(chunk[0]) - filled;
        if (count > frame - offset) count = frame - offset;
        memcpy(chunk + filled, pcm + offset, count * sizeof(int16_t));
        filled += count;
        offset += count;
        if (filled == sizeof(chunk) / sizeof(chunk[0])) {
            ++chunks;
            speech_chunks += vad_process(vad, chunk, SAMPLE_RATE, 10) == VAD_SPEECH;
            filled = 0;
        }
    }
    if (chunks) speech = speech_chunks * 2 >= chunks;
    return speech;
}

static void setup_wake(srmodel_list_t *models)
{
    const wake_option_t *choice = audio_selected_wake();
    const char *name = models ? esp_srmodel_filter(models, ESP_WN_PREFIX, choice->model) : NULL;
    wake = name ? esp_wn_handle_from_name(name) : NULL;
    if (wake) raw_wake.data = wake->create(name, DET_MODE_95);
    if (raw_wake.data) wake_frame = wake->get_samp_chunksize(raw_wake.data);
    if (!raw_wake.data || wake_frame <= 0 || wake_frame > sizeof(wake_pcm) / sizeof(wake_pcm[0]) ||
        wake->get_channel_num(raw_wake.data) != 1 || wake->get_samp_rate(raw_wake.data) != SAMPLE_RATE) {
        if (raw_wake.data) wake->destroy(raw_wake.data);
        raw_wake.data = NULL;
        ESP_LOGE("audio", "WakeNet unavailable. Check that srmodels.bin was flashed.");
    } else {
        raw_wake.pcm = wake_pcm;
        ESP_LOGI("audio", "WakeNet ready: %s (%s)", choice->phrase, name);
    }
}

static void setup_separated_wake(srmodel_list_t *models)
{
    if (!array_data || !raw_wake.data) return;
    const char *name = esp_srmodel_filter(models, ESP_WN_PREFIX, audio_selected_wake()->model);
    if (!name) return;
    int16_t *pcm = heap_caps_aligned_alloc(16, wake_frame * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    model_iface_data_t *data = pcm ? wake->create(name, DET_MODE_95) : NULL;
    if (!data || wake->get_samp_chunksize(data) != wake_frame) {
        if (data) wake->destroy(data);
        free(pcm);
        ESP_LOGW("audio", "WakeNet on separated audio unavailable");
        return;
    }
    separated_wake = (wake_listener_t){.data = data, .pcm = pcm};
    ESP_LOGI("audio", "WakeNet on separated audio ready");
}

static bool keyword_detected(wake_listener_t *listener, const int16_t *pcm, int gain_floor_rms)
{
    if (!listener->data) return false;
    bool detected = false;
    for (int offset = 0; offset < frame;) {
        int count = wake_frame - listener->used;
        if (count > frame - offset) count = frame - offset;
        memcpy(listener->pcm + listener->used, pcm + offset, count * sizeof(int16_t));
        listener->used += count;
        offset += count;
        if (listener->used == wake_frame) {
            pcm_raise_quiet(listener->pcm, wake_frame, gain_floor_rms, PCM_GAIN_DEFAULT_Q8);
            detected |= wake->detect(listener->data, listener->pcm) > 0;
            listener->used = 0;
        }
    }
    return detected;
}

static direction_t direction_from_lag(int lag)
{
    if (lag == SPEECH_LAG_UNKNOWN) return DIR_UNKNOWN;
    return lag > 0 ? DIR_LEFT : lag < 0 ? DIR_RIGHT : DIR_CENTER;
}

static speech_focus_t focus_from_wake(unsigned ring, unsigned available, int block_ms)
{
    speech_observation_t recent[64];
    unsigned count = (WAKE_FOCUS_MS + block_ms - 1) / block_ms;
    if (count > available) count = available;
    if (count > sizeof(recent) / sizeof(recent[0])) count = sizeof(recent) / sizeof(recent[0]);
    for (unsigned i = 0; i < count; ++i) {
        recent[i] = preroll_observations[(ring + preroll_capacity - count + i) % preroll_capacity];
    }
    return speech_focus_select(recent, count);
}

static void audio_io_fault(bool output, uint32_t capture)
{
    taskENTER_CRITICAL(&state_lock);
    if (output) ++telemetry.i2s_tx_errors;
    else ++telemetry.i2s_rx_errors;
    bool cancel = capture || telemetry.listening || play.active;
    taskEXIT_CRITICAL(&state_lock);
    if (capture) send_event(UP_ABORT, capture, DIR_UNKNOWN);
    if (cancel) interrupt_audio(PLAYBACK_I2S_ERROR);
}

static void speaker_task(void *unused)
{
    (void)unused;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    while (true) {
        size_t bytes = 0;
        uint32_t first_pcm = fill_output(esp_timer_get_time());
        if (i2s_channel_write(tx, i2s_tx, frame * 8, &bytes, 40) != ESP_OK || bytes != frame * 8) {
            audio_io_fault(true, 0);
            vTaskDelay(1);
            continue;
        }
        if (first_pcm) {
            uplink_t start = {.type = UP_PLAY_BEGIN, .id = first_pcm, .at_ms = esp_timer_get_time() / 1000};
            cloud_uplink(&start);
        }
    }
}

static void audio_task(void *unused)
{
    (void)unused;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    unsigned ring = 0, ring_size = 0, seen_reset = 0;
    int quiet_ms = 0, capture_ms = 0, speech_ms = 0, capture_peak = 0;
    dialog_voice_t driving_voice = {0};
    voice_noise_t voice_noise = {0};
    bool heard_wake = false;
    speech_focus_t focus = {0};
    pcm_highpass_t left_filter = {0}, right_filter = {0};
    int block_ms = frame * 1000 / SAMPLE_RATE;
    int64_t echo_until = 0, isolated_until = 0, next_wake = 0, direction_at = 0;
    uint32_t barge_id = 0;
    barge_in_t barge = {0};
    uint32_t last_speech_ms = 0;
    direction_t last_direction = DIR_UNKNOWN, approach_direction = DIR_UNKNOWN;
    unsigned approach_votes = 0;
    bool was_speaking = false, was_wake_cue = false;
    unsigned direction_votes[DIR_RIGHT + 1] = {0};
    unsigned barge_votes[DIR_RIGHT + 1] = {0};
    uint32_t active = 0;
    bool capture_can_rewake = false, capture_uploaded = false, capture_local = false, capture_only_stop = false;
    bool capture_followup = false;
    int voiced_after_match_ms = 0, focus_shift_ms = 0, capture_preroll_ms = 0, wake_at_ms = 0;
    int probe_ms = 0, probe_quiet_ms = 0;
    const bool local_commands = audio_local_commands_ready();
    while (true) {
        size_t bytes = 0;
        if (i2s_channel_read(rx, i2s_rx, frame * 8, &bytes, 100) != ESP_OK || bytes != frame * 8) {
            audio_io_fault(false, active);
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        int64_t now = esp_timer_get_time();
        taskENTER_CRITICAL(&state_lock);
        uint32_t playback_id = play.active ? play.id : 0;
        bool playing = play.active, speaking = telemetry.speaking, isolated = playing && play.isolated;
        taskEXIT_CRITICAL(&state_lock);

        for (int i = 0; i < frame; ++i) {
            mic_l[i] = pcm_highpass(&left_filter, mic_sample(i2s_rx[i * 2]));
            mic_r[i] = pcm_highpass(&right_filter, mic_sample(i2s_rx[i * 2 + 1]));
            mono[i] = (int16_t)(((int)mic_l[i] + mic_r[i]) / 2);
        }
        if (was_speaking && !speaking) echo_until = now + (was_wake_cue ? WAKE_CUE_TAIL_US : ECHO_TAIL_US);
        was_speaking = speaking;
        was_wake_cue = playback_id == WAKE_CUE_ID;
        if (isolated) isolated_until = now + (was_wake_cue ? WAKE_CUE_TAIL_US : ECHO_TAIL_US);
        bool allow_voice_trigger = now >= isolated_until;
        bool echo_path = speaking || now < echo_until;
        if (aec && (playing || echo_path)) {
            // Keep AEC primed while playback buffers and through its echo tail.
            // The reference and the original mic samples share the I2S clock.
            taskENTER_CRITICAL(&reference_lock);
            unsigned back = (unsigned)robot_config.ref_delay;
            memcpy(reference, references[(reference_index + REF_HISTORY - back) % REF_HISTORY], frame * 2);
            taskEXIT_CRITICAL(&reference_lock);
            aec_process(aec, mono, reference, clean);
        }
        // Mark each mic frame before handing it to the array worker. Own
        // playback and the echo tail must not seed its wake-word model.
        bool listen_for_wake = allow_voice_trigger && !playing && !echo_path &&
                               (active ? capture_can_rewake : now >= next_wake);
        bool separated_keyword = false;
        bool enhanced = array_data && enhance_mic_array(
            listen_for_wake ? voice_wake_gain_floor(&voice_noise) : 0, &separated_keyword);
        bool ready = network_ready();
        bool can_barge = ready && aec && speaking && !isolated && allow_voice_trigger && robot_config.barge &&
                         !robot_config.require_wake;
        if (!can_barge || playback_id != barge_id) {
            barge = (barge_in_t){0};
            memset(barge_votes, 0, sizeof(barge_votes));
            barge_id = can_barge ? playback_id : 0;
        }
        int reference_rms = can_barge ? pcm_rms(reference, frame) : 0;
        barge_in_reference(&barge, reference_rms, block_ms);
        bool near_check = barge_in_near_mic(&barge);
        int left = pcm_rms(mic_l, frame), right = pcm_rms(mic_r, frame);
        const int16_t *voice = mono;
        if (echo_path && aec && !near_check) voice = clean;
        else if (!echo_path && left > right * 2) voice = mic_l;
        else if (!echo_path && right > left * 2) voice = mic_r;
        else if (!echo_path && enhanced && left > 12 && right > 12) {
            voice = array_output.samples;
        }
        const int16_t *unseparated = voice == array_output.samples ? mono : voice;
        int level = pcm_rms(voice, frame);
        int focus_level = unseparated == voice ? level : pcm_rms(unseparated, frame);
        bool speech_like = signal_is_speech(voice);
        if (!active && !playing && !echo_path) voice_noise_sample(&voice_noise, level);
        listen_mode_t forced;
        uint32_t old = 0;
        bool reset = false;
        taskENTER_CRITICAL(&state_lock);
        bool focused_dialog = active ? (heard_wake || capture_followup) :
            now >= dialog_window.opens_us && now < dialog_window.expires_us;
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
        if (voice == array_output.samples) ++telemetry.array_frames;
        if (array_data && !echo_path && left > 12 && right > 12 && left <= right * 2 && right <= left * 2) {
            ++telemetry.array_eligible_frames;
        }
        telemetry.left_rms = left;
        telemetry.right_rms = right;
        telemetry.speech_rms = level;
        telemetry.noise_rms = voice_noise.rms;
        telemetry.voice_gate_rms = voice_gate;
        taskEXIT_CRITICAL(&state_lock);
        bool voiced = speech_like && level >= voice_gate;
        if (reset) {
            if (active) send_event(UP_ABORT, active, DIR_UNKNOWN);
            if (old) send_event(UP_INTERRUPT, old, DIR_UNKNOWN);
            active = 0;
            probe_ms = 0;
            focus = (speech_focus_t){0};
            driving_voice = (dialog_voice_t){0};
            capture_can_rewake = false;
            heard_wake = false;
            barge = (barge_in_t){0};
            memset(barge_votes, 0, sizeof(barge_votes));
            ring_size = 0;
            raw_wake.used = 0;
            next_wake = now + WAKE_DRAIN_US;
        }

        // WakeNet hears the original mix before the separated signal catches
        // up. Anchor source level to that same mix during and after the wake.
        speech_observation_t observation = {.rms = !echo_path ? focus_level : 0, .lag = SPEECH_LAG_UNKNOWN};
        int lag;
        if (!echo_path && speech_like && left > 12 && right > 12 && focus_level >= voice_gate &&
            estimate_speech_lag(mic_l, mic_r, frame, robot_config.mic_spacing_mm, &lag)) {
            observation.lag = lag;
            last_direction = direction_from_lag(lag);
            direction_at = now;
        }
        bool moving = (local_commands || focus.rms) && motion_status().moving;
        bool tracking_sound = nav_following_sound();
        if (focus.rms && moving && !tracking_sound) focus = (speech_focus_t){0};
        if (!active && !playing && echo_path) {
            ring_size = 0;
        } else {
            preroll_observations[ring] = observation;
            memcpy(preroll + ring * frame, voice, frame * sizeof(int16_t));
            if (unseparated_preroll) {
                memcpy(unseparated_preroll + ring * frame, unseparated, frame * sizeof(int16_t));
            }
            ring = (ring + 1) % preroll_capacity;
            if (ring_size < preroll_capacity) ++ring_size;
        }

        direction_t frame_direction = direction_from_lag(observation.lag);
        if (tracking_sound && !moving && !echo_path && voiced && frame_direction != DIR_UNKNOWN &&
            (!focus.rms || 2 * observation.rms >= focus.rms)) {
            if (frame_direction != approach_direction) {
                approach_direction = frame_direction;
                approach_votes = 0;
            }
            if (++approach_votes >= 4) nav_observe_sound(approach_direction, now);
        } else {
            approach_votes = 0;
        }
        direction_t live_direction = direction_at && now - direction_at < 950000 ?
                                     last_direction : DIR_UNKNOWN;
        taskENTER_CRITICAL(&state_lock);
        telemetry.direction = !echo_path ? live_direction : DIR_UNKNOWN;
        taskEXIT_CRITICAL(&state_lock);

        // The automatic follow-up VAD begins recording before the full wake
        // phrase is spoken. Keep feeding that same real audio into WakeNet.
        // Never use playback or its echo tail as keyword input.
        bool check_keyword = allow_voice_trigger && !playing && !echo_path &&
                             (active ? capture_can_rewake : now >= next_wake);
        // The original mix can preserve faint consonants, while separation
        // can recover a wake phrase obscured by another speaker.
        int wake_floor = voice_wake_gain_floor(&voice_noise);
        bool raw_keyword = keyword_detected(&raw_wake, check_keyword ? unseparated : wake_silence, wake_floor);
        bool keyword = check_keyword && (raw_keyword || separated_keyword);
        if (keyword && !forced && (!active || !heard_wake)) focus = focus_from_wake(ring, ring_size, block_ms);
        // Compensate weak speech after the designated speaker has woken the
        // device. Keep the normal floor for always-on parking detection.
        bool quiet_focus = !moving && focus.rms > 0 && focus.rms < 400;
        bool rejected = !forced && speech_focus_rejects(focus, observation, !active);
        bool quiet_tail = active && voiced && !forced && !moving &&
            speech_focus_quiet_tail(focus, observation, quiet_ms);
        if (active) {
            // Wake recognition can finish while the next word is already
            // starting. Keep its acoustic tail even if the newly estimated
            // lag disagrees with the initial, short wake sample.
            bool wake_command = heard_wake && capture_ms - capture_preroll_ms < WAKE_CAPTURE_FOCUS_GRACE_MS;
            if (rejected && !wake_command) focus_shift_ms += block_ms;
            else focus_shift_ms = 0;
            rejected = focus_shift_ms >= FOCUS_SHIFT_CONFIRM_MS;
        }
        taskENTER_CRITICAL(&state_lock);
        if (keyword && raw_keyword) ++telemetry.unseparated_wakes;
        if (keyword && separated_keyword && !raw_keyword && (!active || !heard_wake)) ++telemetry.separated_wakes;
        telemetry.focus_direction = focus.located ? direction_from_lag(focus.lag) : DIR_UNKNOWN;
        telemetry.focus_rms = focus.rms;
        if (quiet_tail) ++telemetry.quiet_tail_frames;
        if (rejected && voiced && (active || (now >= dialog_window.opens_us && now < dialog_window.expires_us))) {
            ++telemetry.focus_rejected;
        }
        taskEXIT_CRITICAL(&state_lock);
        if (rejected || quiet_tail) voiced = false;
        if (active) {
            if (!rejected) ++direction_votes[frame_direction];
            if (capture_local && keyword && !heard_wake) {
                voice_commands_reset();
                voiced_after_match_ms = 0;
            } else if (capture_local) {
                if (voiced && voice_commands_result() != VOICE_CMD_NONE) voiced_after_match_ms += block_ms;
                bool short_control = capture_followup || (capture_only_stop && !heard_wake);
                const int16_t *command_audio = short_control ? unseparated : voice;
                voice_commands_feed(rejected ? wake_silence : command_audio, frame, quiet_focus);
            }
            if (capture_can_rewake && keyword && !heard_wake) {
                wake_at_ms = capture_ms;
                heard_wake = true;
            }
            capture_ms += block_ms;
            if (level > capture_peak) capture_peak = level;
            if (voiced) {
                last_speech_ms = now / 1000;
                speech_ms += block_ms;
                quiet_ms = 0;
            } else {
                quiet_ms += block_ms;
            }
            if (capture_uploaded && !(ready && send_pcm(active, rejected ? wake_silence : voice,
                                                        rejected ? wake_silence : unseparated))) {
                send_event(UP_ABORT, active, DIR_UNKNOWN);
                capture_uploaded = false;
            }
            voice_command_t candidate = capture_local ? voice_commands_result() : VOICE_CMD_NONE;
            bool short_candidate = candidate != VOICE_CMD_NONE && candidate != VOICE_CMD_NON_MOTION;
            int wake_body_ms = capture_ms - quiet_ms - wake_at_ms;
            bool weak_wake = capture_uploaded && speech_ms == DIALOG_TRIGGER_MS &&
                             focus.rms > 0 && focus.rms < 280;
            bool standalone_wake = !weak_wake &&
                dialog_rewake_only(heard_wake, wake_body_ms, candidate != VOICE_CMD_NONE);
            int silence = dialog_capture_silence_ms(heard_wake, speech_ms, short_candidate);
            if (standalone_wake) silence = DIALOG_WAKE_ACK_QUIET_MS;
            if ((!capture_local && !capture_uploaded) || quiet_ms >= silence || capture_ms >= 11900) {
                // Wait for the utterance to end. Leave longer phrases and
                // continued speech to ASR even if the decoder found a word.
                int max_command_ms = heard_wake ? WAKE_PREROLL_MS + 1360 : 1550;
                int body_start = heard_wake ? wake_at_ms : capture_preroll_ms - DIALOG_START_MS;
                int body_ms = capture_ms - quiet_ms - (body_start > 0 ? body_start : 0);
                int syllables = voice_commands_syllables();
                bool confirmed = candidate == VOICE_CMD_STOP ||
                    dialog_motion_confirmed(voice_commands_score(), body_ms, syllables);
                voice_command_t command = short_candidate && confirmed && quiet_ms >= 256 &&
                    capture_ms - quiet_ms <= max_command_ms && voiced_after_match_ms <= 96 ?
                    candidate : VOICE_CMD_NONE;
                // 前景 can sound like 前进. A bare forward match never
                // starts motion until ASR independently confirms it.
                bool bare_forward = candidate == VOICE_CMD_FORWARD && syllables == 2;
                bool acoustic_forward = bare_forward && quiet_ms >= 256 &&
                    dialog_forward_corroboration(voice_commands_score(), body_ms, voiced_after_match_ms);
                if (bare_forward) command = VOICE_CMD_NONE;
                taskENTER_CRITICAL(&state_lock);
                telemetry.listening = false;
                bool same = turn_id == active;
                bool valid = same && capture_uploaded && speech_ms >= MIN_CAPTURE_VOICE_MS;
                bool stop_only = capture_only_stop && !heard_wake;
                bool strict_stop = stop_only && robot_config.require_wake;
                if (!same || (stop_only && command != VOICE_CMD_STOP)) command = VOICE_CMD_NONE;
                telemetry.capture_ms = capture_ms;
                telemetry.voiced_ms = speech_ms;
                telemetry.capture_peak_rms = capture_peak;
                telemetry.command_candidate = candidate;
                telemetry.command_score = capture_local ? voice_commands_score() : 0;
                telemetry.command_graph_candidate = VOICE_CMD_NONE;
                telemetry.command_graph_score = 0;
                if (capture_local) {
                    telemetry.command_graph_candidate = voice_commands_graph_result(&telemetry.command_graph_score);
                }
                telemetry.command_body_ms = body_ms;
                telemetry.command_tail_ms = voiced_after_match_ms;
                telemetry.command_span_ms = capture_ms - quiet_ms;
                telemetry.capture_result = command != VOICE_CMD_NONE ? "capture_command" :
                    same && standalone_wake ? "capture_wake" :
                    valid ? "capture_sent" : capture_local && !ready ? "capture_offline" :
                    capture_uploaded ? "capture_quiet" : "capture_interrupted";
                if (valid && (dialog_active || (strict_stop && command == VOICE_CMD_NONE))) response_pending = true;
                taskEXIT_CRITICAL(&state_lock);
                // Standalone wake can end with enough voiced tail to look
                // like a follow-up. Offline, give an explicit wake one more
                // chance if the local decoder did not find a command.
                bool can_ack_wake = standalone_wake ||
                    (heard_wake && capture_local && !ready);
                bool wake_only = command == VOICE_CMD_NONE && same && can_ack_wake &&
                    (capture_uploaded || capture_local) && audio_rewake_for_turn(active);
                uplink_t end = {.type = UP_END, .id = active, .at_ms = last_speech_ms,
                                .direction = speech_direction(direction_votes), .wake_detected = heard_wake,
                                .stop_only = strict_stop, .acoustic_forward = acoustic_forward,
                                .followup = capture_followup,
                                .tail_ms = quiet_ms > 640 ? quiet_ms - 640 : 0, .wake_at_ms = wake_at_ms};
                if (command != VOICE_CMD_NONE) {
                    cloud_local_voice_command(active, command, end.direction);
                } else if (wake_only) {
                    ESP_LOGI("voice_cmd", "Wake acknowledged");
                    send_event(UP_LOCAL_REWAKE, active, DIR_UNKNOWN);
                } else if (same && capture_local && !ready) {
                    audio_offer_followup(active);
                } else if (!valid || !cloud_uplink(&end)) {
                    send_event(UP_ABORT, active, DIR_UNKNOWN);
                    if (same && strict_stop) audio_end_dialog(active);
                    else if (same && ready) audio_offer_followup(active);
                    else audio_cancel_turn(active);
                }
                active = 0;
                capture_can_rewake = false;
                heard_wake = false;
                ring_size = 0;
                next_wake = now + 350000;
            }
            continue;
        }

        bool stop_probe = local_commands && !forced && !keyword &&
            (moving || nav_continuous_active()) && allow_voice_trigger &&
            (!echo_path || (speaking && aec && !isolated));
        bool probe_voice = stop_probe && speech_like && (echo_path ?
            pcm_rms(clean, frame) >= robot_config.barge_rms :
            focus_level >= voice_capture_gate(&voice_noise, robot_config.vad_rms, 0));
        if (!stop_probe) probe_ms = 0;
        else if (probe_ms || probe_voice) {
            if (!probe_ms) {
                voice_commands_reset();
                probe_quiet_ms = 0;
                if (!echo_path && ring_size > 1) {
                    unsigned previous = (ring + preroll_capacity - 2) % preroll_capacity;
                    const int16_t *raw_ring = unseparated_preroll ? unseparated_preroll : preroll;
                    voice_commands_feed(raw_ring + previous * frame, frame, false);
                }
            }
            probe_ms += block_ms;
            probe_quiet_ms = probe_voice ? 0 : probe_quiet_ms + block_ms;
            voice_commands_feed(echo_path ? clean : unseparated, frame, false);
            if (probe_quiet_ms >= 288 || probe_ms >= 3600) {
                bool stop = probe_quiet_ms >= 288 && voice_commands_result() == VOICE_CMD_STOP;
                probe_ms = 0;
                if (stop) {
                    taskENTER_CRITICAL(&state_lock);
                    uint32_t previous = turn_id;
                    clear_play(PLAYBACK_VOICE);
                    uint32_t id = turn_id = next_turn_locked();
                    taskEXIT_CRITICAL(&state_lock);
                    if (previous) send_event(UP_INTERRUPT, previous, DIR_UNKNOWN);
                    cloud_local_voice_command(id, VOICE_CMD_STOP, live_direction);
                    ring_size = 0;
                    continue;
                }
            }
        }

        int threshold = robot_config.barge_rms;
        int weaker_mic = left < right ? left : right;
        // AEC supplies the onset level. Both mics must hear the candidate,
        // but an uncertain angle should never hide a spoken interruption.
        int min_level = near_check ? barge_in_confirm_level(threshold) : threshold;
        bool barge_speech = can_barge && speech_like && weaker_mic >= min_level / 2;
        if (near_check && barge_speech && level >= min_level) {
            speech_observation_t near = {.rms = level, .lag = SPEECH_LAG_UNKNOWN};
            if (estimate_speech_lag(mic_l, mic_r, frame, robot_config.mic_spacing_mm, &lag)) near.lag = lag;
            barge_speech = !speech_focus_rejects(focus, near, true);
            if (barge_speech) ++barge_votes[direction_from_lag(near.lag)];
        }
        bool was_checking = barge.silence_ms != 0;
        bool voice_barge = can_barge && barge_in_step(&barge, level, barge_speech,
                                                      threshold, block_ms);
        if (was_checking && !barge.silence_ms) memset(barge_votes, 0, sizeof(barge_votes));
        taskENTER_CRITICAL(&state_lock);
        bool same_play = play.active && play.id == playback_id;
        play.paused_id = same_play && barge.silence_ms ? playback_id : 0;
        if (!was_checking && play.paused_id) ++telemetry.barge_checks;
        if (seen_reset != reset_capture) {
            taskEXIT_CRITICAL(&state_lock);
            continue;
        }
        voice_barge = voice_barge && same_play;
        // Only an explicit wake can supersede pending ASR/Flash. Ordinary
        // VAD opens another turn when a follow-up window has actually opened.
        bool driving = nav_continuous_active();
        bool drive_question = (ready || local_commands) && driving && !response_pending && now >= next_wake &&
            !playing && !echo_path && allow_voice_trigger && !forced && !keyword;
        bool driving_speech = dialog_voice_step(&driving_voice, drive_question, voiced, block_ms,
            DIALOG_START_MS);
        bool next_question = dialog_wait_step(&dialog_window, now,
            (ready || local_commands) && !playing && !echo_path && allow_voice_trigger && !forced && !keyword,
            voiced, block_ms);
        if (forced || keyword || voice_barge || next_question || driving_speech) {
            if (forced) focus = (speech_focus_t){0};
            direction_t direction = voice_barge ? speech_direction(barge_votes) : !echo_path ? live_direction : DIR_UNKNOWN;
            bool new_wake = keyword && !forced;
            telemetry.direction = direction;
            uint32_t previous = turn_id;
            clear_play(forced ? PLAYBACK_MANUAL : voice_barge && !keyword ? PLAYBACK_VOICE : PLAYBACK_WAKE_WORD);
            turn_id = 0;
            dialog_window = (dialog_window_t){0};
            response_pending = false;
            capture_local = local_commands && !forced && !voice_barge;
            capture_only_stop = driving_speech && !next_question;
            capture_followup = next_question;
            if (forced || keyword || voice_barge || driving) {
                bool strict_stop = capture_only_stop && robot_config.require_wake;
                dialog_active = !forced && !strict_stop && (ready || capture_local);
            }
            if (ready || capture_local) {
                active = turn_id = next_turn_locked();
                telemetry.capture_id = active;
                telemetry.listening = true;
            }
            taskEXIT_CRITICAL(&state_lock);
            if (voice_barge) {
                was_speaking = false;
                echo_until = 0;
            }
            control_voice_capture();
            if (!next_question && (previous || echo_path)) send_event(UP_INTERRUPT, previous, DIR_UNKNOWN);
            if (new_wake && !active && audio_volume()) {
                audio_wake_feedback();
            } else if (active) {
                probe_ms = 0;
                if (capture_local) voice_commands_reset();
                voiced_after_match_ms = 0;
                capture_can_rewake = !forced && (new_wake || next_question || driving_speech);
                // Record immediately so "你好小智，前进" keeps the command.
                // If no new speech follows a wake, acknowledge it locally at utterance end.
                heard_wake = new_wake;
                if (voice_barge) memcpy(direction_votes, barge_votes, sizeof(direction_votes));
                else {
                    memset(direction_votes, 0, sizeof(direction_votes));
                    ++direction_votes[frame_direction];
                }
                uplink_t wake_packet = {.type = UP_WAKE, .id = active, .direction = direction,
                                        .asr_only = forced == LISTEN_ASR_ONLY || forced == LISTEN_ASR_COMPARE,
                                        .compare_asr = forced == LISTEN_ASR_COMPARE,
                                        .keep_unseparated = unseparated_preroll != NULL};
                capture_uploaded = ready && cloud_uplink(&wake_packet);
                unsigned retained = 0;
                if (!forced) {
                    unsigned limit = new_wake ? (WAKE_PREROLL_MS + block_ms - 1) / block_ms : PREROLL;
                    if (voice_barge) {
                        // Include speech that led up to the probe without sending
                        // unrelated earlier audio from the speaker to recognition.
                        limit = (barge.silence_ms + barge.candidate_ms + barge.candidate_gaps_ms +
                                 BARGE_PREROLL_LEAD_MS +
                                 block_ms - 1) / block_ms;
                    }
                    retained = ring_size < limit ? ring_size : limit;
                    // WakeNet can finish just after the command starts.
                    // Carry a small boundary into MultiNet as well as ASR.
                    unsigned local_preroll = (DIALOG_START_MS + block_ms - 1) / block_ms;
                    for (unsigned i = 0; i < retained; ++i) {
                        unsigned index = (ring + preroll_capacity - retained + i) % preroll_capacity;
                        const int16_t *pcm = preroll + index * frame;
                        const int16_t *raw = unseparated_preroll ? unseparated_preroll + index * frame : pcm;
                        if (capture_uploaded) capture_uploaded = send_pcm(active, pcm, raw);
                        if (capture_local && retained - i <= local_preroll) {
                            voice_commands_feed(capture_followup || capture_only_stop ? raw : pcm, frame, quiet_focus);
                        }
                    }
                }
                if (!capture_uploaded && ready) send_event(UP_ABORT, active, DIR_UNKNOWN);
                if (!capture_uploaded && !capture_local) {
                    audio_cancel_turn(active);
                    active = 0;
                }
                capture_ms = capture_preroll_ms = (int)retained * block_ms;
                wake_at_ms = new_wake ? capture_ms : 0;
                focus_shift_ms = 0;
                quiet_ms = 0;
                capture_peak = level;
                speech_ms = voice_barge ? BARGE_VOICE_START_MS + BARGE_VOICE_CONFIRM_MS :
                            new_wake || next_question || driving_speech ? DIALOG_TRIGGER_MS : 0;
                last_speech_ms = now / 1000;
            }
            if (!next_question && !driving_speech) raw_wake.used = 0;
            driving_voice = (dialog_voice_t){0};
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
    TaskHandle_t capture_task = NULL, playback_task = NULL;
    bool tx_enabled = false;
    audio_set_volume(robot_config.volume);
    aec_config_t echo = {
        .mic_num = 1, .ref_num = 1, .out_num = 1, .filter_length = 4, .sample_rate = SAMPLE_RATE,
        .caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, .mode = AEC_MODE_FD_LOW_COST,
        .nlp_level = AEC_NLP_LEVEL_NORMAL,
    };
    aec = aec_create_from_config(&echo);
    vad = vad_create(VAD_MODE_1);
    srmodel_list_t *models = esp_srmodel_init("model");
    setup_wake(models);
    bool commands_ready = raw_wake.data && voice_commands_init(models);
    if (!commands_ready) ESP_LOGW("audio", "Local command recognition unavailable");
    frame = aec ? aec_get_chunksize(aec) : 256;
    if (frame <= 0 || frame > MAX_FRAME) return false;
    int retained_ms = WAKE_PREROLL_MS > BARGE_PREROLL_MS ? WAKE_PREROLL_MS : BARGE_PREROLL_MS;
    preroll_capacity = (SAMPLE_RATE * retained_ms / 1000 + frame - 1) / frame;
    // The application queue is copied into internal DMA buffers before use.
    // Keep its storage in PSRAM so TLS and the WebSocket task can start.
    play_pcm = heap_caps_malloc(PLAY_CAPACITY * sizeof(*play_pcm), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    preroll = heap_caps_malloc(preroll_capacity * frame * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    preroll_observations = calloc(preroll_capacity, sizeof(*preroll_observations));
    if (!play_pcm || !preroll || !preroll_observations) goto failed;
    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    // Stereo 32-bit samples take 8 bytes. A 512-sample AEC block does
    // not fit a 4092-byte descriptor, so use two equal 256-sample buffers.
    bool split_dma_block = frame * 8 > 4092;
    chan.dma_desc_num = split_dma_block ? 6 : 3;
    chan.dma_frame_num = split_dma_block ? frame / 2 : frame;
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
    if (i2s_channel_init_std_mode(tx, &config) != ESP_OK ||
        i2s_channel_init_std_mode(rx, &config) != ESP_OK ||
        i2s_channel_register_event_callback(tx, &callbacks, NULL) != ESP_OK) goto failed;

    // The speaker task has not started, so i2s_tx is still zero-initialized.
    size_t descriptor_bytes = chan.dma_frame_num * 2 * sizeof(*i2s_tx);
    for (unsigned i = 0; i < chan.dma_desc_num; ++i) {
        size_t loaded = 0;
        if (i2s_channel_preload_data(tx, i2s_tx, descriptor_bytes, &loaded) != ESP_OK ||
            loaded != descriptor_bytes) goto failed;
    }

    // Allocate the mandatory I2S DMA buffers before optional enhancement.
    setup_mic_array(models);
    setup_separated_wake(models);
    if (array_data) {
        unseparated_preroll = heap_caps_malloc(preroll_capacity * frame * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    }
    BaseType_t task_result = xTaskCreatePinnedToCore(audio_task, "audio", 7168, NULL, 6, &capture_task, 1);
    if (task_result != pdPASS && array_data) {
        ESP_LOGW("audio", "Retaining wake and recording without array enhancement: audio stack allocation failed");
        disable_mic_array();
        task_result = xTaskCreatePinnedToCore(audio_task, "audio", 7168, NULL, 6, &capture_task, 1);
    }
    // Filling TX DMA has a tighter deadline than the WakeNet or MultiNet
    // inference on the capture path. Let the writer preempt the recognizers.
    if (task_result != pdPASS ||
        xTaskCreatePinnedToCore(speaker_task, "audio_tx", 4096, NULL, 7, &playback_task, 1) != pdPASS) goto failed;
    // Start the clocks only when both tasks are ready to service DMA.
    if (i2s_channel_enable(tx) != ESP_OK) goto failed;
    tx_enabled = true;
    if (i2s_channel_enable(rx) != ESP_OK) goto failed;

    atomic_store(&local_commands_available, commands_ready);
    taskENTER_CRITICAL(&state_lock);
    telemetry.local_commands_ready = commands_ready;
    telemetry.aec = aec != NULL;
    telemetry.wake_ready = raw_wake.data != NULL;
    initialized = true;
    taskEXIT_CRITICAL(&state_lock);
    xTaskNotifyGive(playback_task);
    xTaskNotifyGive(capture_task);
    ESP_LOGI("audio", "Dual INMP441, %d-sample frames, %lu-sample DMA, AEC %s",
             frame, (unsigned long)chan.dma_frame_num, aec ? "ready" : "unavailable");
    return true;

failed:
    if (tx_enabled) i2s_channel_disable(tx);
    if (playback_task) vTaskDelete(playback_task);
    if (capture_task) vTaskDelete(capture_task);
    if (rx) i2s_del_channel(rx);
    if (tx) i2s_del_channel(tx);
    audio_prepare_pins();
    disable_mic_array();
    free(play_pcm);
    free(preroll);
    free(preroll_observations);
    return false;
}
