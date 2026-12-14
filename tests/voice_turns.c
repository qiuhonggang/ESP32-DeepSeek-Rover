// Synthetic frame and decoder events. No hardware, speech models or Internet.
#include "barge_in.h"
#include "dialog_window.h"
#include "voice_commands.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "turn_data.inc"
#define taskENTER_CRITICAL(lock) ((void)0)
#define taskEXIT_CRITICAL(lock) ((void)0)
#define ulTaskNotifyTake(clear, wait) ((void)0)
#define vTaskDelay(delay) abort()
#define ESP_LOGI(tag, ...) do { if (0) printf(__VA_ARGS__); } while (0)
enum { ESP_OK, rx = 0, aec = 0, ONSET = 1024, MATCH = ONSET + 384 };
static unsigned rx_queue_overruns, rx_at_ms;
static int wake_used, ms, step, tail, vad_frames, wake_frames, captures, uploads, dispatched_at;
static bool driving, moving, online, wake;
static voice_command_t detected, dispatched;
static voice_match_t match;
static audio_status_t telemetry;
static jmp_buf finished;
robot_config_t robot_config = {.vad_rms = 295};

static bool speech(void) { return ms > ONSET && ms <= MATCH + tail; }
static int64_t esp_timer_get_time(void) { return ms * 1000LL; }
static int i2s_channel_read(int port, int32_t *samples, size_t size, size_t *bytes, int timeout)
{
    (void)port; (void)timeout;
    ms += step;
    if (ms > MATCH + tail + 960) longjmp(finished, 1);
    *bytes = size;
    for (int i = 0; i < frame; ++i)
        samples[i * 2 + 1] = (speech() ? 1100 : 20) * (i % 16 < 8 ? 1 : -1) * 16384;
    return ESP_OK;
}
static int read_reference(int16_t *data, unsigned delay) { (void)data; (void)delay; abort(); }
#define aec_process(...) abort()
static bool signal_is_speech(const int16_t *pcm, bool gap, int floor)
{
    (void)pcm; (void)gap; (void)floor;
    ++vad_frames;
    return speech();
}
static bool keyword_detected(const int16_t *pcm, int floor)
{
    (void)floor;
    if (pcm) ++wake_frames;
    return pcm && wake && ms == ONSET;
}
bool network_ready(void) { return online; }
bool audio_local_commands_ready(void) { return true; }
int audio_volume(void) { return 0; }
bool audio_wake_feedback(void) { return true; }
bool audio_rewake_for_turn(uint32_t id) { return id == turn_id; }
static bool nav_continuous_active(void) { return driving; }
motion_status_t motion_status(void) { return (motion_status_t){.moving = moving, .action = FORWARD}; }
static void control_voice_capture(void) { ++captures; }
bool cloud_uplink(const uplink_t *p) { if (p->type == UP_END) ++uploads; return true; }
void voice_commands_reset(void) { match = (voice_match_t){0}; }
void voice_commands_feed(const int16_t *pcm, bool quiet, bool voiced)
{
    (void)pcm; (void)quiet;
    if (ms == MATCH && detected) {
        match = (voice_match_t){.done = true, .command = detected, .score = 99, .syllables = 2, .raw_match = true};
    } else if (match.done && voiced) match.voiced_after_match_ms += step;
}
voice_match_t voice_commands_snapshot(void) { return match; }
static void cloud_local_voice_command(uint32_t id, voice_command_t command, voice_move_t move)
{
    (void)move;
    assert(id == turn_id && !dispatched && !telemetry.listening);
    dispatched = command;
    dispatched_at = ms;
    if (voice_command_stops(command)) moving = driving = false;
}
#include "turn_loop.inc"

enum mode { IDLE, JOINED, SHORT, CONTINUOUS, FOLLOWUP };
static void simulate(enum mode mode, voice_command_t cmd, int extra, bool connected)
{
    detected = cmd;
    tail = extra;
    online = connected;
    wake = mode == JOINED;
    driving = mode == CONTINUOUS;
    moving = driving || mode == SHORT;
    ms = vad_frames = wake_frames = captures = uploads = dispatched_at = 0;
    dispatched = VOICE_CMD_NONE;
    telemetry = (audio_status_t){0};
    dialog_active = mode == SHORT || mode == FOLLOWUP;
    response_pending = false;
    turn_id = next_id = 1;
    dialog_window = (dialog_window_t){0};
    if (dialog_active) open_dialog_window(0, 0, false);
    if (!setjmp(finished)) audio_task(NULL);
}

int main(void)
{
    audio_buffers = calloc(1, sizeof(*audio_buffers));
    preroll = calloc(SAMPLE_RATE, sizeof(*preroll));
    preroll_meta = calloc(64, sizeof(*preroll_meta));
    for (step = 16; step <= 32; step *= 2) {
        frame = step * SAMPLE_RATE / 1000;
        preroll_capacity = WAKE_PREROLL_MS / step;
        simulate(IDLE, VOICE_CMD_NONE, 0, true);
        assert(!vad_frames && wake_frames == (MATCH + 960) / step && !uploads);
        simulate(SHORT, VOICE_CMD_NONE, 0, true);
        assert(!captures && !dispatched && uploads == 1);
        for (int wifi = 0; wifi < 2; ++wifi) {
            for (int tail_ms = 0; tail_ms <= 640; tail_ms += 128) {
                simulate(CONTINUOUS, VOICE_CMD_EMERGENCY, tail_ms, wifi);
                assert(dispatched == VOICE_CMD_EMERGENCY && dispatched_at == MATCH && !moving && !uploads);
                simulate(CONTINUOUS, VOICE_CMD_STOP, tail_ms, wifi);
                assert(dispatched == VOICE_CMD_STOP && dispatched_at == MATCH && !moving && !uploads);
            }
            simulate(CONTINUOUS, VOICE_CMD_FORWARD, 0, wifi);
            assert(!dispatched && moving);
            simulate(JOINED, VOICE_CMD_FORWARD, 0, wifi);
            assert(captures == 1 && dispatched == VOICE_CMD_FORWARD && !uploads);
            simulate(FOLLOWUP, VOICE_CMD_FORWARD, 128, wifi);
            assert(!dispatched && uploads == wifi);
        }
    }
    free(preroll_meta);
    free(preroll);
    free(audio_buffers);
    puts("PASS live wake input, idle VAD, joined command, speculative follow-up and noisy stop/lock dispatch");
}
