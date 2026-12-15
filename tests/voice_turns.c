// Synthetic frame and decoder events. No hardware, speech models or Internet.
#include "barge_in.h"
#include "crash_trace.h"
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
enum { ROAD_WAKE = 2560, ROAD_STOP = ROAD_WAKE + 1792, ROAD_END = ROAD_STOP + 384 };
static unsigned rx_queue_overruns, rx_at_ms;
static int wake_used, ms, step, tail, vad_frames, wake_frames, captures, uploads, dispatched_at;
static bool driving, moving, online, wake, stop_upload, variant, early_vad, prior_word;
static int braked_at, acknowledged_at, motor_voice, probe_resets;
static void open_dialog_window(int64_t now, int delay_us, bool after_wake);
static voice_command_t detected, dispatched;
static voice_match_t match;
static audio_status_t telemetry;
static jmp_buf finished;
robot_config_t robot_config = {.vad_rms = 295};

static enum { NORMAL, SHORT_BURST, NOISY_END, SOFT_CONTINUATION, SOFT_WORDS, QUIET_PREFIX,
              ROOM_CHATTER, LOUD_BURSTS, LONG_QUESTION, WAKE_TAIL, SOFT_JOINED,
              MOTOR, ROAD, MOTOR_ONLY } pattern;
static int uploaded_at, weak_prefix_ms, local_prefix_ms;
static int level(void)
{
    int t = ms - ONSET;
    if (pattern == ROAD) {
        if (ms > ROAD_WAKE - 640 && ms <= ROAD_WAKE) return 2600;
        if (ms > ROAD_STOP && ms <= ROAD_END) return motor_voice;
        return moving ? 600 : 20;
    }
    if (pattern == MOTOR_ONLY) return 600;
    if (pattern == MOTOR) return t > 0 && ms <= MATCH ? motor_voice : 600;
    if (wake && t <= 0 && t >= -640) return 1450;
    if (t <= 0 || ms > MATCH + tail) return 20;
    if (pattern == SHORT_BURST) return t <= 96 ? 1100 : 20;
    if (pattern == WAKE_TAIL) return t <= 224 ? 1200 : 20;
    if (pattern == SOFT_JOINED) return 420;
    if (pattern == LOUD_BURSTS) {
        if (t <= 2016) return t % 320 < 224 ? 1650 : 710;
        // Same 50% duty but with two to three very loud frames in each
        // second. A 256 ms window alone would extend this indefinitely.
        int phase = (t - 2016 - step) % 768;
        if (phase < 96) return 1380;
        return phase % 320 < 160 ? 578 : 119;
    }
    if (pattern == ROOM_CHATTER || pattern == LONG_QUESTION) {
        // Two or six seconds of clear words, then overlapped talk at
        // 50% occupancy. Above the normal VAD gate for 128 ms at a time.
        int end = pattern == ROOM_CHATTER ? 2016 : 6048;
        if (t <= end) return t % 320 < 224 ? 1860 : 690;
        return (t - end - step) % 256 < 128 ? 895 : 80;
    }
    if (pattern == NOISY_END) {
        if (t <= 960) return 3000;
        // A second of scattered, VAD-positive room noise can be much louder
        // than the room floor. Keep repeating it through the old endpoint.
        return t % 256 < 64 ? 430 : 20;
    }
    if (pattern == SOFT_CONTINUATION && t > 960) return t <= 1440 ? 20 : 420;
    if (pattern == SOFT_WORDS) return t <= 960 ? 3000 : t % 128 < 64 ? 420 : 20;
    if (pattern == QUIET_PREFIX) return t <= 192 ? 200 : 420;
    return 1100;
}
static bool speech(void)
{
    if (pattern == ROAD) return (early_vad && ms > ROAD_WAKE - 640 && ms <= ROAD_WAKE) ||
                                (ms > ROAD_STOP && ms <= ROAD_END);
    if (pattern == MOTOR) return ms > ONSET && ms <= MATCH;
    if (pattern == MOTOR_ONLY) return ms > ONSET; // VAD false positives at a stable motor floor
    return level() > 20;
}
static int64_t esp_timer_get_time(void) { return ms * 1000LL; }
static int i2s_channel_read(int port, int32_t *samples, size_t size, size_t *bytes, int timeout)
{
    (void)port; (void)timeout;
    ms += step;
    if (pattern == ROAD && acknowledged_at && ms == acknowledged_at + 512) {
        play.active = telemetry.speaking = false;
        open_dialog_window(ms * 1000LL, WAKE_CUE_TAIL_US, true);
    }
    if (ms > MATCH + tail + 960) longjmp(finished, 1);
    *bytes = size;
    for (int i = 0; i < frame; ++i)
        samples[i * 2 + 1] = level() * (i % 16 < 8 ? 1 : -1) * 16384;
    return ESP_OK;
}
static int read_reference(int16_t *data, unsigned delay) { (void)delay; assert(!data); return 0; }
// Run the real input producer for one frame when the consumer blocks.
enum { pdTRUE = 1, portMAX_DELAY = -1 };
typedef struct {
    mic_block_t *slot[MIC_SLOTS];
    unsigned count;
} mic_queue_t;
static mic_queue_t ready_queue, free_queue;
static mic_queue_t *mic_ready = &ready_queue, *mic_free = &free_queue;
static jmp_buf frame_ready;
static void input_task(void *unused);
static unsigned uxQueueMessagesWaiting(mic_queue_t *q) { return q->count; }
static int xQueueSend(mic_queue_t *q, mic_block_t **slot, int timeout)
{
    (void)timeout;
    assert(q->count < MIC_SLOTS);
    q->slot[q->count++] = *slot;
    if (q == mic_ready) longjmp(frame_ready, 1);
    return pdTRUE;
}
static int xQueueReceive(mic_queue_t *q, mic_block_t **slot, int timeout)
{
    if (!q->count && timeout == portMAX_DELAY && q == mic_ready) {
        if (!setjmp(frame_ready)) input_task(NULL);
    }
    if (!q->count) return 0;
    *slot = q->slot[0];
    --q->count;
    memmove(q->slot, q->slot + 1, q->count * sizeof(*slot));
    return pdTRUE;
}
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
    return pcm && wake && ms == (pattern == ROAD ? ROAD_WAKE : ONSET);
}
bool network_ready(void) { return online; }
bool audio_local_commands_ready(void) { return true; }
int audio_volume(void) { return 0; }
bool audio_wake_feedback(void) { return true; }
bool audio_rewake_for_turn(uint32_t id)
{
    if (pattern == ROAD) {
        assert(id == turn_id && braked_at == ROAD_WAKE && !driving && !moving);
        acknowledged_at = ms;
        dialog_active = true;
        response_pending = false;
        play.active = telemetry.speaking = true;
        play.id = WAKE_CUE_ID;
        play.wake_dialog_id = id;
    }
    return id == turn_id;
}
static bool nav_continuous_active(void) { return driving; }
motion_status_t motion_status(void) { return (motion_status_t){.moving = moving, .action = FORWARD}; }
static bool control_voice_capture(bool explicit_wake)
{
    ++captures;
    if (!explicit_wake || (!moving && !driving)) return false;
    braked_at = ms;
    moving = driving = false;
    return true;
}
bool cloud_uplink(const uplink_t *p)
{
    if (p->type == UP_END) {
        stop_upload = p->stop_only;
        ++uploads;
        uploaded_at = ms;
    } else if (p->type == UP_AUDIO && pattern == QUIET_PREFIX) {
        int rms = pcm_rms(p->pcm, p->bytes / 2);
        if (rms > 160 && rms < 250) weak_prefix_ms += step;
    }
    return true;
}
void voice_commands_reset(void)
{
    if (pattern == MOTOR && ms > ONSET && ms < MATCH) ++probe_resets;
    match = (voice_match_t){0};
}
void voice_commands_feed(const int16_t *pcm, bool quiet, bool voiced, bool background)
{
    (void)quiet;
    (void)background;
    if (pattern == QUIET_PREFIX) {
        int rms = pcm_rms(pcm, frame);
        if (rms > 160 && rms < 250) local_prefix_ms += step;
    }
    // The real decoder is terminal for each generation, even on a non-stop hit.
    if (match.done) {
        if (voiced) match.voiced_after_match_ms += step;
        return;
    }
    if (prior_word && ms == ONSET + 192) {
        match = (voice_match_t){.done = true, .command = VOICE_CMD_FORWARD, .graph_command = VOICE_CMD_FORWARD};
    } else if (ms == (pattern == ROAD ? ROAD_END : MATCH) && detected) {
        match = (voice_match_t){.done = true, .command = variant ? VOICE_CMD_NONE : detected,
            .graph_command = detected, .graph_score = 90, .stop_variant = variant,
            .score = 99, .syllables = 2, .raw_match = true};
    }
}
voice_match_t voice_commands_snapshot(void) { return match; }
static void cloud_local_voice_command(uint32_t id, voice_command_t command, voice_move_t move)
{
    (void)move;
    assert(id == turn_id && !dispatched && !telemetry.listening);
    dispatched = command;
    dispatched_at = ms;
    if (voice_command_stops(command)) {
        moving = driving = false;
        audio_stop_result(id, command == VOICE_CMD_STOP ? "local" : "lock");
    }
}
#include "turn_loop.inc"

enum mode { IDLE, JOINED, SHORT, CONTINUOUS, FOLLOWUP };
static void reset_slots(void)
{
    mic_ready->count = mic_free->count = 0;
    for (int i = 0; i < MIC_SLOTS; ++i) {
        mic_block_t *slot = &audio_buffers->slots[i];
        xQueueSend(mic_free, &slot, 0);
    }
}

static void produce_one_frame(void)
{
    if (!setjmp(frame_ready)) input_task(NULL);
}

static void test_stalled_decoder(void)
{
    reset_slots();
    ms = ONSET - MIC_SLOTS * step;
    for (int i = 0; i < MIC_SLOTS; ++i) produce_one_frame();
    assert(!mic_free->count && mic_ready->count == MIC_SLOTS && !rx_queue_overruns);
    produce_one_frame();
    assert(mic_ready->count == 1 && rx_queue_overruns == 1);
    int peak = -1;
    assert(next_input(&peak) && !peak && audio_buffers->mono[0] == 1100);
    assert(!mic_ready->count && mic_free->count == MIC_SLOTS);
    rx_queue_overruns = 0;
}

static void simulate(enum mode mode, voice_command_t cmd, int extra, bool connected)
{
    detected = cmd;
    tail = extra;
    online = connected;
    wake = mode == JOINED || pattern == ROAD;
    driving = mode == CONTINUOUS;
    moving = driving || mode == SHORT;
    ms = vad_frames = wake_frames = captures = uploads = dispatched_at = 0;
    braked_at = acknowledged_at = probe_resets = 0;
    stop_upload = false;
    memset(&play, 0, sizeof(play));
    match = (voice_match_t){0};
    uploaded_at = weak_prefix_ms = local_prefix_ms = 0;
    dispatched = VOICE_CMD_NONE;
    telemetry = (audio_status_t){0};
    dialog_active = mode == SHORT || mode == FOLLOWUP;
    response_pending = false;
    turn_id = next_id = 1;
    dialog_window = (dialog_window_t){0};
    if (dialog_active) open_dialog_window(0, 0, false);
    reset_slots();
    if (!setjmp(finished)) audio_task(NULL);
}

static void parking_scenarios(void)
{
    for (int wifi = 0; wifi < 2; ++wifi) {
        for (int vad = 0; vad < 2; ++vad) {
            early_vad = vad;
            pattern = ROAD;
            motor_voice = 680;
            simulate(CONTINUOUS, VOICE_CMD_STOP, ROAD_END - MATCH, wifi);
            assert(captures == 1 && telemetry.wake_hits == 1 && braked_at == ROAD_WAKE);
            assert(acknowledged_at > braked_at && acknowledged_at < ROAD_STOP);
            assert(dispatched == VOICE_CMD_STOP && dispatched_at == ROAD_END && !uploads && !driving);
            // Even if the next two syllables are lost, the plan is gone.
            simulate(CONTINUOUS, VOICE_CMD_NONE, ROAD_END - MATCH, wifi);
            assert(acknowledged_at && !driving && !moving && !dispatched);
            assert(!strcmp(telemetry.voice_stop.result, "wake"));
        }
        pattern = MOTOR;
        motor_voice = 640;
        simulate(CONTINUOUS, VOICE_CMD_STOP, 0, wifi);
        assert(!dispatched && driving && !uploads && telemetry.voice_stop.result);
        assert(!strcmp(telemetry.voice_stop.result,"quiet"));
        for (int volume = 680; volume <= 840; volume += 160) {
            motor_voice = volume;
            for (int noisy = 0; noisy < 2; ++noisy) {
                variant = noisy;
                simulate(CONTINUOUS, VOICE_CMD_STOP, 0, wifi);
                assert(probe_resets == 1 && !uploads && dispatched_at == MATCH && !driving);
                assert(telemetry.voice_stop.peak_rms >= telemetry.voice_stop.gate_rms);
                assert(!strcmp(telemetry.voice_stop.result,"local") && telemetry.voice_stop.score == 90);
            }
            variant = false;
            simulate(CONTINUOUS, VOICE_CMD_NONE, 0, wifi);
            assert(!dispatched && driving && uploads == wifi && stop_upload == wifi);
            assert(!strcmp(telemetry.voice_stop.result, wifi ? "asr_pending" : "no_match"));
            if (wifi) {
                audio_stop_result(turn_id - 1, "asr");
                assert(!strcmp(telemetry.voice_stop.result,"asr_pending"));
                audio_stop_result(turn_id, "asr_rejected");
                assert(!strcmp(telemetry.voice_stop.result,"asr_rejected"));
            }
            simulate(CONTINUOUS, VOICE_CMD_FORWARD, 0, wifi);
            assert(!dispatched && driving && uploads == wifi && stop_upload == wifi);
            prior_word = true;
            simulate(CONTINUOUS, VOICE_CMD_STOP, 0, wifi);
            assert(dispatched == VOICE_CMD_STOP && dispatched_at == MATCH && !driving && !uploads);
            prior_word = false;
        }
        pattern = MOTOR_ONLY;
        simulate(CONTINUOUS, VOICE_CMD_STOP, 512, wifi);
        assert(!dispatched && !uploads && !braked_at && driving);
        pattern = NORMAL;
        variant = true;
        simulate(FOLLOWUP, VOICE_CMD_STOP, 0, wifi);
        assert(!dispatched && !braked_at);
        variant = false;
    }
}

int main(void)
{
    audio_buffers = calloc(1, sizeof(*audio_buffers));
    preroll = calloc(SAMPLE_RATE, sizeof(*preroll));
    preroll_meta = calloc(64, sizeof(*preroll_meta));
    for (step = 16; step <= 32; step *= 2) {
        frame = step * SAMPLE_RATE / 1000;
        preroll_capacity = WAKE_PREROLL_MS / step;
        pattern = NORMAL;
        test_stalled_decoder();
        parking_scenarios();
        simulate(IDLE, VOICE_CMD_NONE, 0, true);
        assert(!vad_frames && wake_frames == (MATCH + 960) / step && !uploads);
        simulate(SHORT, VOICE_CMD_NONE, 0, true);
        assert(!captures && !dispatched && uploads == 1);
        pattern = SHORT_BURST;
        simulate(FOLLOWUP, VOICE_CMD_NONE, 0, true);
        assert(!uploads && !dispatched && !telemetry.capture_id);
        pattern = NOISY_END;
        simulate(FOLLOWUP, VOICE_CMD_NONE, 6400, true);
        assert(uploads == 1 && uploaded_at >= ONSET + 960 + 520 && uploaded_at <= ONSET + 960 + 900);
        pattern = SOFT_CONTINUATION;
        simulate(FOLLOWUP, VOICE_CMD_NONE, 1920, true);
        assert(uploads == 1 && uploaded_at >= MATCH + tail + 520);
        pattern = SOFT_WORDS;
        simulate(FOLLOWUP, VOICE_CMD_NONE, 1920, true);
        assert(uploads == 1 && uploaded_at >= MATCH + tail + 520);
        pattern = QUIET_PREFIX;
        simulate(FOLLOWUP, VOICE_CMD_NONE, 384, true);
        assert(uploads == 1 && weak_prefix_ms == 192 && local_prefix_ms == 192);
        pattern = WAKE_TAIL;
        simulate(JOINED, VOICE_CMD_NONE, 0, true);
        assert(!uploads && telemetry.wake_ack_ms >= 320 && telemetry.wake_ack_ms <= 384);
        pattern = SOFT_JOINED;
        simulate(JOINED, VOICE_CMD_NONE, 1664, true);
        assert(uploads == 1 && !telemetry.wake_ack_ms && uploaded_at >= MATCH + tail + 520);
        for (int joined = 0; joined <= 1; ++joined) {
            pattern = LOUD_BURSTS;
            simulate(joined ? JOINED : FOLLOWUP, VOICE_CMD_NONE, 7776, true);
            assert(uploads == 1 && uploaded_at >= ONSET + 2016 + 520 && uploaded_at < ONSET + 4100);
            for (int extended = 0; extended <= 1; ++extended) {
                pattern = extended ? LONG_QUESTION : ROOM_CHATTER;
                simulate(joined ? JOINED : FOLLOWUP, VOICE_CMD_NONE, 7776, true);
                int delay = uploaded_at - ONSET - (extended ? 6048 : 2016);
                assert(uploads == 1 && !telemetry.wake_ack_ms && delay >= 520 && delay < 1400);
            }
        }
        pattern = NORMAL;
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
    puts("PASS wake before/during VAD brakes before cue, motor-floor stops, stop-only ASR, no starts or stale results");
    puts("PASS live wake input, idle VAD, joined command, speculative follow-up and noisy stop/lock dispatch");
    puts("PASS decoder stall discards stale frames and returns every capture slot");
    puts("PASS brief noise after a reply, scattered bursts at endpoint, soft continuation and weak prefix");
    puts("PASS 224 ms wake tail, joined and follow-up questions over intermittent talk, long speech");
}
