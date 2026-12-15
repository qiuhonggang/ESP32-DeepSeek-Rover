"""Exercise firmware playback timing and RX fault handling with a simulated DMA clock."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
audio = (root / "main/audio.c").read_text()


def function(name):
    return re.search(r"^(?:static )?\w+ " + name + r"\([^\n]*\)\n\{.*?^\}", audio, re.M | re.S)[0]


declarations = """
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dialog_window.h"
#include "playback_buffer.h"
#include "cues.h"
#define EXPLICIT_WAKE_WAIT_MS 6000
robot_config_t robot_config;
static const uint8_t take[1500] = {0, 1};
static const struct { const uint8_t *start, *end; } clips[CUE_COUNT] = {
    [CUE_VOLUME] = {take, take + sizeof(take)},
    [CUE_ARRIVED] = {take, take + sizeof(take)},
};
static uint32_t done;
static int volume = 28;
#define taskENTER_CRITICAL(lock) ((void)0)
#define taskEXIT_CRITICAL(lock) ((void)0)
#define TEST_TONE_ID UINT32_MAX
#define WAKE_CUE_ID (UINT32_MAX - 1)
#define TEST_TONE_SAMPLES (SAMPLE_RATE / 2)
#define PLAY_IDLE_US 8000000
#define WAKE_CUE_TAIL_US 120000
#define ECHO_TAIL_US 250000
static const int frame = 512;
#define LISTEN_NONE 0
static uint32_t interrupted_id, reset_capture, next_id;
static bool initialized = true, dialog_active, response_pending, force_listen;
static uint32_t turn_id = 9, aborted, cancelled, play_aborted;
static dialog_window_t dialog_window;
static unsigned tx_dma_depth = 6;
static int64_t now;
static audio_status_t telemetry;
static uint32_t tx_at_ms;
bool cloud_uplink(const uplink_t *packet) { assert(packet->type == UP_PLAY_BEGIN); return true; }
static speaker_output_t speaker_output;
static struct {int16_t outgoing[MAX_FRAME]; int32_t tx[MAX_FRAME * 2];} buffers, *audio_buffers=&buffers;
static int16_t play_pcm[PLAY_CAPACITY];
static int64_t esp_timer_get_time(void) {return now;}
#define ESP_OK 0
#define pdMS_TO_TICKS(ms) ((ms)/10)
static int64_t eof_at, enabled_at;
static int din_released, hold_error;
static unsigned completed_descriptors(void) {return eof_at && now >= eof_at ? 1 : 0;}
static void vTaskDelay(unsigned ticks) {assert(ticks); now += ticks * 10000;}
static int gpio_hold_dis(int pin) {
    assert(pin==PIN_SPEAKER && completed_descriptors() && !enabled_at);
    if (!hold_error) din_released++;
    return hold_error;
}
static int gpio_set_level(int pin, int level) {
    assert(pin == PIN_AMP_ENABLE && level == 1 && din_released == 1 && !enabled_at);
    enabled_at = now;
    return ESP_OK;
}
static bool speaker_dma_drained(unsigned a, unsigned b, unsigned n) {return a-b >= n;}
static bool send_event(uplink_type_t type, unsigned id) {
    if (type == UP_PLAY_ABORT) play_aborted = id;
    else if (type == UP_PLAY_DONE) done = id;
    else {
        assert(type == UP_ABORT);
        aborted = id;
    }
    return true;
}
int audio_volume(void) {return volume;}
void audio_cancel_turn(uint32_t id) {cancelled = id;}
"""

checks = """
static void reset(size_t threshold) {
    memset(&play, 0, sizeof(play));
    memset(&telemetry, 0, sizeof(telemetry));
    now = 1000000;
    assert(begin_play(turn_id, false, threshold, threshold != LOCAL_PLAY_START_SAMPLES, NULL));
}
static void push(size_t samples) {
    int16_t pcm[MAX_WIRE_BYTES / 2] = {0};
    while (samples) {
        size_t n = samples > MAX_WIRE_BYTES / 2 ? MAX_WIRE_BYTES / 2 : samples;
        assert(audio_push_play(turn_id, pcm, n * sizeof(int16_t)));
        samples -= n;
    }
}
static int simulate_start(size_t threshold, size_t samples_per_tick) {
    reset(threshold);
    for (int elapsed = 0; elapsed < 5000; elapsed += 32, now += 32000) {
        push(samples_per_tick);
        if (fill_output(now).pcm) return elapsed;
    }
    return -1;
}
// HTTP and WebSocket both use this ring. Model 3x real-time synthesis,
// a 3.84 s gap after 3.07 s of delivery, then a second burst across wrap.
static void cloud_gap(size_t threshold) {
    reset(threshold);
    enum { total_frames = 350 };
    int16_t packet[MAX_FRAME];
    unsigned sent = 0, heard = 0;
    int first = -1;
    for (int tick = 0; tick < 600 && heard < total_frames; tick++, now += 32000) {
        if (tick < 96 || tick >= 216) {
            for (int j = 0; j < 3 && sent < total_frames && audio_play_room(turn_id) >= (size_t)frame; ++j) {
                for (int i = 0; i < frame; ++i) packet[i] = (int16_t)(sent + 1);
                assert(audio_push_play(turn_id, packet, frame * sizeof(int16_t)));
                if (++sent == total_frames) audio_end_play(turn_id);
            }
        }
        speaker_block_t block = fill_output(now);
        if (!block.pcm) continue;
        if (first < 0) first = tick * 32;
        ++heard;
        for (int i = 0; i < frame; ++i) assert(audio_buffers->outgoing[i] == (int)heard);
        output_result(block, true, true);
    }
    assert(first == 160 && sent == total_frames && heard == sent && !play.length);
    assert(!telemetry.playback_underruns);
}
int main(void) {
    assert(!release_amplifier(0) && now == 150000 && !enabled_at && !din_released);
    eof_at = now + 16000;
    hold_error = 1;
    assert(!release_amplifier(0) && !enabled_at && !din_released);
    hold_error = 0;
    eof_at = now + 16000;
    assert(release_amplifier(0) && enabled_at >= eof_at && now - enabled_at >= 10000);
    assert(din_released == 1);
    eof_at = 0;
    puts("PASS silent DMA required before DIN release and amplifier enable, no enable on timeout or hold error");
    // Even when the speaker is silent the writer must feed I2S and update
    // the health indicator. A failed write must not advance it.
    now = 1152000;
    output_result((speaker_block_t){0}, true, false);
    assert(tx_at_ms == 1152 && !telemetry.i2s_tx_errors);
    now += 32000;
    output_result((speaker_block_t){0}, false, false);
    assert(tx_at_ms == 1152 && telemetry.i2s_tx_errors == 1);
    now += 32000;
    output_result((speaker_block_t){0}, true, false);
    assert(tx_at_ms == 1216 && telemetry.i2s_tx_errors == 1);
    puts("PASS TX health reflects silent frames and excludes failed writes");
    atomic_bool tts_cancelled = true;
    assert(!audio_begin_local_play(turn_id, &tts_cancelled) && !play.active);
    atomic_store(&tts_cancelled, false);
    assert(audio_begin_local_play(turn_id, &tts_cancelled));
    atomic_store(&tts_cancelled, true);
    const int16_t sample = 7;
    assert(!audio_push_local_play(turn_id, &sample, sizeof(sample), &tts_cancelled) && !play.length);

    cloud_gap(PLAY_START_SAMPLES);
    cloud_gap(STREAM_PLAY_START_SAMPLES);
    puts("PASS 3.84 s network gap after fast start, ordered PCM across ring wrap, no gap or extra startup delay");

    // Three times real-time delivery, very slow delivery, and a fast local synth.
    assert(simulate_start(STREAM_PLAY_START_SAMPLES, 1536) == 160);
    assert(simulate_start(STREAM_PLAY_START_SAMPLES, 768) == 576);
    assert(simulate_start(PLAY_START_SAMPLES, 1536) == 160);
    assert(simulate_start(STREAM_PLAY_START_SAMPLES, 256) == 2976);
    assert(simulate_start(LOCAL_PLAY_START_SAMPLES, 1024) == 128);

    // The average bitrate looks healthy, but two bursts spaced 512 ms
    // apart should carry at least 1024 ms before the first frame plays.
    reset(STREAM_PLAY_START_SAMPLES);
    push(14 * frame);
    assert(!fill_output(now).pcm);
    now += 512000;
    push(14 * frame);
    assert(!fill_output(now).pcm);
    now += 32000;
    push(4 * frame);
    for (int i = 0; i < 32; ++i, now += 32000) assert(fill_output(now).pcm);
    assert(!fill_output(now).pcm && telemetry.playback_underruns == 1);
    now += 1250000;
    push(SAMPLE_RATE * 2 - 1);
    assert(!fill_output(now).pcm);
    push(1);
    assert(fill_output(now).pcm);
    // An end marker during a refill must release even a tiny final packet.
    for (int i = 1; i < 62; ++i) { now += 32000; assert(fill_output(now).pcm); }
    now += 32000;
    assert(!fill_output(now).pcm && telemetry.playback_underruns == 2 && play.length == 256);
    audio_end_play(turn_id);
    assert(fill_output(now).pcm && !play.length);
    puts("PASS burst spacing raises startup and refill targets, complete tail always released");

    reset(STREAM_PLAY_START_SAMPLES);
    push(8000);   // One 500 ms burst followed by a trickle is not a fast stream.
    for (int i=0; i<7; ++i, now+=32000) {
        push(16);
        assert(!fill_output(now).pcm);
    }
    audio_end_play(turn_id);
    assert(fill_output(now).pcm);

    // When an unfinished stream underruns, measure just this refill interval.
    for (unsigned local=0; local<=1; ++local) {
        reset(local ? LOCAL_PLAY_START_SAMPLES : STREAM_PLAY_START_SAMPLES);
        push(16384);
        for (unsigned i=0; i<32; ++i, now+=32000) assert(fill_output(now).pcm);
        assert(!fill_output(now).pcm && telemetry.playback_underruns==1);
        now += 32000;
        push((local ? LOCAL_PLAY_START_SAMPLES : SAMPLE_RATE*896/1000) - 1);
        assert(!fill_output(now).pcm);
        push(1);
        assert(fill_output(now).pcm);
    }

    reset(STREAM_PLAY_START_SAMPLES);
    push(16384);
    for (unsigned i=0; i<32; ++i, now+=32000) assert(fill_output(now).pcm);
    now += PLAY_IDLE_US + 32000;
    assert(!fill_output(now).pcm && play.active && !play_aborted);
    push(16384);
    assert(fill_output(now).pcm);

    force_listen = true;
    assert(!audio_prepare_playback_retry(turn_id) && play.active);
    force_listen = false;
    assert(!audio_prepare_playback_retry(turn_id + 1) && play.active);
    assert(audio_prepare_playback_retry(turn_id) && !play.active && response_pending);
    assert(audio_begin_cloud_play(turn_id, false, true) && play.cloud_stream);
    push(5 * SAMPLE_RATE);
    now += 5500000;
    assert(!fill_output(now).pcm);
    assert(audio_prepare_playback_retry(turn_id) && !play.active);
    assert(audio_begin_cloud_play(turn_id, true, true));
    push(5 * SAMPLE_RATE);
    assert(!fill_output(now).pcm);
    audio_end_play(turn_id);
    assert(fill_output(now).pcm);
    reset(CLOUD_HOLD_SAMPLES);
    push(CLOUD_HOLD_SAMPLES);
    assert(fill_output(now).pcm);
    assert(PLAY_DRAIN_US > PLAY_CAPACITY * 1000LL * 1000 / SAMPLE_RATE);
    puts("PASS short reply held until validated, retry discards partial and long reply starts at limit");
    reset(CLOUD_HOLD_SAMPLES);
    push(STREAM_PLAY_START_SAMPLES);
    audio_release_short_hold(turn_id + 1);
    assert(!fill_output(now).pcm);
    audio_release_short_hold(turn_id);
    assert(fill_output(now).pcm);
    reset(CLOUD_HOLD_SAMPLES);
    push(SAMPLE_RATE * 3);
    audio_release_short_hold(turn_id);
    assert(!audio_play_room(turn_id) && !audio_play_room(turn_id + 1));
    int16_t extra = 1;
    assert(!audio_push_play(turn_id, &extra, sizeof(extra)));
    assert(fill_output(now).pcm);
    puts("PASS growing answer switches to streaming without discarding or overrunning queued PCM");
    reset(STREAM_PLAY_START_SAMPLES);
    assert(audio_play_room(turn_id) == 2 * SAMPLE_RATE && !audio_play_room(turn_id + 1));
    clear_play(PLAYBACK_I2S_ERROR);
    assert(!audio_prepare_playback_retry(turn_id) && !play.active);

    reset(LOCAL_PLAY_START_SAMPLES);
    now += PLAY_IDLE_US + 32000;
    assert(!fill_output(now).pcm && !play.active && play_aborted == turn_id);
    assert(telemetry.playback_result == PLAYBACK_TIMEOUT);

    reset(STREAM_PLAY_START_SAMPLES);
    play.paused_id = turn_id;
    capture_io_fault(0, false);
    assert(play.active && !play.paused_id && !aborted && !cancelled && telemetry.i2s_rx_errors==1);
    play.paused_id = turn_id;
    capture_io_fault(0, true);
    assert(play.active && !play.paused_id && !aborted && !cancelled && telemetry.i2s_rx_errors==1);
    capture_io_fault(turn_id, true);
    assert(aborted==turn_id && cancelled==turn_id && !strcmp(telemetry.capture_result,"capture_overrun"));
    capture_io_fault(turn_id, false);
    assert(telemetry.i2s_rx_errors==2 && !strcmp(telemetry.capture_result,"capture_io_error"));
    reset(CLOUD_HOLD_SAMPLES);
    push(512);
    audio_end_play(turn_id);
    play.paused_id = turn_id;
    interrupt_audio(PLAYBACK_NETWORK_LOST);
    assert(play.active && turn_id && !play.paused_id && fill_output(now).pcm);
    interrupt_audio(PLAYBACK_MANUAL);
    assert(!play.active && !turn_id && interrupted_id == 9);
    turn_id = 10;
    reset(LOCAL_PLAY_START_SAMPLES);
    interrupt_audio(PLAYBACK_NETWORK_LOST);
    assert(play.active && turn_id == 10);
    reset(STREAM_PLAY_START_SAMPLES);
    push(512);
    interrupt_audio(PLAYBACK_NETWORK_LOST);
    assert(!play.active && !turn_id && interrupted_id == 10 && telemetry.playback_result == PLAYBACK_NETWORK_LOST);
    telemetry.playback_result = PLAYBACK_COMPLETE;
    assert(audio_begin_debug_turn() && telemetry.playback_result == PLAYBACK_NONE);
    dialog_active = true;
    assert(!audio_reply(turn_id+1, CUE_VOLUME) && !play.active);
    volume = 0;
    assert(!audio_reply(turn_id, CUE_VOLUME) && !play.active && dialog_window.expires_us > now);
    volume = 28;
    assert(audio_reply(turn_id, CUE_VOLUME) && !dialog_window.expires_us);
    assert(play.clip == take && !play.buffering && !play.isolated && play.ended);
    assert(!audio_reply(turn_id, CUE_VOLUME));
    speaker_block_t cue = fill_output(now);
    assert(cue.pcm && cue.first_turn == turn_id && play.length == 238);
    output_result(cue, true, true);
    now += 32000;
    cue = fill_output(now);
    assert(cue.pcm && !cue.first_turn && !play.length);
    output_result(cue, true, true);
    assert(!fill_output(now).pcm && !dialog_window.expires_us && play.active);
    play.submitted_eof -= tx_dma_depth;
    assert(!fill_output(now).pcm && !play.active && done == turn_id);
    assert(dialog_window.opens_us == now + ECHO_TAIL_US);
    assert(dialog_window.expires_us == dialog_window.opens_us + 20000000 && !response_pending);
    assert(!telemetry.playback_underruns);
    dialog_window.voice.voiced_ms = 32;
    audio_navigation_result(turn_id, CUE_ARRIVED);
    assert(!play.active);
    dialog_window.voice.voiced_ms = 0;
    now = dialog_window.expires_us + 1;
    audio_navigation_result(turn_id, CUE_ARRIVED);
    assert(play.active && !dialog_active && !response_pending);
    clear_play(PLAYBACK_MANUAL);
    dialog_active = true;
    robot_config.wake_mode = VOICE_WAKE_EVERY_TURN;
    assert(audio_reply(turn_id, CUE_VOLUME));
    output_result(fill_output(now), false, false);
    assert(!play.active && !response_pending && !dialog_window.expires_us);
    puts("PASS instant flash cue, no underrun, mute, DMA drain, follow-up, late arrival and TX fault");
    puts("PASS Wi-Fi loss preserves completed and local audio, manual stop and partial stream cancellation still work");
    puts("PASS fast/slow network startup, short tails, burst rejection, cloud/local refill and RX/TX fault isolation");
}
"""
play_struct = audio[audio.index("static struct {\n    const uint8_t *clip;"):audio.index("} play;") + len("} play;")]
block_struct = re.search(r"typedef struct \{\n    uint32_t generation, first_turn;.*?speaker_block_t;", audio, re.S)[0]
source = declarations + play_struct + "\n" + block_struct + "\n"
source += "\n".join(function(name) for name in ("release_amplifier", "clear_play", "interrupt_audio", "next_turn_locked", "audio_begin_debug_turn", "audio_prepare_playback_retry",
                                                 "open_dialog_window", "audio_offer_followup", "start_cue_locked", "reply_locked",
                                                 "audio_reply", "audio_navigation_result",
                                                 "begin_play", "audio_begin_cloud_play", "audio_release_short_hold", "audio_begin_local_play",
                                                 "play_room_locked", "audio_play_room", "push_play", "audio_push_play",
                                                 "audio_push_local_play", "audio_end_play",
                                                 "fill_output", "capture_io_fault", "output_result")) + checks
with tempfile.TemporaryDirectory(prefix="rover-playback-") as tmp:
    program = Path(tmp) / "playback"
    subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    *shlex.split(os.getenv("CFLAGS", "")), "-I", root / "main", "-x", "c", "-",
                    root / "main/acoustics.c", "-lm", "-o", program], input=source, text=True, check=True)
    subprocess.run([program], check=True)

    layout = audio[audio.index("enum { REF_HISTORY"):audio.index("static uint32_t tx_queue_overruns")]
    callbacks = audio[audio.index("static void IRAM_ATTR publish_reference"):
                      audio.index("static bool IRAM_ATTR tx_queue_overflow")]
    (Path(tmp) / "reference_firmware.inc").write_text(layout + callbacks)
    reference = Path(tmp) / "echo-reference"
    subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    *shlex.split(os.getenv("CFLAGS", "")), "-I", tmp, "-I", root / "main",
                    root / "tests/echo_reference.c", "-o", reference], check=True)
    subprocess.run([reference], check=True)
