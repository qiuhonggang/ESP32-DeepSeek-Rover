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
#define taskENTER_CRITICAL(lock) ((void)0)
#define taskEXIT_CRITICAL(lock) ((void)0)
#define PLAY_CAPACITY (2 * SAMPLE_RATE)
#define TEST_TONE_ID UINT32_MAX
#define WAKE_CUE_ID (UINT32_MAX - 1)
#define TEST_TONE_SAMPLES (SAMPLE_RATE / 2)
#define PLAY_IDLE_US 8000000
#define WAKE_CUE_TAIL_US 120000
#define ECHO_TAIL_US 250000
static const int frame = 512;
static bool initialized = true, dialog_active, response_pending, force_listen;
static uint32_t turn_id = 9, finished_approach_prompt, aborted, cancelled, play_aborted;
static dialog_window_t dialog_window;
static unsigned tx_dma_depth = 6;
static int64_t now;
static audio_status_t telemetry;
static speaker_output_t speaker_output;
static struct {int16_t outgoing[MAX_FRAME]; int32_t tx[MAX_FRAME * 2];} buffers, *audio_buffers=&buffers;
static int16_t play_pcm[PLAY_CAPACITY];
static int64_t esp_timer_get_time(void) {return now;}
static unsigned completed_descriptors(void) {return 0;}
static bool speaker_dma_drained(unsigned a, unsigned b, unsigned n) {return a-b >= n;}
static void open_dialog_window(int64_t at, int delay, bool wake) {(void)at; (void)delay; (void)wake;}
static void nav_approach_prompt_done(unsigned id, int64_t at) {(void)id; (void)at;}
static bool send_event(uplink_type_t type, unsigned id, direction_t d) {
    assert(d == DIR_UNKNOWN);
    if (type == UP_PLAY_ABORT) play_aborted = id;
    else {
        assert(type == UP_ABORT);
        aborted = id;
    }
    return true;
}
int audio_volume(void) {return 28;}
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
int main(void) {
    atomic_bool tts_cancelled = true;
    assert(!audio_begin_local_play(turn_id, &tts_cancelled) && !play.active);
    atomic_store(&tts_cancelled, false);
    assert(audio_begin_local_play(turn_id, &tts_cancelled));
    atomic_store(&tts_cancelled, true);
    const int16_t sample = 7;
    assert(!audio_push_local_play(turn_id, &sample, sizeof(sample), &tts_cancelled) && !play.length);

    // Three times real-time delivery, very slow delivery, and a fast local synth.
    assert(simulate_start(STREAM_PLAY_START_SAMPLES, 1536) == 160);
    assert(simulate_start(STREAM_PLAY_START_SAMPLES, 768) == 576);
    assert(simulate_start(PLAY_START_SAMPLES, 1536) == 160);
    assert(simulate_start(STREAM_PLAY_START_SAMPLES, 256) == 2976);
    assert(simulate_start(LOCAL_PLAY_START_SAMPLES, 1024) == 128);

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
    assert(audio_begin_cloud_play(turn_id, false) && play.cloud_stream);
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
    puts("PASS fast/slow network startup, short tails, burst rejection, cloud/local refill and RX/TX fault isolation");
}
"""
play_struct = audio[audio.index("static struct {\n    const uint8_t *clip;"):audio.index("} play;") + len("} play;")]
block_struct = re.search(r"typedef struct \{\n    uint32_t generation, first_turn;.*?speaker_block_t;", audio, re.S)[0]
source = declarations + play_struct + "\n" + block_struct + "\n"
source += "\n".join(function(name) for name in ("clear_play", "audio_prepare_playback_retry",
                                                 "begin_play", "audio_begin_cloud_play", "audio_begin_local_play", "push_play", "audio_push_play",
                                                 "audio_push_local_play", "audio_end_play",
                                                 "fill_output", "capture_io_fault")) + checks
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
