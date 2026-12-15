"""Exercise the rover's capture ordering on a host without I²S or ESP-SR binaries."""

from pathlib import Path
import os
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
audio = (root / "main/audio.c").read_text()


def function(name):
    start = audio.index("static bool " + name + "(")
    return audio[start:audio.index("\n}", start) + 2]


stub = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "robot.h"
#include "dialog_window.h"
static const int frame = 512;
static struct {
    int16_t wake[2048];
} buffers, *audio_buffers = &buffers;
static int wake_used, wake_model = 1, wake_frame = 512;
static unsigned wake_calls, gain_calls;
static unsigned mic_ready;
static unsigned uxQueueMessagesWaiting(unsigned queued) { return queued; }
void pcm_raise_keyword(int16_t *pcm, size_t n, int floor, unsigned *recent)
{
    assert(pcm == buffers.wake && n == (size_t)wake_frame && floor == 128 && recent);
    ++gain_calls;
}
static int detect(int model, int16_t *pcm)
{
    assert(model == wake_model);
    ++wake_calls;
    return pcm[0] == 4000;
}
static const struct { int (*detect)(int, int16_t *); } wake_stub = {detect}, *wake = &wake_stub;
"""
checks = r"""
int main(void)
{
    int16_t source[MAX_FRAME] = {4000};
    assert(keyword_detected(source, 128));
    for (int i = 0; i < 150; ++i) assert(!keyword_detected(NULL, 128));
    assert(wake_calls == 1 + (SAMPLE_RATE * 3 / 2 + frame - 1) / frame);
    assert(gain_calls <= 2);
    assert(keyword_detected(source, 128));
    assert(!keyword_detected(NULL, 128));
    assert(wake_calls == 3 + (SAMPLE_RATE * 3 / 2 + frame - 1) / frame);
    assert(gain_calls <= 4);
    unsigned before = wake_calls;
    mic_ready = 2;
    assert(!keyword_detected(NULL, 128) && wake_calls == before);
    assert(keyword_detected(source, 128) && wake_calls == before + 1);
    mic_ready = 0;
    assert(!keyword_detected(NULL, 128) && wake_calls == before + 2);
    puts("PASS defer only synthetic silence on backlog, never drop live wake input");
    puts("PASS WakeNet flushes stale speech, stops silent inference and resumes on the first live frame");
    for (unsigned step = 16; step <= 32; step *= 2) {
        dialog_voice_t candidate = {0};
        unsigned frames = 0;
        // One voiced block, a 64 ms gap and the rest of the command onset.
        for (unsigned ms = 0; ms < DIALOG_START_MS + DIALOG_GAP_MS; ms += step) {
            bool voiced = ms < step || ms >= step + DIALOG_GAP_MS;
            frames = candidate_frame_count(frames, &candidate);
            bool ready = dialog_voice_step(&candidate, true, voiced, step, DIALOG_START_MS);
            assert(ready == (ms + step == DIALOG_START_MS + DIALOG_GAP_MS));
        }
        assert(frames * step == DIALOG_START_MS + DIALOG_GAP_MS);
        dialog_voice_step(&candidate, false, false, step, DIALOG_START_MS);
        assert(candidate_frame_count(frames, &candidate) == 1);
    }
    int32_t pair[2] = {INT32_MAX, 100 * 16384};
    assert(capture_right(pair) == 100);
    pair[0] = INT32_MIN;
    assert(capture_right(pair) == 100);
    pair[1] = INT32_MIN;
    assert(capture_right(pair) == INT16_MIN);
    puts("PASS disconnected slot cannot enter wake or ASR input");
}
"""
with tempfile.TemporaryDirectory(prefix="rover-mic-") as work:
    program = Path(work) / "mic"
    source = '#include <stdbool.h>\n#include <stdint.h>\n#include "robot.h"\n' + stub
    onset = audio[audio.index("static unsigned candidate_frame_count("):]
    source += onset[:onset.index("\n}") + 2] + "\n"
    source += function("keyword_detected") + "\n"
    for name in ["mic_sample", "capture_right"]:
        fn = audio[audio.index("static int16_t " + name + "("):]
        source += fn[:fn.index("\n}") + 2] + "\n"
    source += checks
    subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    *shlex.split(os.getenv("CFLAGS", "")), "-I", str(root / "main"),
                    "-x", "c", "-", "-o", str(program)], input=source, text=True, check=True)
    subprocess.run([program], check=True)

    # Test the production signal path separately from the mock WakeNet above.
    signal = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "robot.h"
#include "dialog_window.h"
static void signal_frame(int16_t *pcm, int count, int rms)
{
    for (int i = 0; i < count; ++i) pcm[i] = (i % 64 < 32) ? rms : -rms;
}
int main(void)
{
    const int floor = voice_wake_gain_floor(&(voice_noise_t){.rms = 80, .count = 48});
    assert(floor == 120);
    for (int n = 256; n <= 1024; n *= 2) {
        int16_t vad[1024], wake[1024];
        unsigned recent = 0;
        int levels[] = {80, 100, 133, 133, 168, 80, 80, 80, 80, 80, 80, 133};
        for (unsigned j = 0; j < sizeof(levels) / sizeof(*levels); ++j) {
            signal_frame(vad, n, levels[j]);
            memcpy(wake, vad, n * sizeof(*wake));
            pcm_raise_wake(vad, n, floor);
            pcm_raise_keyword(wake, n, floor, &recent);
            if (j == 3 || j == 4) {
                assert(pcm_rms(wake, n) >= 2 * pcm_rms(vad, n));
                assert(pcm_rms(wake, n) <= 1400);
            } else assert(!memcmp(vad, wake, n * sizeof(*wake)));
        }
        assert(recent);
        signal_frame(wake, n, 168);
        wake[3] = INT16_MIN;
        pcm_raise_keyword(wake, n, floor, &recent);
        assert(wake[3] == INT16_MIN);
        signal_frame(vad, n, 345);
        memcpy(wake, vad, n * sizeof(*wake));
        pcm_raise_wake(vad, n, 280);
        pcm_raise_keyword(wake, n, 280, &recent);
        assert(!recent && !memcmp(wake, vad, n * sizeof(*wake)));
    }
    puts("PASS weak wake support after onset, background, expiry, loud rooms and peak limits");
}
"""
    subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    *shlex.split(os.getenv("CFLAGS", "")), "-I", str(root / "main"),
                    "-x", "c", "-", root / "main/acoustics.c", "-lm", "-o", str(program)],
                   input=signal, text=True, check=True)
    subprocess.run([program], check=True)

    # Run the actual capture loop. Only time, the devices, models and
    # consumers are simulated, so ordering between probes and turns is tested.
    work = Path(work)
    (work / "model_path.h").write_text("typedef struct models srmodel_list_t;\n")
    def section(first, following):
        start = audio.index(first)
        return audio[start:audio.index(following, start)]

    (work / "turn_data.inc").write_text(
        section("#define PREROLL ", "const wake_option_t *audio_selected_wake(")
        + section("typedef enum { LISTEN_NONE", "static bool initialized;")
        + section("static uint32_t turn_id;", "static int16_t *play_pcm;")
        + section("static unsigned preroll_capacity;", "static speaker_output_t speaker_output;"))
    commands = (root / "main/voice_commands.c").read_text()
    (work / "turn_loop.inc").write_text(
        section("static void clear_play(", "static void interrupt_audio(")
        + section("static uint32_t next_turn_locked(", "uint32_t audio_begin_debug_turn(")
        + section("void audio_cancel_turn(", "void audio_recover_playback(")
        + section("static bool send_event(uplink_type_t type, uint32_t id)\n{", "// Called only by the TX ISR")
        + section("static int16_t mic_sample(", "static bool signal_is_speech(")
        + section("static voice_command_t current_voice_command(", "static void setup_wake(")
        + section("static speech_focus_t focus_from_wake(", "static void restore_speaker_tail(")
        + commands[commands.index("bool voice_commands_local("):]
        + section("static void audio_task(", "void audio_prepare_pins("))
    subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    *shlex.split(os.getenv("CFLAGS", "")), "-I", str(root / "main"), "-I", work,
                    root / "tests/voice_turns.c", root / "main/acoustics.c", "-lm", "-o", program], check=True)
    subprocess.run([program], check=True)
