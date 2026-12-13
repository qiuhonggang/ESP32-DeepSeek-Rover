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
static const int16_t wake_silence[MAX_FRAME];
static unsigned wake_calls;
void pcm_raise_wake(int16_t *pcm, size_t n, int floor)
{
    assert(pcm == buffers.wake && n == (size_t)wake_frame && floor == 128);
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
    assert(keyword_detected(source, 128));
    assert(!keyword_detected(NULL, 128));
    assert(wake_calls == 3 + (SAMPLE_RATE * 3 / 2 + frame - 1) / frame);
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
