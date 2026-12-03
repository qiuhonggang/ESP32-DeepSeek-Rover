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


# Compile the production capture functions unchanged. Only the two IDF queue
# operations and task storage are replaced for deterministic frame delivery.
layouts = audio[audio.index("typedef struct {\n    uint32_t sequence;"):audio.index("static QueueHandle_t array_inputs")]
stub = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "robot.h"
#include "dialog_window.h"
#define pdTRUE 1
static const int frame = 512, array_feed_samples = 1024, ARRAY_DELAY_FRAMES = 3;
static int array_inputs = 1, array_outputs = 2;
static array_mic_frame_t array_history[4];
static struct {
    int16_t mic_l[MAX_FRAME], mic_r[MAX_FRAME], mono[MAX_FRAME];
    array_voice_frame_t array_output;
} buffers, *audio_buffers = &buffers;
static unsigned sent[32], sent_count, received;
static array_voice_frame_t results[16];
static unsigned read_at, queued;
static int xQueueSend(int queue, const array_mic_frame_t *item, int wait)
{
    assert(queue == array_inputs && !wait);
    assert(!item->live && sent_count < 32);
    sent[sent_count++] = item->sequence;
    return pdTRUE;
}
static int xQueueReceive(int queue, array_voice_frame_t *item, int wait)
{
    assert(queue == array_outputs && !wait);
    if (read_at == queued) return 0;
    *item = results[read_at++];
    ++received;
    return pdTRUE;
}
"""
checks = r"""
int main(void)
{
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
    for (int n = 0; n <= 20; ++n) {
        const bool live = n >= 6 && n <= 12;
        const bool enhance = !live && n >= 13;
        const int mult = live ? 160 : 2; // loud playback then a quiet caller
        for (int i = 0; i < frame; ++i) {
            int sign = (i & 1) ? 1 : -1;
            buffers.mic_l[i] = sign * mult * (n + 2);
            buffers.mic_r[i] = sign * mult * n;
            buffers.mono[i] = sign * mult * (n + 1);
        }
        if (n == 13 || n == 14) results[queued++].sequence = n - 3; // stale playback
        if (n == 16) results[queued++].sequence = 16;               // early; match on frame 19
        bool use_result = enhance_mic_array(live, enhance, false);
        assert(use_result == (n == 19));
        int source = live ? n : n - 3;
        bool priming = source < 0 || (!live && source >= 6 && source <= 12);
        for (int i = 0; i < frame; ++i) {
            int sign = (i & 1) ? 1 : -1;
            assert(buffers.mic_l[i] == (priming ? 0 : sign * mult * (source + 2)));
            assert(buffers.mic_r[i] == (priming ? 0 : sign * mult * source));
            assert(buffers.mono[i] == (priming ? 0 : sign * mult * (source + 1)));
        }
    }
    assert(sent_count == 8 && received == 3);
    // A dropped DMA descriptor separates the two timelines. The pre-gap AFE
    // data must never reappear during the three raw-history priming frames.
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < frame; ++j) buffers.mic_l[j] = buffers.mic_r[j] = buffers.mono[j] = 4000;
        assert(!enhance_mic_array(false, false, i == 0));
        for (int j = 0; j < frame; ++j) assert(buffers.mono[j] == 0);
    }
    for (unsigned i = 0; i < sent_count; ++i) assert(sent[i] == 13 + i);
    assert(capture_needs_raw(true, false, false, 78, 160, 144));
    assert(!capture_needs_raw(true, false, false, 78, 143, 144));
    assert(!capture_needs_raw(true, false, false, 144, 310, 144));
    assert(!capture_needs_raw(false, false, false, 78, 160, 144));
    assert(!capture_needs_raw(true, true, false, 78, 160, 144));
    assert(!capture_needs_raw(true, false, true, 78, 160, 144));
    puts("PASS live stereo, isolated echo tail, delayed speech, quiet capture and gapped VAD onset");
}
"""
with tempfile.TemporaryDirectory(prefix="rover-mic-") as work:
    program = Path(work) / "mic"
    source = '#include <stdbool.h>\n#include <stdint.h>\n#include "robot.h"\n' + layouts + stub
    onset = audio[audio.index("static unsigned candidate_frame_count("):]
    source += onset[:onset.index("\n}") + 2] + "\n"
    source += function("enhance_mic_array") + "\n" + function("capture_needs_raw") + checks
    subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    *shlex.split(os.getenv("CFLAGS", "")), "-I", str(root / "main"),
                    "-x", "c", "-", "-o", str(program)], input=source, text=True, check=True)
    subprocess.run([program], check=True)
