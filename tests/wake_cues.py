"""Check all embedded speech takes and the actual speaker render path."""
import argparse
import ctypes
import math
from pathlib import Path
import re
import struct
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
RAW_INPUT = ['ffmpeg', '-nostdin', '-hide_banner', '-nostats',
             '-f', 's16le', '-ar', '16000', '-ac', '1', '-i', 'pipe:0']


def phrases():
    return re.findall(r'CUE\(\w+, (\w+), "([^"]+)"\)', (ROOT / 'main/cues.def').read_text())


def analyse(raw):
    cmd = [*RAW_INPUT, '-af', 'ebur128=peak=true', '-f', 'null', '-']
    log = subprocess.run(cmd, input=raw, capture_output=True, check=True).stderr.decode()
    summary = log.rsplit('Summary:', 1)[1]
    loudness = float(re.search(r'\bI:\s+([-\d.]+) LUFS', summary)[1])
    true_peak = float(re.search(r'Peak:\s+([-\d.]+) dBFS', summary)[1])
    return loudness, true_peak


def build_renderer(directory):
    shim = directory / 'render.c'
    shim.write_text(r'''#include "robot.h"
#include <assert.h>
#include <string.h>

void render(const int16_t *pcm, int count, int volume, int16_t *out)
{
    speaker_output_t state = {0};
    int32_t stereo[2 * MAX_FRAME];
    for (int at = 0; at < count; at += MAX_FRAME) {
        int n = count - at < MAX_FRAME ? count - at : MAX_FRAME;
        pcm_speaker_render(&state, pcm + at, n, MAX_FRAME, at == 0, at + n == count, volume, stereo);
        for (int i = 0; i < MAX_FRAME; ++i) {
            assert(stereo[2*i] == stereo[2*i + 1]);
            assert((stereo[2*i] & 65535) == 0);
            if (volume == 0 || i >= n) assert(stereo[2*i] == 0);
            if (i < n) out[at+i] = (int16_t)(stereo[2*i] >> 16);
        }
    }
    pcm_speaker_render(&state, NULL, 0, MAX_FRAME, false, false, volume, stereo);
    for (int i = 0; i < 2 * MAX_FRAME; ++i) assert(stereo[i] == 0);
}
''')
    library = directory / 'render.so'
    subprocess.run(['cc', '-shared', '-fPIC', '-std=c11', '-I', str(ROOT / 'main'), str(shim),
                    str(ROOT / 'main/acoustics.c'), '-lm', '-o', str(library)], check=True)
    fn = ctypes.CDLL(str(library)).render
    ptr = ctypes.POINTER(ctypes.c_int16)
    fn.argtypes, fn.restype = [ptr, ctypes.c_int, ctypes.c_int, ptr], None

    def render(raw, volume):
        array = ctypes.c_int16 * (len(raw) // 2)
        src, dst = array.from_buffer_copy(raw), array()
        fn(src, len(src), volume, dst)
        return bytes(dst)
    return render


def check_i2s_writes(directory):
    driver = directory / 'driver'
    driver.mkdir()
    (driver / 'i2s_std.h').write_text('''#include <stdint.h>
#include <stddef.h>
typedef void *i2s_chan_handle_t;
typedef int esp_err_t;
enum { ESP_OK, ESP_ERR_INVALID_STATE, ESP_ERR_TIMEOUT };
esp_err_t i2s_channel_write(i2s_chan_handle_t, const void *, size_t, size_t *, uint32_t);
''')
    binary = directory / 'test-speaker-tx'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-I', str(directory),
                    '-I', str(ROOT / 'main'), str(ROOT / 'tests/speaker_tx.c'), '-o', str(binary)], check=True)
    subprocess.run([binary], check=True)


def check_stream_queue(directory):
    cloud = (ROOT / 'main/cloud.c').read_text()
    (directory / 'stream_pump.inc').write_text(
        cloud[cloud.index('static bool tts_stream_pump('):cloud.index('static bool flush_stream_text(')])
    (directory / 'esp_heap_caps.h').write_text('''#include <stddef.h>
enum { MALLOC_CAP_SPIRAM = 1, MALLOC_CAP_8BIT = 2 };
void *heap_caps_malloc(size_t, unsigned);
void heap_caps_free(void *);
''')
    binary = directory / 'test-tts-queue'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-I', str(directory),
                    '-I', str(ROOT / 'main'), str(ROOT / 'tests/tts_pcm_queue.c'),
                    str(ROOT / 'main/tts_pcm_queue.c'), str(ROOT / 'main/audio_wire.c'),
                    '-o', str(binary)], check=True)
    subprocess.run([binary], check=True)


def check_commands(directory):
    cloud = (ROOT / 'main/cloud.c').read_text()
    sections = [('static cue_t motion_feedback_cue(', 'static const char *intent_name('),
                ('static int voice_pwm(', 'static void finish_dialog('),
                ('static bool local_motion(', 'void cloud_local_voice_command('),
                ('static void finish_motion(', 'static bool firmware_intent('),
                ('static void handle_volume_command(', 'static void handle(')]
    (directory / 'cue_commands.inc').write_text('\n'.join(
        cloud[cloud.index(start):cloud.index(end, cloud.index(start))] for start, end in sections))
    # Enter handle() with an ASR transcript, stopping at the streaming chat boundary.
    dispatch = cloud.index('    static uint32_t clarify_turn;', cloud.index('static void handle('))
    (directory / 'cue_transcript.inc').write_text(cloud[dispatch:cloud.index('    if (stream_chat(', dispatch)])
    (directory / 'model_path.h').write_text('typedef struct models srmodel_list_t;\n')
    binary = directory / 'cue_commands'
    subprocess.run(['cc', '-std=c11', '-D_POSIX_C_SOURCE=200809L', '-Wall', '-Wextra', '-Werror', '-I', str(directory),
                    '-I', str(ROOT / 'main'), str(ROOT / 'tests/cue_commands.c'),
                    str(ROOT / 'main/intent.c'), str(ROOT / 'main/wake_words.c'),
                    '-o', str(binary)], check=True)
    subprocess.run([binary], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--firmware', type=Path, help='Check that the app image contains each PCM take exactly once')
    args = parser.parse_args()
    if args.firmware:
        check_firmware(args.firmware.read_bytes())
    with tempfile.TemporaryDirectory() as directory:
        scratch = Path(directory)
        check_i2s_writes(scratch)
        check_stream_queue(scratch)
        check_commands(scratch)
        check_files(build_renderer(scratch))


def check_firmware(image):
    cues = phrases()
    for name, _ in cues:
        pcm = (ROOT / 'main/cues' / (name + '.pcm')).read_bytes()
        copies = image.count(pcm)
        if copies != 1:
            raise ValueError(f'{name}: expected one exact copy in the app image, found {copies}')
    print(f'PASS {len(cues)} embedded voice clips match the source PCM byte for byte')


def check_files(render):
    cues = phrases()
    names = {name for name, _ in cues}
    folder = ROOT / 'main/cues'
    assert len(names) == len(cues) and {p.stem for p in folder.glob('*.pcm')} == names | {'gamepad_paired'}
    assert {n for n in names if n.startswith('wake_')} == {f'wake_{i}' for i in range(1, 5)}
    for name, text in cues:
        pcm = (folder / (name + '.pcm')).read_bytes()
        level, peak = analyse(pcm)
        samples = [s[0] for s in struct.iter_unpack('<h', pcm)]
        wake = name.startswith('wake_')
        assert not pcm.startswith(b'RIFF') and 0.4 <= len(pcm)/32000 <= (1.05 if wake else 2.0), name
        assert max(map(abs, samples)) < 32767 and abs(sum(samples)/len(samples)) < 16, name
        assert max(abs(samples[0]), abs(samples[-1])) < 80, name
        # Match the level of spoken Stella answers. Allow the limiter to
        # attenuate transients without forcing a high gain on quieter vowels.
        target, tolerance = (-17.0, 0.4) if wake else (-18.5, 1.1)
        assert math.isclose(level, target, abs_tol=tolerance) and peak <= -4.2, name
        assert not any(render(pcm, 0)), name
        volume_41, _ = analyse(render(pcm, 41))
        _, max_out_peak = analyse(render(pcm, 100))
        assert max_out_peak <= -3.0, (name, max_out_peak)
        assert abs(volume_41 - level - 20 * math.log10(0.41)) < 1.0, (name, volume_41, level)
        print(f'{name} {text} {len(pcm)/32000:.3f}s {level} LUFS {peak} dBTP, 41% {volume_41} LUFS 100% {max_out_peak} dBTP')
    print(f'PASS {len(cues)} mastered Mandarin cues, mute, loudness, true peak and rendered headroom')


if __name__ == '__main__':
    main()
