"""Check the four embedded wake replies, or rebuild them from the original voice takes."""
import argparse
import ctypes
import math
from pathlib import Path
import re
import struct
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SOURCE_REV = '633b4e4'
# Fixed gains measured on the original takes, targeting -13.5 LUFS before the user's volume.
MAKEUP_DB = (9.2, 12.1, 8.7, 7.6)
RAW_INPUT = ['ffmpeg', '-nostdin', '-hide_banner', '-nostats',
             '-f', 's16le', '-ar', '16000', '-ac', '1', '-i', 'pipe:0']


def master(raw, gain):
    # A small presence boost for consonants, gentle compression and an oversampled
    # look-ahead limiter. Compensate its delay to preserve the word and cue length.
    filters = ('aresample=96000,equalizer=f=2400:t=q:w=0.9:g=2,'
               'acompressor=threshold=0.12:ratio=2.5:attack=3:release=75:knee=3:detection=rms,'
               f'volume={gain:.1f}dB,alimiter=limit=0.60:attack=4:release=60:level=0:latency=1,'
               'aresample=16000')
    cmd = [*RAW_INPUT, '-v', 'error', '-af', filters, '-f', 's16le', '-ar', '16000', '-ac', '1', 'pipe:1']
    return subprocess.run(cmd, input=raw, capture_output=True, check=True).stdout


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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--regenerate', action='store_true', help='Write the original takes after mastering')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as directory:
        scratch = Path(directory)
        check_i2s_writes(scratch)
        check_stream_queue(scratch)
        check_files(args.regenerate, build_renderer(scratch))


def check_files(regenerate, render):
    loudnesses = []
    for num, gain in enumerate(MAKEUP_DB, 1):
        rel = f'main/cues/wake_{num}.pcm'
        source = subprocess.check_output(['git', '-C', str(ROOT), 'show', f'{SOURCE_REV}:{rel}'])
        path = ROOT / rel
        pcm = master(source, gain) if regenerate else path.read_bytes()
        old_i, old_peak = analyse(source)
        new_i, peak = analyse(pcm)
        samples = [s[0] for s in struct.iter_unpack('<h', pcm)]
        assert len(pcm) == len(source) and not pcm.startswith(b'RIFF'), rel
        assert max(map(abs, samples)) < 32767 and abs(sum(samples) / len(samples)) < 16, rel
        assert math.isclose(new_i, -13.5, abs_tol=0.3) and new_i >= old_i + 2.0, rel
        assert peak <= -4.2 and peak <= old_peak, rel
        assert not any(render(pcm, 0)), rel
        old_out, old_out_peak = analyse(render(source, 41))
        new_out, new_out_peak = analyse(render(pcm, 41))
        assert new_out >= old_out + 1.8 and new_out_peak <= old_out_peak + 0.1, rel
        _, max_out_peak = analyse(render(pcm, 75))
        assert max_out_peak < -5.0, rel
        if regenerate:
            path.write_bytes(pcm)
        loudnesses.append(new_i)
        print(f'{path.name}  {len(samples)} samples  {old_i:.1f} -> {new_i:.1f} LUFS, '
              f'{old_peak:.1f} -> {peak:.1f} dBTP; volume 41: {old_out:.1f} -> {new_out:.1f} LUFS')
    assert max(loudnesses) - min(loudnesses) <= 0.5


if __name__ == '__main__':
    main()
