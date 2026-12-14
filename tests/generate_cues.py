"""Prepare a set of DeepSeek Stella takes, using the same 24 -> 16 kHz FIR as the rover.

Inputs are mono 16-bit 24 kHz <stem>.wav in a separate
directory. Run with --fetch only to explicitly request missing takes (billable).
Ordinary builds never invoke this script or need API credentials.
"""
import argparse
import array
import ctypes
from getpass import getpass
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import urllib.request
import wave

from wake_cues import ROOT, analyse, phrases


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args):
        return None


def fetch_missing(folder, lines):
    missing = [(stem, text) for stem, text in lines if not (folder / (stem + '.wav')).exists()]
    if not missing:
        return
    folder.mkdir(parents=True, exist_ok=True)
    client = urllib.request.build_opener(NoRedirect)
    token = os.getenv('DEEPSEEK_API_KEY')
    if not token and sys.stdin.isatty():
        token = getpass('DeepSeek API Key: ')
    if not token or not token.isascii() or not token.isprintable() or " " in token:
        raise ValueError('A valid DeepSeek API key is required for --fetch')
    for stem, text in missing:
        body = json.dumps(dict(text=text, voice_id='stella', format='pcm', filter_markdown=False)).encode()
        req = urllib.request.Request('https://api.deepseek.com/v1/tools/tts', body,
                                     {'Content-Type': 'application/json', 'Authorization': 'Bearer ' + token})
        with client.open(req, timeout=40) as response:
            raw = response.read(480001)
            if (response.status != 200 or not 9600 <= len(raw) <= 480000 or len(raw) % 2 or
                    raw.startswith(b'RIFF') or response.headers.get_content_type().startswith(('text/', 'application/json')) or
                    int(response.headers.get('Content-Length', len(raw))) != len(raw)):
                raise ValueError(f'{stem}: invalid or incomplete audio')
        with wave.open(str(folder / (stem + '.wav')), 'wb') as take:
            take.setparams((1, 2, 24000, 0, 'NONE', 'not compressed'))
            take.writeframes(raw)


def resampler(tmp):
    wrapper = tmp / 'resample.c'
    wrapper.write_text('''#include "audio_wire.h"
size_t convert(const uint8_t *src, size_t bytes, int16_t *dst) {
    pcm_resampler_t r = {0};
    size_t n = pcm_resample_24_to_16(&r, src, bytes, dst, bytes/2);
    return n + pcm_resampler_finish_16(&r, dst + n);
}
''')
    library = tmp / 'resample.so'
    subprocess.run(['cc', '-std=c11', '-shared', '-fPIC', '-I', ROOT / 'main',
                    wrapper, ROOT / 'main/audio_wire.c', '-o', library], check=True)
    convert = ctypes.CDLL(str(library)).convert
    convert.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.POINTER(ctypes.c_int16)]
    convert.restype = ctypes.c_size_t

    def run(raw):
        if not 9600 <= len(raw) <= 480000 or len(raw) % 2 or raw.startswith(b'RIFF'):
            raise ValueError('Expected a short raw 24 kHz PCM take')
        dst = (ctypes.c_int16 * (len(raw)//2))()
        n = convert(raw, len(raw), dst)
        assert n == (len(raw) + 2) // 3
        return array.array('h', dst[:n])
    return run


def trim(samples):
    # Keep consonants and the release of the last vowel. No tempo/pitch shifts.
    step = 80  # 5 ms at 16 kHz
    energy = [sum(v*v for v in samples[i:i+step]) for i in range(0, len(samples), step)]
    peak = max(energy)
    active = [i for i, v in enumerate(energy) if v > peak * 0.00036]
    if not active:
        raise ValueError('Empty recording')
    return samples[max(0, active[0]-6)*step:(active[-1]+13)*step]


def master(stem, samples):
    y = trim(samples)
    # Leave Stella's phrasing and dynamics intact. Adjust whole-clip gain,
    # catch occasional peaks, and fade only the quiet outer handles.
    level, _ = analyse(y.tobytes())
    target = -17.0 if stem.startswith('wake_') else -18.5
    gain = target - level
    filters = ('aresample=96000,'
               f'volume={gain:.2f}dB,alimiter=limit=0.55:attack=4:release=40:level=0:latency=1,'
               'aresample=16000,afade=t=in:ns=96,afade=t=out:ns=160:ss=' + str(len(y)-160))
    cmd = ['ffmpeg', '-nostdin', '-v', 'error', '-f', 's16le', '-ar', '16000', '-ac', '1',
           '-i', 'pipe:0', '-af', filters, '-f', 's16le', 'pipe:1']
    pcm = subprocess.run(cmd, input=y.tobytes(), capture_output=True, check=True).stdout
    if len(pcm) != 2*len(y):
        raise ValueError(f'{stem}: mastering changed the sample count')
    return pcm


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--fetch', action='store_true', help='Use the paid Stella API for missing takes')
    parser.add_argument('--output', type=Path, default=ROOT / 'main/cues')
    args = parser.parse_args()
    if args.source.resolve() == args.output.resolve() or args.source.resolve() == (ROOT / 'main/cues').resolve():
        parser.error('Store 24 kHz originals separately from firmware audio')
    if sys.byteorder != 'little':
        parser.error('Use a little-endian host')
    lines = phrases()
    if args.fetch:
        fetch_missing(args.source, lines)
    with tempfile.TemporaryDirectory() as scratch:
        convert = resampler(Path(scratch))
        finished = {}
        for stem, text in lines:
            with wave.open(str(args.source / (stem + '.wav')), 'rb') as take:
                if take.getparams()[:3] != (1, 2, 24000):
                    raise ValueError(f'{stem}: expected 24 kHz, 16-bit mono input')
                raw = take.readframes(take.getnframes())
                if len(raw) != 2*take.getnframes():
                    raise ValueError(f'{stem}: truncated WAV')
            pcm = master(stem, convert(raw))
            duration = len(pcm) / 32000
            if not 0.4 <= duration <= (1.05 if stem.startswith('wake_') else 2.0):
                raise ValueError(f'{stem}: review phrasing and pauses before replacing the set')
            print(stem, text, duration, *analyse(pcm), flush=True)
            finished[stem] = pcm
        args.output.mkdir(exist_ok=True, parents=True)
        for stem, pcm in finished.items():
            (args.output / (stem + '.pcm')).write_bytes(pcm)


if __name__ == '__main__':
    main()
