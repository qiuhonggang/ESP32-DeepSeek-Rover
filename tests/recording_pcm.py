"""Run the firmware capture, ASR preprocessing and real WAV request logic with host transport/heap stubs."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
main = root / "main"
cloud = (main / "cloud.c").read_text()


def section(first, following):
    start = cloud.index(first)
    return cloud[start:cloud.index(following, start)]


with tempfile.TemporaryDirectory(prefix="rover-recording-") as directory:
    work = Path(directory)
    (work / "model_path.h").write_text("#pragma once\ntypedef struct srmodel_list srmodel_list_t;\n")
    (work / "cloud_types.inc").write_text('#include "voice_commands.h"\n' +
                                         section("typedef enum { JOB_VOICE", "static utterance_t recording;"))
    (work / "cloud_capture.inc").write_text(
        section("static void release_payload(", "bool cloud_debug_text(")
        + section("bool cloud_uplink(", "static bool current(")
        + section("static int request_transcript(", "static const char *flash_finish_failure(")
        + section("static intent_t parse_command(", "static bool firmware_intent(")
    )
    (work / "esp_heap_caps.h").write_text("""
#pragma once
#include <stddef.h>
enum { MALLOC_CAP_SPIRAM = 1 };
void *test_malloc(size_t);
void *test_calloc(size_t, size_t);
void test_free(void *);
#define heap_caps_malloc(size, caps) test_malloc(size)
#define heap_caps_calloc(count, size, caps) test_calloc(count, size)
#define free test_free
""")
    binary = work / "recording"
    subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-D_POSIX_C_SOURCE=200809L",
                    "-Wall", "-Wextra", "-Werror", *shlex.split(os.getenv("CFLAGS", "")),
                    "-I", str(work), "-I", str(main), root / "tests/recording_pcm.c",
                    main / "acoustics.c", main / "audio_wire.c",
                    main / "intent.c", main / "wake_words.c", "-lm", "-o", binary], check=True)
    subprocess.run([binary], check=True)
