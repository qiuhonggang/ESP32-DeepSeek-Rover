"""Test the actual voice task and cloud wait loop with a controllable scheduler."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

repo = Path(__file__).resolve().parents[1]
cloud = (repo / "main/cloud.c").read_text()
sdk = r'''
#pragma once
#include "control_sdk.h"
#include <stdlib.h>
#define heap_caps_malloc_prefer(size, ...) malloc(size)
int xTaskCreate(void (*worker)(void *), const char *name, unsigned stack, void *data,
                unsigned priority, void *task);
void vTaskDelete(void *task);
enum { XIAOLE_VOICE_BYTES = 32, ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_FAT, ESP_PARTITION_MMAP_DATA };
typedef struct { size_t size; } esp_partition_t;
typedef int esp_partition_mmap_handle_t;
static inline const esp_partition_t *esp_partition_find_first(int type, int subtype, const char *name)
{
    (void)type; (void)subtype; (void)name;
    static const esp_partition_t partition = {.size = XIAOLE_VOICE_BYTES};
    return &partition;
}
static inline esp_err_t esp_partition_mmap(const esp_partition_t *part, int offset, size_t size, int mode,
                                           const void **data, esp_partition_mmap_handle_t *mapping)
{
    (void)part; (void)offset; (void)size; (void)mode;
    *data = "xiaole_";
    *mapping = 1;
    return ESP_OK;
}
static inline void esp_partition_munmap(int mapping) { assert(mapping == 1); }
typedef struct { int16_t *pinyin_idx, *phrase_dict; int syll_num; } esp_tts_voice_t;
typedef int *esp_tts_handle_t;
extern esp_tts_voice_t esp_tts_voice_template;
static inline esp_tts_voice_t *esp_tts_voice_set_init(esp_tts_voice_t *voice, void *data)
{
    (void)data;
    static int16_t dictionary[2];
    *voice = (esp_tts_voice_t){dictionary, dictionary + 2, 1};
    return voice;
}
static inline esp_tts_handle_t esp_tts_create(esp_tts_voice_t *voice)
{
    (void)voice;
    static int offset;
    return &offset;
}
static inline int esp_tts_parse_chinese(esp_tts_handle_t engine, const char *text)
{
    *engine = 0;
    return *text != '\0';
}
static inline const int16_t *esp_tts_stream_play(esp_tts_handle_t engine, int *count, int speed)
{
    static const int16_t pcm = 7;
    (void)speed;
    *count = (*engine)++ == 0 ? 1 : 0;
    return &pcm;
}
static inline void esp_tts_stream_reset(esp_tts_handle_t engine) { *engine = 0; }
static inline void esp_tts_destroy(esp_tts_handle_t engine) { assert(engine); }
static inline void esp_tts_voice_set_free(esp_tts_voice_t *voice) { assert(voice); }
'''
with tempfile.TemporaryDirectory(prefix="rover-local-tts-") as tmp:
    work = Path(tmp)
    (work / "local_sdk.h").write_text(sdk)
    for name in ("esp_err.h", "esp_heap_caps.h", "esp_log.h", "esp_partition.h", "esp_timer.h",
                 "esp_tts_voice_template.h", "freertos/FreeRTOS.h", "freertos/task.h"):
        header = work / name
        header.parent.mkdir(exist_ok=True)
        header.write_text('#include "local_sdk.h"\n')
    (work / "local_wait.inc").write_text(cloud[cloud.index("static void report_local_playback("):
                                               cloud.rindex("static bool speak_local(")])
    binary = work / "local_tts"
    subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    *shlex.split(os.environ.get("CFLAGS", "")), "-I", work, "-I", repo / "tests", "-I", repo / "main",
                    repo / "tests/local_tts.c", repo / "main/tts_text.c", "-o", binary], check=True)
    subprocess.run([binary], check=True)
