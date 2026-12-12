"""Exercise production SSE parsing and NVS history code without a board or service."""

import os
from pathlib import Path
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
cloud = (root / "main/cloud.c").read_text()
reason = cloud[cloud.index("static const char *flash_finish_failure("):cloud.index("static bool chat(")]
parser = reason + cloud[cloud.index("static bool flash_stream_event("):cloud.index("static bool stream_chat(")]
sdk = r"""
#pragma once
#include "control_sdk.h"
#include <stdlib.h>
#undef ESP_LOGE
#define ESP_LOGE(...) ((void)0)
typedef bool StaticSemaphore_t;
#define xSemaphoreCreateMutexStatic(storage) (storage)
#define heap_caps_malloc_prefer(bytes, ...) malloc(bytes)
#define heap_caps_malloc(bytes, ...) malloc(bytes)
#define heap_caps_calloc(count, bytes, ...) calloc(count, bytes)
#define heap_caps_calloc_prefer(count, bytes, ...) calloc(count, bytes)
"""
checks = r"""
#include "harness.c"
#include <assert.h>
static void record_usage(const cJSON *body) { (void)body; }
static void memory_error(const char *stage) { (void)stage; assert(false); }
PARSER

robot_config_t robot_config = {.history = true};
static unsigned char image[32768];
static size_t image_size;
static bool fail_write;
int xSemaphoreTake(SemaphoreHandle_t lock, unsigned ticks) { (void)ticks; assert(!*lock); *lock = true; return 1; }
void xSemaphoreGive(SemaphoreHandle_t lock) { assert(*lock); *lock = false; }
esp_err_t rover_store_open(rover_data_t space, nvs_open_mode_t mode, nvs_handle_t *h)
{ (void)mode; assert(space == STORE_DIALOG); *h = 1; return ESP_OK; }
esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *data, size_t bytes)
{
    assert(h == 1 && !strcmp(key,"dialog") && bytes <= sizeof(image));
    if (fail_write) return ESP_FAIL;
    memcpy(image, data, bytes); image_size = bytes; return ESP_OK;
}
esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *data, size_t *bytes)
{
    assert(h == 1 && !strcmp(key, "dialog"));
    if (!image_size) return ESP_ERR_NVS_NOT_FOUND;
    if (data) { assert(*bytes >= image_size); memcpy(data, image, image_size); }
    *bytes = image_size; return ESP_OK;
}
esp_err_t nvs_commit(nvs_handle_t h) { assert(h == 1); return ESP_OK; }
void nvs_close(nvs_handle_t h) { assert(h == 1); }
void nav_prompt_context(char *out, size_t size) { snprintf(out, size, "map"); }
const char *direction_name(direction_t d) { (void)d; return "center"; }

static void boot(void) { free(memory); memory = NULL; harness_start(); assert(memory); }

static void test_sse_lines(void)
{
    const char *failure = "flash_error";
    flash_line_t line = {0};
    assert(flash_line_append(&line, ':', &failure));
    for (size_t i = 1; i < FLASH_MAX_LINE_BYTES * 2; ++i) assert(flash_line_append(&line, 'x', &failure));
    assert(!flash_line_end(&line) && !line.large);

    const char *prefix = "data:";
    const char *body = "{\"choices\":[{\"delta\":{\"content\":\"好\"}}]}";
    const size_t boundaries[] = {2047, 2048, FLASH_MAX_LINE_BYTES - 1};
    for (size_t i = 0; i < sizeof(boundaries) / sizeof(boundaries[0]); ++i) {
        for (const char *p = prefix; *p; ++p) assert(flash_line_append(&line, *p, &failure));
        for (size_t j = strlen(prefix) + strlen(body); j < boundaries[i]; ++j)
            assert(flash_line_append(&line, ' ', &failure));
        for (const char *p = body; *p; ++p) assert(flash_line_append(&line, *p, &failure));
        char *event = flash_line_end(&line);
        assert(strlen(event) == boundaries[i]);
        char reply[64] = {0}; size_t used = 0; bool done = false, stopped = false;
        assert(flash_stream_event(event, reply, sizeof(reply), &used, &done, &stopped, &failure));
        assert(!strcmp(reply, "好") && !done);
    }
    for (const char *p = prefix; *p; ++p) assert(flash_line_append(&line, *p, &failure));
    while (line.used < FLASH_MAX_LINE_BYTES - 1) assert(flash_line_append(&line, ' ', &failure));
    assert(!flash_line_append(&line, ' ', &failure) && !strcmp(failure, "sse_line_too_long"));
    free(line.large);
}

static void check_prompts(void)
{
    hardware_context_t hw = {0};
    char *request = harness_request("月亮为什么跟着我？", false, true, true, &hw);
    assert(request && strstr(request, "四岁") && strstr(request, CHAT_PROMPT) && !strstr(request, STORY_PROMPT));
    assert(!strstr(request, "25字") && !strstr(request, "max_tokens"));
    cJSON_free(request);
    request = harness_request("小智，讲个小车在前面往左转的故事", false, true, true, &hw);
    assert(request && strstr(request, "讲完一件小事") && strstr(request, "半分钟") && !strstr(request, CHAT_PROMPT));
    assert(!strstr(request, "25字") && !strstr(request, "max_tokens") && !strstr(request, "speech_direction"));
    cJSON_free(request);
    request = harness_request("讲个故事，别讲太长，讲短一点", false, true, true, NULL);
    assert(request && strstr(request, STORY_PROMPT) && strstr(request, "想听短一点") && !strstr(request, "想多听一点"));
    cJSON_free(request);
    request = harness_request("详细讲讲，雨是从哪儿来的？", false, true, true, NULL);
    assert(request && strstr(request, CHAT_PROMPT) && strstr(request, "想多听一点"));
    cJSON_free(request);
    request = harness_request("往前走", true, false, false, NULL);
    assert(request && strstr(request, "move_forward") && !strstr(request, CHAT_PROMPT) && !strstr(request, STORY_PROMPT));
    cJSON_free(request);
    assert(harness_add_turn("讲个故事", "小熊找到了月亮。"));
    assert(harness_add_turn("后来呢", "月亮躲进了云里。"));
    request = harness_request("接着讲", false, true, true, &hw);
    assert(request && strstr(request, STORY_PROMPT) && strstr(request, "躲进了云里"));
    cJSON_free(request);
    request = harness_request("不要讲故事了", false, true, true, NULL);
    assert(request && strstr(request, CHAT_PROMPT) && !strstr(request, STORY_PROMPT));
    cJSON_free(request);
    request = harness_request("你前面有多远", false, true, true, &hw);
    assert(request && strstr(request, CHAT_PROMPT) && strstr(request, "speech_direction"));
    cJSON_free(request);
    robot_config.history = false;
    request = harness_request("后来呢", false, true, true, NULL);
    assert(request && !strstr(request, STORY_PROMPT) && !strstr(request, "躲进了云里"));
    cJSON_free(request);
    puts("PASS four-year-old conversation, story and follow-ups, short/detail preferences, switch back to hardware, history off");
}

int main(void)
{
    test_sse_lines();
    char reply[ROVER_REPLY_BYTES] = {0}; size_t used = 0; bool done = false, stopped = false;
    const char *error = "flash_error";
    for (int i = 0; i < 120; ++i)
        assert(flash_stream_event("data: {\"choices\":[{\"delta\":{\"content\":\"字\"}}]}", reply,
                                  sizeof(reply), &used, &done, &stopped, &error));
    assert(flash_stream_event("data: {\"choices\":[{\"finish_reason\":\"stop\"}]}", reply,
                              sizeof(reply), &used, &done, &stopped, &error));
    assert(flash_stream_event("data: [DONE]", reply, sizeof(reply), &used, &done, &stopped, &error));
    assert(done && stopped && used == 360);
    assert(!flash_stream_event("data: {\"choices\":[{\"delta\":{\"content\":\"余\"}}]}", reply,
                               used + 2, &used, &done, &stopped, &error));
    assert(!strcmp(error, "reply_too_long") && strlen(reply) == 360);
    assert(!flash_stream_event("data: {\"choices\":[{\"finish_reason\":\"length\"}]}", reply,
                               sizeof(reply), &used, &done, &stopped, &error));
    assert(!strcmp(error, "reply_incomplete") && !stopped);
    assert(!flash_stream_event("data: {\"choices\":[{\"finish_reason\":\"content_filter\"}]}", reply,
                               sizeof(reply), &used, &done, &stopped, &error));
    assert(!strcmp(error, "reply_filtered") && !stopped);
    assert(!flash_stream_event("data: {\"choices\":[{\"finish_reason\":\"aborted\"}]}", reply,
                               sizeof(reply), &used, &done, &stopped, &error));
    assert(!strcmp(error, "flash_generation_stopped") && !stopped);

    dialog_v1_t old = {.version=1,.first=11,.count=2,.note="hello"};
    strcpy(old.rows[11].user,"old1"); strcpy(old.rows[11].reply,"reply1");
    strcpy(old.rows[0].user,"old2"); strcpy(old.rows[0].reply,"reply2");
    memcpy(image, &old, sizeof(old)); image_size = sizeof(old);
    boot();
    assert(memory->count == 2 && !strcmp(memory->rows[0].user,"old1") && !strcmp(memory->rows[1].user,"old2"));
    assert(harness_add_turn("third", reply) && image_size < 500);
    boot();
    assert(memory->count == 3 && !strcmp(memory->rows[2].reply, reply) && !strcmp(memory->note,"hello"));
    char *request = harness_request("再详细讲", false, true, true, NULL);
    assert(request && strstr(request,reply) && !strstr(request,"\"max_tokens\"")); cJSON_free(request);
    for (int i = 0; i < MAX_TURNS; ++i) {
        char name[12]; snprintf(name,sizeof(name),"q%d",i); assert(harness_add_turn(name, reply));
    }
    assert(memory->count == MAX_TURNS);
    fail_write = true;
    assert(!harness_add_turn("lost", "lost") && !harness_remember("lost") && !harness_clear(true));
    assert(!strcmp(memory->rows[memory->first].user,"q0") && !strcmp(memory->note,"hello"));
    fail_write = false;
    boot();
    assert(!strcmp(memory->rows[0].user,"q0") && memory->count == MAX_TURNS);
    assert(harness_clear(false)); boot(); assert(memory->count == 0 && !strcmp(memory->note,"hello"));
    assert(harness_clear(true)); boot(); assert(memory->count == 0 && !memory->note[0]);
    check_prompts();
    free(memory);
    puts("PASS complete long SSE, explicit overflow/length errors, v1/v2 history, rollover and failed writes");
}
"""
with tempfile.TemporaryDirectory(prefix="rover-voice-") as temporary:
    work = Path(temporary)
    (work / "voice_sdk.h").write_text(sdk)
    for name in ("esp_log.h", "esp_heap_caps.h", "freertos/FreeRTOS.h", "freertos/semphr.h", "nvs.h"):
        header = work / name
        header.parent.mkdir(exist_ok=True)
        header.write_text('#include "voice_sdk.h"\n')
    cjson = root / "managed_components/espressif__cjson/cJSON"
    binary = work / "voices"
    subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-std=c11", "-D_POSIX_C_SOURCE=200809L",
                    "-Wall", "-Wextra", "-Werror", *shlex.split(os.getenv("CFLAGS", "")),
                    "-I", work, "-I", root / "tests", "-I", root / "main", "-I", cjson,
                    "-x", "c", "-", cjson / "cJSON.c", root / "main/intent.c", root / "main/wake_words.c",
                    "-o", binary], input=checks.replace("PARSER", parser), text=True, check=True)
    subprocess.run([binary], check=True)
