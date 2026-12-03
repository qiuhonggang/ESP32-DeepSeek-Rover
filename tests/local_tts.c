#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include "../main/local_tts.c"

static void (*pending_worker)(void *);
static local_tts_t *pending_stream;
static int64_t now;
static uint32_t turn;
static unsigned playbacks, clips;
static bool fail_task, interrupt, long_reply;
static atomic_int tts_first_ms;

esp_tts_voice_t esp_tts_voice_template;

static void run_worker(void)
{
    void (*worker)(void *) = pending_worker;
    local_tts_t *stream = pending_stream;
    assert(worker && stream);
    pending_worker = NULL;
    pending_stream = NULL;
    worker(stream);
}

int xTaskCreate(void (*worker)(void *), const char *name, unsigned stack, void *data,
                unsigned priority, void *task)
{
    assert(!pending_worker && !strcmp(name, "local_tts") && stack >= 6144 && priority && !task);
    if (fail_task) return 0;
    pending_worker = worker;
    pending_stream = data;
    return pdPASS;
}

int64_t esp_timer_get_time(void) { return now; }
void vTaskDelete(void *task) { assert(!task); }
void vTaskDelay(unsigned ticks)
{
    now += ticks * 1000;
    if (interrupt) turn = 0;
    if (long_reply && !(now % 5000000)) {
        atomic_fetch_add(&pending_stream->progress, 1);
        if (now == 25000000) run_worker();
    }
}

bool audio_turn_is_current(uint32_t id) { return id && turn == id; }
bool audio_begin_local_play(uint32_t id, const atomic_bool *cancelled)
{
    assert(audio_turn_is_current(id) && !atomic_load(cancelled));
    ++playbacks;
    return true;
}
bool audio_push_local_play(uint32_t id, const void *pcm, size_t bytes, const atomic_bool *cancelled)
{
    assert(audio_turn_is_current(id) && pcm && bytes == sizeof(int16_t) && !atomic_load(cancelled));
    ++clips;
    return true;
}

static bool finish_playback(uint32_t id) { return audio_turn_is_current(id); }
static void status(const char *phase, int code, const char *text, const char *reply)
{
    assert(!strcmp(phase, "speaking") && !code && !text && !reply);
}
#include "local_wait.inc"

int main(void)
{
    local_tts_t *stream;
    turn = 1;
    fail_task = true;
    assert(local_tts_start(&stream, turn, 8) == ESP_ERR_NO_MEM && !stream && !pending_worker);
    fail_task = false;
    assert(local_tts_start(&stream, turn, 8) == ESP_OK);
    char text[] = "test.";
    assert(local_tts_publish(stream, text, 3, false));
    assert(!local_tts_publish(stream, text, 2, false));
    assert(!local_tts_publish(stream, text, 9, false));
    const char *error = "tts_error";
    assert(!drain_local_tts(stream, text, 5, true, &error));
    assert(!strcmp(error, "tts_timeout") && now == 12000000);
    assert(atomic_load(&pending_stream->cancelled) && atomic_load(&pending_stream->refs) == 1);
    memset(text, 'x', 5);
    assert(!memcmp(pending_stream->text, "test.", 5));
    assert(local_tts_start(&stream, 2, 8) == ESP_ERR_INVALID_STATE && !stream);
    run_worker();
    assert(!playbacks && !clips);

    turn = 2;
    assert(local_tts_start(&stream, turn, 5) == ESP_OK);
    now = 0;
    long_reply = true;
    assert(drain_local_tts(stream, "test.", 5, true, &error));
    assert(now == 25000000 && playbacks == 1 && clips == 1);
    long_reply = false;

    turn = 3;
    assert(local_tts_start(&stream, turn, 5) == ESP_OK);
    interrupt = true;
    error = "tts_error";
    assert(!drain_local_tts(stream, "test.", 5, true, &error));
    assert(now == 25010000 && !strcmp(error, "tts_error") && atomic_load(&pending_stream->cancelled));
    run_worker();
    assert(playbacks == 1 && clips == 1);
    puts("PASS local TTS timeout, owned text, late cleanup, healthy long playback and early interruption");
}
