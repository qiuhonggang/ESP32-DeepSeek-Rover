#include "fault_log.h"
#include "reset_reason.h"
#include "crash_trace.h"
#include "network_config.h"
#include "nvs.h"
#include "cJSON.h"
#include <stdio.h>
#include <string.h>

enum { FAULT_LIMIT = 3, RESERVE_ENTRIES = 252 };
static const char ns[] = "rover_diag", key[] = "faults_v1";
static struct {
    uint32_t count;
    rover_fault_t recent[FAULT_LIMIT];
} logbook;
static const char *storage;

static bool read_log(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open_from_partition(ROVER_SETTINGS_PARTITION, ns, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return true;
    if (err != ESP_OK) return false;
    size_t size = sizeof(logbook);
    err = nvs_get_blob(h, key, &logbook, &size);
    nvs_close(h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return true;
    if (err != ESP_OK || size != sizeof(logbook) || logbook.count > FAULT_LIMIT) return false;
    for (unsigned i = 0; i < logbook.count; ++i) {
        const rover_fault_t *f = &logbook.recent[i];
        if (!abnormal_reset(f->reason) || f->phase[sizeof(f->phase)-1] ||
            f->version[sizeof(f->version)-1]) return false;
    }
    return true;
}

// Called once after NVS init and before Wi-Fi, audio, or the HTTP server.
// A read failure never overwrites the previous blob. No flash work on panic.
void fault_log_start(const rover_fault_t *event, bool writable)
{
    memset(&logbook, 0, sizeof(logbook));
    bool loaded = read_log();
    if (!loaded) memset(&logbook, 0, sizeof(logbook));
    storage = loaded ? "ok" : "unavailable";
    if (!event || !abnormal_reset(event->reason)) return;
    memmove(&logbook.recent[1], logbook.recent, (FAULT_LIMIT - 1) * sizeof(*event));
    logbook.recent[0] = *event;
    if (logbook.count < FAULT_LIMIT) ++logbook.count;
    storage = "volatile";
    nvs_stats_t stats;
    if (!loaded || !writable || nvs_get_stats(ROVER_SETTINGS_PARTITION, &stats) != ESP_OK ||
        stats.available_entries < RESERVE_ENTRIES + sizeof(logbook) / 32 + 5) return;
    nvs_handle_t h;
    if (nvs_open_from_partition(ROVER_SETTINGS_PARTITION, ns, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_blob(h, key, &logbook, sizeof(logbook)) == ESP_OK && nvs_commit(h) == ESP_OK)
        storage = "ok";
    nvs_close(h);
}

void fault_log_report(cJSON *json)
{
    static const char *const audio[] = {
        [TRACE_SILENT] = "idle", [TRACE_WAKE] = "wake", [TRACE_RECORD] = "record",
        [TRACE_CUE] = "wake_cue", [TRACE_FOLLOWUP] = "followup", [TRACE_PLAY] = "playback"
    };
    cJSON_AddStringToObject(json, "fault_storage", storage);
    cJSON *events = cJSON_AddArrayToObject(json, "faults");
    if (!events) return;
    for (unsigned i = 0; i < logbook.count; ++i) {
        const rover_fault_t *f = &logbook.recent[i];
        cJSON *item = cJSON_CreateObject();
        if (!item || !cJSON_AddItemToArray(events, item)) { cJSON_Delete(item); break; }
        cJSON_AddStringToObject(item, "reason", reset_name(f->reason));
        // A reset may have invalidated RTC memory. Don't invent a phase or PC.
        if (!f->stage) continue;
        cJSON_AddNumberToObject(item, "stage", f->stage);
        cJSON_AddNumberToObject(item, "last_ms", f->ms);
        cJSON_AddStringToObject(item, "phase", f->phase);
        cJSON_AddStringToObject(item, "version", f->version);
        char elf[17];
        for (int j = 0; j < 8; ++j) snprintf(elf + 2*j, 3, "%02x", f->elf[j]);
        cJSON_AddStringToObject(item, "elf", elf);
        if (f->audio < sizeof(audio)/sizeof(*audio))
            cJSON_AddStringToObject(item, "audio", audio[f->audio]);
        if (!f->pc[0] && !f->pc[1]) continue;
        cJSON_AddNumberToObject(item, "core", f->core);
        cJSON_AddNumberToObject(item, "cause", f->cause);
        char stack[12 * 9];
        int n = snprintf(stack, sizeof(stack), "%08lx %08lx %08lx %08lx",
                         (unsigned long)f->pc[0], (unsigned long)f->ret[0],
                         (unsigned long)f->pc[1], (unsigned long)f->ret[1]);
        for (unsigned j = 0; j < 8 && f->callers[j] && n > 0 && (size_t)n + 9 < sizeof(stack); ++j)
            n += snprintf(stack + n, sizeof(stack) - n, " %08lx", (unsigned long)f->callers[j]);
        cJSON_AddStringToObject(item, "addresses", stack);
    }
}
