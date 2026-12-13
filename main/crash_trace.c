// Optional ESP32-S3 diagnostic build. Only reset metadata and instruction
// addresses survive a warm reboot. Never write to flash in the panic path.
#include "crash_trace.h"
#include "esp_attr.h"
#include "esp_debug_helpers.h"
#include "esp_memory_utils.h"
#include "esp_private/panic_internal.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "xtensa_context.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "cJSON.h"
#include <string.h>
#include <stdio.h>

enum { RECORDS = 4, CALLERS = 8, MAGIC = 0x52563135 };
typedef struct {
    uint32_t ms, path, bytes, flags;
    int32_t result;
} tts_fault_t;
typedef struct {
    uint32_t sequence, stage, ms, edges, core, kind, pseudo, cause, vaddr;
    uint32_t pc[2], ret[2], epc1, epc4;
    uint32_t callers[CALLERS];
    char phase[32];
} fault_t;
static RTC_NOINIT_ATTR volatile struct {
    uint32_t magic, sequence, failed_checks, total_checks;
    fault_t ring[RECORDS];
    tts_fault_t last_tts;
} history;
static volatile uint32_t stage;
static volatile char cloud_phase[32];
volatile uint32_t trace_echo_edges;

// Pass only the fixed firmware phase label, never speech or response content.
void trace_cloud_phase(const char *phase)
{
    unsigned i = 0;
    while (i + 1 < sizeof(cloud_phase) && phase[i]) {
        cloud_phase[i] = phase[i];
        ++i;
    }
    cloud_phase[i] = 0;
}

static portMUX_TYPE tts_lock = portMUX_INITIALIZER_UNLOCKED;
void trace_tts_failure(unsigned path, unsigned bytes, int result, unsigned flags)
{
    tts_fault_t event = {.ms = esp_timer_get_time() / 1000, .path = path,
                         .bytes = bytes, .result = result, .flags = flags};
    taskENTER_CRITICAL(&tts_lock);
    history.last_tts = event;
    taskEXIT_CRITICAL(&tts_lock);
}

#ifdef ROVER_CRASH_PROBE
// Check an owned buffer larger than the 32 KiB data cache. No raw memory
// is exported. Bound the test so it cannot compete with normal use forever.
static void probe(void *unused)
{
    (void)unused;
    enum { WORDS = 16384 };
    volatile uint32_t *p = heap_caps_malloc(WORDS * sizeof(uint32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p) {
        for (uint32_t pass = 0; pass < 180; ++pass) {
            const uint32_t seed = 0x359df12bu * (pass + 1u);
            for (uint32_t i = 0; i < WORDS; ++i) p[i] = (i * 0x9e3779b9u) ^ seed;
            vTaskDelay(pdMS_TO_TICKS(20));
            bool mismatch = false;
            for (uint32_t i = 0; i < WORDS; ++i) {
                if (p[i] != ((i * 0x9e3779b9u) ^ seed)) mismatch = true;
            }
            if (mismatch) ++history.failed_checks;
            ++history.total_checks;
            vTaskDelay(pdMS_TO_TICKS(480));
        }
        heap_caps_free((void *)p);
    }
    vTaskDelete(NULL);
}

#endif

void __real_esp_panic_handler(panic_info_t *info);
void IRAM_ATTR __wrap_esp_panic_handler(panic_info_t *info)
{
    if (info && info->frame && history.magic == MAGIC) {
        const XtExcFrame *f = info->frame;
        volatile fault_t *p = &history.ring[history.sequence % RECORDS];
        p->sequence = 0;
        p->stage = stage;
        p->edges = trace_echo_edges;
        p->ms = (uint32_t)esp_timer_get_time() / 1000u;
        for (unsigned i = 0; i < sizeof(p->phase); ++i) p->phase[i] = cloud_phase[i];
        p->core = info->core;
        p->kind = info->exception;
        p->pseudo = info->pseudo_excause;
        p->cause = f->exccause;
        p->vaddr = f->excvaddr;
        for (unsigned i = 0; i < 2; ++i) {
            const XtExcFrame *other = g_exc_frames[i];
            p->pc[i] = other ? other->pc : 0;
            p->ret[i] = other ? other->a0 : 0;
        }
        // Walk only the interrupted task's aligned internal RAM frames. Do
        // not touch a PSRAM stack in a panic, or persist stack data/arguments.
        esp_backtrace_frame_t frame = {.pc = f->pc, .sp = f->a1, .next_pc = f->a0};
        for (unsigned i = 0; i < CALLERS; ++i) p->callers[i] = 0;
        for (unsigned i = 0; i < CALLERS && frame.next_pc && esp_stack_ptr_in_dram(frame.sp); ++i) {
            uint32_t old_sp = frame.sp;
            if (!esp_backtrace_get_next_frame(&frame) || frame.sp <= old_sp) break;
            p->callers[i] = frame.pc;
        }
        uint32_t epc;
        __asm__ volatile("rsr.epc1 %0" : "=a"(epc));
        p->epc1 = epc;
        __asm__ volatile("rsr.epc4 %0" : "=a"(epc));
        p->epc4 = epc;
        p->sequence = history.sequence + 1;
        history.sequence = p->sequence;
    }
    __real_esp_panic_handler(info);
}

void trace_boot(void)
{
    if (esp_reset_reason() == ESP_RST_POWERON || history.magic != MAGIC) {
        memset((void *)&history, 0, sizeof(history));
        history.magic = MAGIC;
    }
    stage = 1;
    trace_cloud_phase("boot");
}

void trace_stage(unsigned n)
{
    stage = n;
#ifdef ROVER_CRASH_PROBE
    if (n == 4) xTaskCreatePinnedToCore(probe, "ram_probe", 2048, NULL, 1, NULL, 0);
    // After a crash, allow Wi-Fi time to report the failing subsystem
    // before bringing up the next one. The first boot uses normal timing.
    if ((n == 4 && history.sequence >= 2) || (n == 9 && history.sequence)) {
        vTaskDelay(pdMS_TO_TICKS(12000));
    }
#endif
}

void trace_report(cJSON *json)
{
    cJSON_AddStringToObject(json, "trace_reset", esp_reset_reason() == ESP_RST_INT_WDT ?
                            "interrupt_wdt" : esp_reset_reason() == ESP_RST_PANIC ? "panic" : "other");
    cJSON_AddNumberToObject(json, "trace_stage", stage);
    cJSON_AddNumberToObject(json, "trace_edges", trace_echo_edges);
    cJSON_AddNumberToObject(json, "trace_count", history.sequence);
    cJSON_AddNumberToObject(json, "ram_mhz", CONFIG_SPIRAM_SPEED);
#if CONFIG_SPIRAM_ECC_ENABLE
    cJSON_AddBoolToObject(json, "ram_ecc", true);
#endif
    int8_t tx_power;
    if (esp_wifi_get_max_tx_power(&tx_power) == ESP_OK)
        cJSON_AddNumberToObject(json, "wifi_tx_qdbm", tx_power);
    cJSON_AddNumberToObject(json, "ram_failures", history.failed_checks);
    cJSON_AddNumberToObject(json, "ram_checks", history.total_checks);
    taskENTER_CRITICAL(&tts_lock);
    tts_fault_t last = history.last_tts;
    taskEXIT_CRITICAL(&tts_lock);
    if (last.path) {
        char tts[80];
        snprintf(tts, sizeof(tts), "%u %u %u %d %u", (unsigned)last.ms, (unsigned)last.path,
                 (unsigned)last.bytes, (int)last.result, (unsigned)last.flags);
        cJSON_AddStringToObject(json, "trace_tts", tts);
    }
    cJSON *records = cJSON_AddArrayToObject(json, "trace");
    if (!records) return;
    for (unsigned i = 0; i < RECORDS; ++i) {
        const volatile fault_t *p = &history.ring[i];
        if (!p->sequence) continue;
        char buf[232 + 9 * CALLERS];
        int used = snprintf(buf, sizeof(buf), "%u %u %u %u %u %u %u %u %08x %08x %08x %08x %08x %08x %08x %.31s",
                 (unsigned)p->sequence, (unsigned)p->stage, (unsigned)p->ms, (unsigned)p->edges,
                 (unsigned)p->core, (unsigned)p->kind, (unsigned)p->pseudo, (unsigned)p->cause,
                 (unsigned)p->vaddr, (unsigned)p->pc[0], (unsigned)p->ret[0], (unsigned)p->pc[1],
                 (unsigned)p->ret[1], (unsigned)p->epc1, (unsigned)p->epc4, (const char *)p->phase);
        for (unsigned j = 0; j < CALLERS && p->callers[j] && used > 0 && (size_t)used + 9 < sizeof(buf); ++j)
            used += snprintf(buf + used, sizeof(buf) - used, " %08x", (unsigned)p->callers[j]);
        cJSON *line = cJSON_CreateString(buf);
        if (line && !cJSON_AddItemToArray(records, line)) cJSON_Delete(line);
    }
}
