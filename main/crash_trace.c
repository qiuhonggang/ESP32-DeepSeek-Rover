// The panic path only updates RTC memory. A later boot can copy the last
// fault to NVS once storage is available, before starting audio and Wi-Fi.
#include "crash_trace.h"
#include "boot_guard.h"
#include "fault_log.h"
#include "network_config.h"
#include "reset_reason.h"
#include "esp_app_desc.h"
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

enum { RECORDS = 4, CALLERS = 8, MAGIC = 0x52563138 };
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
    uint32_t failures, at_boot, stage, ms, audio;
    char phase[32], version[32];
    uint8_t elf[8];
} history;
static bool recovery;
static rover_fault_t previous;
static bool persist;
volatile uint32_t trace_echo_edges;

// Pass only the fixed firmware phase label, never speech or response content.
void trace_cloud_phase(const char *phase)
{
    unsigned i = 0;
    while (i + 1 < sizeof(history.phase) && phase[i]) {
        history.phase[i] = phase[i];
        ++i;
    }
    history.phase[i] = 0;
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
        p->stage = history.stage;
        p->edges = trace_echo_edges;
        p->ms = esp_timer_get_time() / 1000u;
        for (unsigned i = 0; i < sizeof(p->phase); ++i) p->phase[i] = history.phase[i];
        p->core = info->core;
        p->kind = info->exception;
        p->pseudo = info->pseudo_excause;
        p->cause = f->exccause;
        p->vaddr = f->excvaddr;
        for (unsigned i = 0; i < 2; ++i) {
            const XtExcFrame *other = i == (unsigned)info->core ? f : g_exc_frames[i];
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

// Single writer (RX task). Keep a recent checkpoint for watchdogs or
// brownouts which bypass the panic handler. No allocation, NVS or lock here.
void trace_audio(trace_audio_t audio, int64_t now_us)
{
    static int64_t next;
    if (audio == history.audio && now_us < next) return;
    history.ms = now_us / 1000;
    history.audio = audio;
    next = now_us + 500000;
}

void trace_boot(void)
{
    esp_reset_reason_t reason = esp_reset_reason();
    bool abnormal = abnormal_reset(reason);
    bool retained = reason != ESP_RST_POWERON && history.magic == MAGIC;
    if (!retained) {
        memset((void *)&history, 0, sizeof(history));
        history.magic = MAGIC;
    }
    // Once in recovery mode, avoid writing on every reset in a boot loop.
    persist = history.failures < BOOT_FAILURE_LIMIT;
    previous = (rover_fault_t){.reason = reason};
    if (abnormal && retained) {
        previous.stage = history.stage;
        previous.ms = history.ms;
        previous.audio = history.audio;
        memcpy(previous.version, (const void *)history.version, sizeof(previous.version)-1);
        memcpy(previous.elf, (const void *)history.elf, sizeof(previous.elf));
        memcpy(previous.phase, (const void *)history.phase, sizeof(previous.phase)-1);
        // Never attach an older panic to a later brownout or watchdog.
        const volatile fault_t *p = &history.ring[(history.sequence - 1u) % RECORDS];
        if (history.sequence != history.at_boot && p->sequence == history.sequence &&
            reason != ESP_RST_BROWNOUT && reason != ESP_RST_PWR_GLITCH) {
            previous.ms = p->ms;
            previous.core = p->core;
            previous.cause = p->cause;
            memcpy(previous.pc, (const void *)p->pc, sizeof(previous.pc));
            memcpy(previous.ret, (const void *)p->ret, sizeof(previous.ret));
            memcpy(previous.callers, (const void *)p->callers, sizeof(previous.callers));
        }
    }
    history.at_boot = history.sequence;
    history.failures = boot_failure_count(history.failures, abnormal);
    recovery = history.failures >= BOOT_FAILURE_LIMIT;
    history.stage = 1;
    history.ms = 0;
    history.audio = TRACE_SILENT;
    const esp_app_desc_t *app = esp_app_get_description();
    memcpy((void *)history.version, app->version, sizeof(history.version));
    memcpy((void *)history.elf, app->app_elf_sha256, sizeof(history.elf));
    trace_cloud_phase("boot");
}

void trace_storage_ready(void)
{
    fault_log_start(&previous, persist && network_config_trusted());
}

bool trace_recovery_mode(void)
{
    return recovery;
}

void trace_stable_boot(int64_t uptime_us)
{
    if (boot_streak_expired(history.failures, uptime_us)) history.failures = 0;
}

void trace_stage(unsigned n)
{
    history.stage = n;
    // From stage 9 onwards only the audio task updates its own timestamp.
    if (n < 9) history.ms = esp_timer_get_time() / 1000;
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
    cJSON_AddNumberToObject(json, "boot_failures", history.failures);
    cJSON_AddStringToObject(json, "firmware", esp_app_get_description()->version);
    fault_log_report(json);
    cJSON_AddStringToObject(json, "trace_reset", reset_name(esp_reset_reason()));
    cJSON_AddNumberToObject(json, "trace_stage", history.stage);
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
