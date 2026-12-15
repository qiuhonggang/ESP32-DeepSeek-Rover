#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

#define ROVER_CRASH_TRACE 1
#define CONFIG_SPIRAM_SPEED 40
#define RTC_NOINIT_ATTR
#define IRAM_ATTR
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define taskENTER_CRITICAL(p) ((void)(p))
#define taskEXIT_CRITICAL(p) ((void)(p))
typedef enum { ESP_RST_POWERON, ESP_RST_EXT, ESP_RST_SW, ESP_RST_PANIC, ESP_RST_INT_WDT, ESP_RST_TASK_WDT,
               ESP_RST_WDT, ESP_RST_BROWNOUT, ESP_RST_PWR_GLITCH, ESP_RST_CPU_LOCKUP } esp_reset_reason_t;
typedef struct { char version[32]; uint8_t app_elf_sha256[32]; } esp_app_desc_t;
typedef struct { uint32_t pc, a0, a1, exccause, excvaddr; } XtExcFrame;
typedef struct { XtExcFrame *frame; unsigned core, exception, pseudo_excause; } panic_info_t;
typedef struct { uint32_t pc, sp, next_pc; } esp_backtrace_frame_t;
static XtExcFrame *g_exc_frames[2];
static esp_reset_reason_t reason;
static int64_t now;
static int64_t esp_timer_get_time(void) { return now; }
static esp_reset_reason_t esp_reset_reason(void) { return reason; }
static const esp_app_desc_t app = {.version="1.2.8", .app_elf_sha256={0xab, 0x01}};
static const esp_app_desc_t *esp_app_get_description(void) { return &app; }
static bool esp_stack_ptr_in_dram(unsigned sp) { return sp != 0; }
static bool esp_backtrace_get_next_frame(esp_backtrace_frame_t *f)
{ f->pc = f->next_pc; f->sp += 16; return true; }
static int esp_wifi_get_max_tx_power(int8_t *power) { *power = 80; return 0; }
void __real_esp_panic_handler(panic_info_t *info) { (void)info; }

typedef int nvs_handle_t, esp_err_t;
typedef struct { unsigned available_entries; } nvs_stats_t;
enum { ESP_OK, ESP_ERR_NVS_NOT_FOUND, NVS_READONLY, NVS_READWRITE };
static bool writable = true, get_error, commit_error;
static unsigned available = 1000, commits, writes, opens;
static uint8_t flash[1024], staging[1024];
static size_t stored, staged;
bool network_config_trusted(void) { return writable; }
static esp_err_t nvs_open_from_partition(const char *p, const char *name, int mode, int *h)
{
    assert(!strcmp(p,"rover_cfg") && !strcmp(name,"rover_diag"));
    if (!stored && mode == NVS_READONLY) return ESP_ERR_NVS_NOT_FOUND;
    *h = mode; ++opens; return ESP_OK;
}
static void nvs_close(int h) { (void)h; assert(opens); --opens; }
static esp_err_t nvs_get_stats(const char *p, nvs_stats_t *s)
{ (void)p; s->available_entries = available; return ESP_OK; }
static esp_err_t nvs_get_blob(int h, const char *k, void *out, size_t *n)
{
    assert(h == NVS_READONLY && !strcmp(k, "faults_v1"));
    if (get_error || stored > *n) return -1;
    memcpy(out, flash, stored); *n = stored; return ESP_OK;
}
static esp_err_t nvs_set_blob(int h, const char *k, const void *in, size_t n)
{
    assert(h == NVS_READWRITE && !strcmp(k, "faults_v1") && n <= sizeof(staging));
    ++writes; staged = n; memcpy(staging, in, n); return ESP_OK;
}
static esp_err_t nvs_commit(int h)
{
    assert(h == NVS_READWRITE);
    if (commit_error) return -1;
    ++commits; stored = staged; memcpy(flash, staging, stored); return ESP_OK;
}
#include "crash.inc"
#include "../main/fault_log.c"
static void boot(esp_reset_reason_t r)
{
    now = 0;
    reason = r;
    trace_boot();
    trace_storage_ready();
    assert(!opens);
}
static void check_report(const char *state, int n, const char *newest)
{
    cJSON *root = cJSON_CreateObject();
    trace_report(root);
    cJSON *events = cJSON_GetObjectItem(root, "faults");
    assert(cJSON_GetArraySize(events) == n);
    assert(!strcmp(cJSON_GetObjectItem(root,"fault_storage")->valuestring, state));
    if (n) assert(!strcmp(cJSON_GetObjectItem(cJSON_GetArrayItem(events,0),"reason")->valuestring,newest));
    cJSON_Delete(root);
}
int main(void)
{
    boot(ESP_RST_POWERON);
    check_report("ok", 0, NULL);
    trace_stage(10);
    trace_cloud_phase("listening");
    trace_audio(TRACE_RECORD, 6099000000LL);
    now = 6100000000LL;
    XtExcFrame f = {.pc=0x4200a123,.a0=0x42009900,.a1=0x1234,.exccause=12};
    // The faulting core can arrive before the global frame table is filled.
    g_exc_frames[1] = NULL;
    __wrap_esp_panic_handler(&(panic_info_t){.frame=&f,.core=1});
    assert(!writes && history.sequence == 1);
    boot(ESP_RST_PANIC);
    check_report("ok", 1, "panic");
    rover_fault_t saved = logbook.recent[0];
    assert(commits == 1 && saved.pc[1] == f.pc && saved.callers[7] == f.a0 && saved.ms == 6100000);
    assert(saved.core == 1 && saved.audio == TRACE_RECORD && !strcmp(saved.phase,"listening"));
    assert(saved.elf[0] == 0xab && !strcmp(saved.version, "1.2.8"));
    puts("PASS panic saves on next boot only, 64-bit timer, firmware identity and stack");
    trace_stage(10);
    trace_audio(TRACE_CUE, 3210000);
    boot(ESP_RST_BROWNOUT);
    check_report("ok", 2, "brownout");
    assert(trace_recovery_mode() && !logbook.recent[0].pc[1] && logbook.recent[0].audio == TRACE_CUE);
    boot(ESP_RST_WDT);
    check_report("volatile", 3, "watchdog");
    assert(commits == 2 && !logbook.recent[0].pc[1]);
    boot(ESP_RST_POWERON);
    check_report("ok", 2, "brownout");
    assert(!trace_recovery_mode() && !history.sequence && !memcmp(&logbook.recent[1],&saved,sizeof(saved)));
    puts("PASS no stale panic on brownout or watchdog, bounded writes, cold boot keeps evidence only");
    boot(ESP_RST_SW);
    assert(commits == 2);
    memset((void *)&history, 0, sizeof(history));
    boot(ESP_RST_PWR_GLITCH);
    assert(!logbook.recent[0].stage);
    boot(ESP_RST_SW);
    boot(ESP_RST_INT_WDT);
    check_report("ok", 3, "interrupt_wdt");
    assert(commits == 4 && logbook.recent[2].reason == ESP_RST_BROWNOUT);
    puts("PASS no fabricated context on lost RTC, newest three retained in order");
    boot(ESP_RST_POWERON);
    writable = false; boot(ESP_RST_PANIC); check_report("volatile", 3, "panic"); writable = true;
    boot(ESP_RST_POWERON);
    available = 32; boot(ESP_RST_TASK_WDT); check_report("volatile",3,"task_wdt"); available = 1000;
    boot(ESP_RST_POWERON);
    get_error = true; boot(ESP_RST_SW); check_report("unavailable",0,NULL);
    boot(ESP_RST_CPU_LOCKUP); check_report("volatile",1,"cpu_lockup"); get_error = false;
    assert(writes == 4);
    boot(ESP_RST_POWERON);
    commit_error = true; boot(ESP_RST_PANIC); check_report("volatile",3,"panic");
    boot(ESP_RST_POWERON); check_report("ok",3,"interrupt_wdt");
    --stored; boot(ESP_RST_SW); check_report("unavailable",0,NULL);
    assert(commits == 4 && writes == 5);
    puts("PASS read-only, low space, read/commit failures and short log preserve stored records");
}
