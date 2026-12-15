// Exercise the registered status handler, cloud projections and real map serializer.
// The imported fixture uses the implicit return permitted for C main.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wreturn-type"
#define main control_suite_main
#include "control.c"
#undef main
#pragma GCC diagnostic pop
#include "harness.h"
#include "gamepad.h"
#include "network_config.h"
#include <limits.h>
#include <stdatomic.h>

typedef struct { const char *query; cJSON *body; bool stamped; } httpd_req_t;
typedef struct { struct { unsigned octet[4]; } ip; } esp_netif_ip_info_t;
typedef struct { char ssid[33]; } wifi_ap_record_t;
#define IPSTR "%u.%u.%u.%u"
#define IP2STR(ip) (ip)->octet[0],(ip)->octet[1],(ip)->octet[2],(ip)->octet[3]
static int station, audio_reads, wheel_reads, wifi_reads;
static bool cloud_mutex;
static SemaphoreHandle_t status_lock = &cloud_mutex;
static const char *phase = "idle", *last_text = "", *short_preview = "", *long_preview, *last_intent = "none";
static const char *last_memory_failure = "";
static bool preview_truncated, last_intent_local, has_hardware;
static unsigned memory_failures;
static int last_http, cloud_worker;
static hardware_context_t last_hardware;
static atomic_int initialized = 1, text_debug_busy, flash_first_ms, flash_complete_ms, tts_first_ms, tts_path;
static atomic_bool tts_retried;
static atomic_int asr_ms, asr_preprocess_ms, asr_audio_bytes, asr_audio_hz, asr_requests, asr_connect_ms;
static atomic_int asr_upload_ms, asr_headers_ms, first_play_ms, tts_ws_ms, http_reused;
static atomic_int endpoint_ms, queue_ms, intent_ms;
static atomic_bool asr_reused;
static uint8_t *reserved_pcm;
static atomic_uint pcm_fallbacks;
static atomic_int prompt_tokens, completion_tokens, cached_tokens, voice_pace;
#define uxTaskGetStackHighWaterMark(task) (task)
const char *voice_pace_name(voice_pace_t pace) { (void)pace; return "normal"; }
cJSON *harness_hardware_json(const hardware_context_t *state) { (void)state; return cJSON_CreateObject(); }
#include "cloud_status.inc"

static bool request_oom;
static bool authorize(httpd_req_t *req) { request_oom = false; return req != NULL; }
static esp_err_t out_of_memory(httpd_req_t *req) { (void)req; return ESP_ERR_NO_MEM; }
static void set_control_time(httpd_req_t *req, char stamp[24]) { (void)stamp; req->stamped = true; }
static esp_err_t send_json(httpd_req_t *req, cJSON *body) { req->body = body; return ESP_OK; }
static bool clock_ready(void) { return true; }
static atomic_bool clock_timed_out;
static bool api_key_invalid, console_mdns_ready = true;
gamepad_timing_t gamepad_timing(void) { return (gamepad_timing_t){0}; }
enum { MALLOC_CAP_INTERNAL = 4 };
#define heap_caps_get_free_size(caps) ((void)(caps), 65536)
#define heap_caps_get_largest_free_block(caps) ((void)(caps), 32768)
static unsigned status_allocations, status_live, status_fail_at;
static void *heap_caps_realloc(void *buffer, size_t bytes, unsigned caps)
{
    assert(caps == (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (++status_allocations == status_fail_at) return NULL;
    if (!buffer) ++status_live;
    void *resized = realloc(buffer, bytes);
    assert(resized);
    return resized;
}
static void heap_caps_free(void *buffer)
{
    if (buffer) {
        assert(status_live == 1);
        --status_live;
        free(buffer);
    }
}
static esp_err_t httpd_resp_set_type(httpd_req_t *req, const char *value)
{ (void)req; assert(!strcmp(value, "application/json; charset=utf-8")); return ESP_OK; }
static esp_err_t httpd_resp_set_hdr(httpd_req_t *req, const char *field, const char *value)
{ (void)req; assert(!strcmp(field, "Cache-Control") && !strcmp(value, "no-store")); return ESP_OK; }
static esp_err_t httpd_resp_send(httpd_req_t *req, const char *body, size_t bytes)
{
    assert(strlen(body) == bytes);
    req->body = cJSON_ParseWithOpts(body, NULL, true);
    return req->body ? ESP_OK : ESP_FAIL;
}
#include "resources_status.inc"
static void esp_netif_get_ip_info(int netif, esp_netif_ip_info_t *ip) {
    (void)netif; *ip = (esp_netif_ip_info_t){.ip.octet = {192, 168, 1, 9}};
}
static int esp_wifi_sta_get_ap_info(wifi_ap_record_t *ap) { ++wifi_reads; strcpy(ap->ssid, "test"); return ESP_OK; }
audio_status_t audio_status(bool full) {
    ++audio_reads;
    return (audio_status_t){.speech_rms=full, .command_queue_overruns=7, .boot_reason="brownout",
        .rx_age_ms=13, .tx_age_ms=17, .soft_followups=2,
        .voice_stop={.result="local",.at_ms=14000,.peak_rms=690,.gate_rms=664,.candidate=5,.score=90}};
}
void motion_read_wheel_pwm(int pwm[4]) { ++wheel_reads; memset(pwm, 0, 4 * sizeof(*pwm)); }
const char *gamepad_status(void) { return "waiting"; }
const char *gamepad_drive_status(void) { return "ready"; }
const char *action_name(action_t action) { (void)action; return "stop"; }
const char *playback_result_name(playback_result_t r) { (void)r; return "complete"; }
int audio_volume(void) { return 28; }
const wake_option_t *audio_selected_wake(void) { static const wake_option_t wake = {.phrase = "你好"}; return &wake; }
static int httpd_req_get_url_query_str(httpd_req_t *req, char *out, size_t size) {
    if (!req->query || strlen(req->query) >= size) return ESP_FAIL;
    strcpy(out, req->query); return ESP_OK;
}
static int httpd_query_key_value(const char *query, const char *key, char *out, size_t size) {
    while (query && *query) {
        size_t n = strcspn(query, "&"), k = strlen(key);
        if (n > k && !strncmp(query, key, k) && query[k] == '=') {
            size_t bytes = n - k - 1;
            if (bytes >= size) return ESP_FAIL;
            memcpy(out, query+k+1, bytes); out[bytes] = 0; return ESP_OK;
        }
        query = query[n] ? query+n+1 : NULL;
    }
    return ESP_FAIL;
}
#include "status_handler.inc"

static cJSON *snapshot(const char *query, int audio, int wheels, int ssid)
{
    httpd_req_t req = {.query=query};
    audio_reads = wheel_reads = wifi_reads = 0;
    assert(get_status(&req) == ESP_OK && req.stamped && req.body);
    assert(audio_reads == audio && wheel_reads == wheels && wifi_reads == ssid);
    return req.body;
}
#define has(o, k) cJSON_HasObjectItem(o, k)
#define item(o, k) cJSON_GetObjectItemCaseSensitive(o, k)
static bool print_fixtures;

static void wire_size(const char *name, cJSON *s)
{
    char *wire = cJSON_PrintUnformatted(s);
    assert(wire);
    if (print_fixtures) printf("%s\t%s\n", name, wire);
    else printf("Status %-12s %zu bytes\n", name, strlen(wire));
    cJSON_free(wire);
}

int main(int argc, char **argv)
{
    print_fixtures = argc == 2 && !strcmp(argv[1], "--fixtures");
    control_start();
    nav_start();
    wifi = true;
    chassis = (motion_status_t){.armed=true, .sonar=SONAR_OPEN};
    cJSON *full = snapshot(NULL, 1, 1, 1);
    assert(has(full,"resources") && has(full,"speech_rms") && has(item(full,"cloud"),"memory_failures"));
    assert(has(item(full,"nav"),"cells") && item(full,"command_queue_overruns")->valueint == 7);
    cJSON *unknown = snapshot("view=unknown", 1, 1, 1);
    assert(cJSON_Compare(full, unknown, 1));
    cJSON_Delete(unknown);

    // An escaped maximum-length cloud reply forces the PSRAM buffer to grow.
    char escaped[ROVER_REPLY_BYTES];
    memset(escaped, '"', sizeof(escaped) - 1);
    escaped[sizeof(escaped) - 1] = 0;
    long_preview = escaped;
    status_allocations = 0;
    cJSON *grown = snapshot(NULL, 1, 1, 1);
    const char *reply = cJSON_GetStringValue(item(item(grown, "cloud"), "reply"));
    assert(reply && !strcmp(escaped, reply) && status_allocations > 1 && !status_live);
    cJSON_Delete(grown);
    status_fail_at = status_allocations;
    status_allocations = 0;
    httpd_req_t failed = {0};
    assert(get_status(&failed) == ESP_ERR_NO_MEM && !failed.body && !status_live);
    status_fail_at = 0;
    long_preview = NULL;
    char query[64];
    snprintf(query,sizeof(query),"view=live&map_id=%s",item(item(full,"nav"),"map_id")->valuestring);
    cJSON *live = snapshot(query, 1, 1, 1);
    assert(!strcmp(cJSON_GetStringValue(item(live,"boot_reason")), "brownout"));
    assert(cJSON_GetNumberValue(item(live,"rx_age_ms")) == 13);
    assert(cJSON_GetNumberValue(item(live,"tx_age_ms")) == 17);
    assert(cJSON_GetNumberValue(item(live,"soft_followups")) == 2);
    assert(!has(item(live,"nav"),"cells") && !has(live,"resources") && has(live,"capture_result"));
    wire_size("live_cached", live);
    const struct { const char *view; int audio, wheels, ssid; } cases[] = {
        {"drive",0,0,0}, {"remote",0,0,0}, {"map",0,0,0}, {"voice",1,0,0},
        {"voice_detail",1,0,0}, {"diag",0,0,0}, {"settings",0,0,1}, {"resources",0,0,0},
    };
    for (size_t i=0; i < sizeof(cases)/sizeof(cases[0]); ++i) {
        const char *view = cases[i].view;
        snprintf(query,sizeof(query),"view=%s",view);
        if (!strcmp(view,"map")) {
            cJSON *map = snapshot(query,0,0,0);
            assert(has(item(map,"nav"),"cells") && has(item(map,"nav"),"points"));
            snprintf(query,sizeof(query),"view=map&map_id=%s",item(item(map,"nav"),"map_id")->valuestring);
            wire_size("map_first", map);
            cJSON_Delete(map);
        }
        cJSON *s = snapshot(query,cases[i].audio,cases[i].wheels,cases[i].ssid);
        cJSON *nav=item(s,"nav"), *cloud=item(s,"cloud");
        if (nav) {
            assert(has(nav,"remote_epoch") && has(nav,"mode") && has(s,"motor") && !cloud && !has(nav,"cells"));
            assert(has(nav,"map_id") == !strcmp(view,"map"));
        }
        if (!strcmp(view,"drive")) {
            assert(!has(item(s,"motor"),"wheel_pwm") && has(s,"gamepad") && !has(s,"echo_us"));
            chassis.moving = true;
            cJSON *moving = snapshot("view=drive", 0, 1, 0);
            assert(cJSON_GetArraySize(item(item(moving,"motor"),"wheel_pwm")) == 4);
            cJSON_Delete(moving);
            chassis.moving = false;
        }
        if (!strcmp(view,"remote")) assert(has(s,"drive_blocked") && !has(s,"cm") && !has(s,"gamepad"));
        if (!strcmp(view,"diag")) assert(has(s,"echo_us") && !has(s,"resources"));
        if (cases[i].audio) {
            bool detail = !strcmp(view,"voice_detail");
            assert(cloud && !nav && has(cloud,"reply") && has(s,"mic_rms"));
            assert(has(cloud,"first_play_ms") == detail && has(s,"command_queue_overruns") == detail);
            assert(has(s,"voice_stop_result") == detail && has(s,"voice_stop_score") == detail);
            if (detail) assert(item(s,"voice_stop_peak")->valueint == 690 && item(s,"voice_stop_gate")->valueint == 664);
            assert(has(cloud,"endpoint_ms") == detail && has(cloud,"queue_ms") == detail);
            assert(has(cloud,"intent_ms") == detail && has(cloud,"asr_connect_ms") == detail);
            assert(has(cloud,"asr_reused") == detail);
        }
        if (!strcmp(view,"settings")) {
            assert(has(s,"wifi_ssid") && has(s,"volume") && !nav && !cloud);
            assert(!strcmp(cJSON_GetStringValue(item(s, "console_url")), "http://xiaozhi.local"));
        } else {
            assert(!has(s, "console_url"));
        }
        if (!strcmp(view,"resources")) assert(has(s,"resources") && has(cloud,"memory_failures") && !has(cloud,"reply"));
        wire_size(view, s);
        cJSON_Delete(s);
    }
    cJSON_Delete(live);
    cJSON_Delete(full);
    console_mdns_ready = false;
    cJSON *settings = snapshot("view=settings", 0, 0, 1);
    assert(!has(settings, "console_url") && has(settings, "ip"));
    cJSON_Delete(settings);
    console_mdns_ready = true;
    wifi = false;
    settings = snapshot("view=settings", 0, 0, 0);
    assert(!has(settings, "console_url"));
    cJSON_Delete(settings);
    assert(!status_live);
    puts("PASS legacy status, scoped fields, PSRAM growth and cleanup, command epoch and map caching");
}
