// Build the same HTTP handlers as the firmware with an in-memory NVS and socket metadata.
#define main network_config_suite
#include "network_config.c"
#undef main
#include "cJSON.h"
#include <ctype.h>
#include <arpa/inet.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <sys/socket.h>

typedef struct {
    const char *body, *key;
    size_t content_len, received;
    int status;
    char response[4096];
} httpd_req_t;
enum { HTTPD_400_BAD_REQUEST=400, HTTPD_401_UNAUTHORIZED=401, HTTPD_500_INTERNAL_SERVER_ERROR=500 };
typedef struct { struct { uint32_t addr; } ip; } esp_netif_ip_info_t;
typedef struct { int unused; } wifi_sta_list_t;
typedef struct { int num; esp_netif_ip_info_t sta[1]; } wifi_sta_mac_ip_list_t;

robot_config_t robot_config;
static bool config_writable = true, api_key_invalid, manual, restarting, on_ap, associated;
static bool schedule_ok, restarted;
static int provisioning_ap;
static SemaphoreHandle_t config_lock;
static _Thread_local bool request_oom;
static const uint32_t AP = 0x0104a8c0, CLIENT = 0x0204a8c0, LAN = 0x0101a8c0;

static bool control_provisioning(void) { return manual; }
static bool control_restarting(void) { return restarting; }
static bool control_begin_restart(void) { if (restarting) return false; restarting = true; return true; }
static void control_cancel_restart(void) { restarting = false; }
static bool control_schedule_restart(void) { return schedule_ok; }
void vTaskDelay(unsigned ticks) { assert(ticks == 850 && restarting); }
void esp_restart(void) { assert(restarting); restarted = true; }
static bool xPortInIsrContext(void) { return false; }
static int httpd_req_to_sockfd(httpd_req_t *r) { (void)r; return 4; }
int xSemaphoreTake(SemaphoreHandle_t lock, unsigned ticks) { (void)lock; (void)ticks; return pdTRUE; }
void xSemaphoreGive(SemaphoreHandle_t lock) { (void)lock; }
static int esp_netif_get_ip_info(int ap, esp_netif_ip_info_t *out)
{
    (void)ap;
    out->ip.addr = AP;
    return ESP_OK;
}
static int esp_wifi_ap_get_sta_list(wifi_sta_list_t *out) { out->unused = 0; return ESP_OK; }
static int esp_wifi_ap_get_sta_list_with_ip(wifi_sta_list_t *stations, wifi_sta_mac_ip_list_t *leases)
{
    (void)stations;
    leases->num = associated;
    leases->sta[0].ip.addr = CLIENT;
    return ESP_OK;
}
static int address(struct sockaddr *addr, socklen_t *n, uint32_t ip)
{
    assert(*n >= sizeof(struct sockaddr_in6));
    struct sockaddr_in6 *v6 = (struct sockaddr_in6 *)addr;
    memset(v6, 0, sizeof(*v6));
    v6->sin6_family = AF_INET6;
    v6->sin6_addr.s6_addr[10] = v6->sin6_addr.s6_addr[11] = 0xff;
    memcpy(v6->sin6_addr.s6_addr + 12, &ip, 4);
    return 0;
}
static int mock_local(int fd, struct sockaddr *addr, socklen_t *n) { (void)fd; return address(addr, n, on_ap ? AP : LAN); }
static int mock_peer(int fd, struct sockaddr *addr, socklen_t *n) { (void)fd; return address(addr, n, CLIENT); }
static int httpd_resp_set_type(httpd_req_t *r, const char *type) { (void)r; (void)type; return ESP_OK; }
static int httpd_resp_set_hdr(httpd_req_t *r, const char *name, const char *value)
{ (void)r; (void)name; (void)value; return ESP_OK; }
static int httpd_resp_sendstr(httpd_req_t *r, const char *msg)
{ r->status = 200; strlcpy(r->response, msg, sizeof(r->response)); return ESP_OK; }
static int httpd_resp_send_err(httpd_req_t *r, int status, const char *msg)
{ httpd_resp_sendstr(r, msg); r->status = status; return ESP_OK; }
static int httpd_req_get_hdr_value_str(httpd_req_t *r, const char *name, char *out, size_t n)
{
    assert(!strcmp(name, "X-Console-Key"));
    if (!r->key || strlen(r->key) >= n) return ESP_FAIL;
    strlcpy(out, r->key, n);
    return ESP_OK;
}
static int httpd_req_recv(httpd_req_t *r, char *out, size_t n)
{
    if (n > r->content_len - r->received) return -1;
    memcpy(out, r->body + r->received, n);
    r->received += n;
    return (int)n;
}
static unsigned attempt, fail_at, live_allocations;
static void on_allocation_failure(size_t bytes, uint32_t caps, const char *function);
static void *request_malloc(size_t n)
{
    if (++attempt == fail_at) { on_allocation_failure(n, 0, "mock_malloc"); return NULL; }
    void *p = malloc(n);
    if (p) ++live_allocations;
    return p;
}
static void request_free(void *p) { if (p) { assert(live_allocations); --live_allocations; } free(p); }
static unsigned parse_calls;
static cJSON *parse_http_json(const char *body, const char **end, cJSON_bool require_null)
{
    ++parse_calls;
    return cJSON_ParseWithOpts(body, end, require_null);
}

#undef ESP_LOGE
#define ESP_LOGE(...) ((void)0)
#define CONFIG_LWIP_IPV6 1
#define IRAM_ATTR
#define getsockname mock_local
#define getpeername mock_peer
#define malloc request_malloc
#define free request_free
#define cJSON_ParseWithOpts parse_http_json
#include "http_handlers.inc"
#undef cJSON_ParseWithOpts
#undef free
#undef malloc

static httpd_req_t post(const char *key, const char *body)
{
    unsigned allocated = live_allocations;
    httpd_req_t r = {.body = body, .key = key, .content_len = strlen(body)};
    post_password(&r);
    assert(live_allocations == allocated);
    return r;
}

static void check_json_depth(void)
{
    cJSON *body = cJSON_CreateObject();
    assert(cJSON_AddStringToObject(body, "new_password", "reset-success"));
    cJSON *inner = body;
    for (int depth = 2; depth <= 16; ++depth) {
        inner = cJSON_AddObjectToObject(inner, "metadata");
        assert(inner);
    }
    assert(cJSON_AddStringToObject(inner, "text", "Literal delimiters: [[[[[[[[[[[[[[[[[} ], quote: \", slash: \\"));

    char *encoded = cJSON_PrintUnformatted(body);
    assert(encoded);
    unsigned before = parse_calls;
    assert(post("reset-success", encoded).status == 200 && parse_calls == before + 1);
    cJSON_free(encoded);

    assert(cJSON_AddArrayToObject(inner, "extra"));
    encoded = cJSON_PrintUnformatted(body);
    assert(encoded);
    before = parse_calls;
    httpd_req_t r = {.body = encoded, .content_len = strlen(encoded), .key = "reset-success"};
    post_config(&r);
    assert(r.status == 400 && parse_calls == before);
    assert(post("reset-success", encoded).status == 400 && parse_calls == before);
    manual = on_ap = associated = true;
    assert(post(NULL, encoded).status == 400 && parse_calls == before);
    manual = on_ap = associated = false;
    cJSON_free(encoded);
    cJSON_Delete(body);
    assert(!live_allocations);
    puts("PASS HTTP bounds JSON depth before parsing, including on authorized hotspot recovery");
}

int main(void)
{
    cJSON_Hooks hooks = {request_malloc, request_free};
    cJSON_InitHooks(&hooks);
    robot_config = valid_config();
    network_config_credentials(&robot_config, false, "dedicated-ap-key");
    assert(wifi_profiles_add(&robot_config.wifi_profiles, NULL, "wifi", "password"));
    httpd_req_t r = {0};
    get_config(&r);
    assert(r.status == 401);
    unsigned before = parse_calls;
    r = post(NULL, "{\"current_password\":\"123456\",\"new_password\":\"next-code\"}");
    assert(r.status == 401 && !r.received && parse_calls == before);
    r = post("wrong-key", "{\"new_password\":\"next-code\"}");
    assert(r.status == 401 && !r.received && parse_calls == before);
    assert(post("123456", "{\"new_password\":\"short\"}").status == 400);
    assert(post("123456", "{\"new_password\":\"next-code\"}").status == 200);
    assert(!strcmp(stores[0].value.console_key, "next-code") &&
           !strcmp(stores[0].value.ap_password, "dedicated-ap-key"));
    r.key = "123456"; get_config(&r); assert(r.status == 401);
    r.key = "next-code"; get_config(&r); assert(r.status == 200 && !strstr(r.response, "next-code"));
    for (int mask = 0; mask < 8; ++mask) {
        manual = mask & 1; on_ap = mask & 2; associated = mask & 4;
        get_password_status(&r);
        assert(r.status == 200 && (!strcmp(r.response, "{\"can_reset_password\":true}") == (mask == 7)));
        r = post(NULL, "{\"new_password\":\"reset-success\"}");
        assert(r.status == (mask == 7 ? 200 : 401));
        assert(r.received == (mask == 7 ? r.content_len : 0));
    }
    assert(!strcmp(robot_config.console_key, "reset-success"));
    manual = false; restarting = true;
    assert(post("reset-success", "{\"new_password\":\"blocked\"}").status == 500);
    restarting = false;
    check_json_depth();
    r.key = "reset-success";
    attempt = 0; get_config(&r); assert(r.status == 200 && !live_allocations);
    unsigned config_allocs = attempt;
    for (unsigned i = 1; i <= config_allocs; ++i) {
        attempt = 0; fail_at = i;
        get_config(&r);
        assert(r.status == 500 && !strcmp(r.response, "no_memory") && !live_allocations);
    }
    attempt = 0; fail_at = 0;
    const char *body = "{\"new_password\":\"reset-success\"}";
    assert(post("reset-success", body).status == 200);
    unsigned post_allocs = attempt;
    for (unsigned i = 1; i <= post_allocs; ++i) {
        attempt = 0; fail_at = i;
        r = post("reset-success", body);
        assert(r.status == 500 && !strcmp(r.response, "no_memory"));
    }
    fail_at = 0;
    const char *settings_body = "{\"volume\":45,\"ap_password\":\"\",\"require_wake\":true}";
    const char *wake_modes[] = {"{\"require_wake\":true}", "{\"volume\":45}", "{\"require_wake\":false}"};
    const unsigned expected_modes[] = {VOICE_WAKE_EVERY_TURN, VOICE_WAKE_EVERY_TURN, VOICE_WAKE_FOLLOWUP};
    robot_config_t next_mode = robot_config;
    for (unsigned i = 0; i < sizeof(wake_modes) / sizeof(*wake_modes); ++i) {
        cJSON *update = cJSON_Parse(wake_modes[i]);
        assert(update && apply_config(update, &next_mode) && next_mode.wake_mode == expected_modes[i]);
        cJSON_Delete(update);
    }
    const char *invalid[] = {"{\"name_mode\":true}", "{\"hands_free\":true}"};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(*invalid); ++i) {
        robot_config_t copy = robot_config;
        cJSON *update = cJSON_Parse(invalid[i]);
        assert(update && !apply_config(update, &copy));
        cJSON_Delete(update);
    }
    next_mode = robot_config;
    cJSON *conflict = cJSON_Parse("{\"require_wake\":true,\"hands_free\":true}");
    assert(conflict && !apply_config(conflict, &next_mode));
    cJSON_Delete(conflict);
    conflict = cJSON_Parse("{\"hands_free\":true,\"name_mode\":true}");
    assert(conflict && !apply_config(conflict, &next_mode));
    cJSON_Delete(conflict);
    conflict = cJSON_Parse("{\"name_mode\":1}");
    assert(conflict && !apply_config(conflict, &next_mode));
    cJSON_Delete(conflict);
    strcpy(robot_config.voice, "stella");
    r = (httpd_req_t){.key="reset-success"};
    for (unsigned i = 0; i < wake_option_count; ++i) {
        robot_config.wake_choice = wake_options[i].id;
        get_config(&r);
        assert(r.status == 200);
        cJSON *cfg = cJSON_Parse(r.response);
        cJSON *words = cJSON_GetObjectItemCaseSensitive(cfg, "wake_options");
        assert(cJSON_GetArraySize(words) == 5);
        assert(!strcmp(cJSON_GetStringValue(cJSON_GetArrayItem(words, i)), wake_options[i].phrase));
        assert(cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(cfg, "wake_choice")) == i);
        cJSON *update = cJSON_CreateObject();
        cJSON_AddNumberToObject(update, "wake_choice", i);
        robot_config_t next = robot_config;
        next.wake_choice = UINT32_MAX;
        assert(apply_config(update, &next) && next.wake_choice == wake_options[i].id);
        cJSON_Delete(update);
        cJSON_Delete(cfg);
    }
    assert(robot_config.wake_choice == 14);
    r = (httpd_req_t){.body=settings_body, .content_len=strlen(settings_body), .key="reset-success"};
    config_writable = false;
    post_config(&r);
    assert(r.status == 500 && !restarting && !restarted);
    config_writable = true;
    fail_commit = true;
    r.received = 0;
    post_config(&r);
    assert(r.status == 500 && !restarting && !restarted);
    fail_commit = false;
    r.received = 0;
    post_config(&r);
    assert(r.status == 200 && restarted && restarting && stores[0].value.volume == 45);
    assert(stores[0].value.wake_mode == VOICE_WAKE_EVERY_TURN);
    assert(stores[0].value.wake_choice == 14);
    assert(!strcmp(stores[0].value.ap_password, "dedicated-ap-key"));
    puts("PASS config write failure cancels restart; committed settings restart even if the timer fails");
    printf("PASS password/auth handlers, AP recovery boundary, %u config + %u POST allocation failures\n",
           config_allocs, post_allocs);
}
