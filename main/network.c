#include "robot.h"
#include "cloud.h"
#include "harness.h"
#include "nav.h"
#include "rover_control.h"
#include "gamepad.h"
#include "rover_store.h"
#include "network_config.h"
#include <inttypes.h>
#include <limits.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>
#include "driver/gpio.h"
#include "bootloader_random.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_sntp.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_wifi_ap_get_sta_list.h"
#include "mdns.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER && !CONFIG_FREERTOS_SMP
#define ROVER_RUNTIME_STATS 1
#include "esp_private/freertos_idf_additions_priv.h"
#else
#define ROVER_RUNTIME_STATS 0
#endif

static const char *TAG = "network";
robot_config_t robot_config = {
    .voice = "stella", .wake_choice = WAKE_ID_XIAOZHI, .stop_cm = 10, .speed = MOTOR_MAX_PWM, .nav_speed = 103,
    .step_ms = 690, .turn_left_ms = 520, .turn_right_ms = 520, .cell_cm = 25,
    .polarity = {1, 1, 1, 1}, .vad_rms = 295, .barge_rms = 530,
    .mic_spacing_mm = DEFAULT_MIC_SPACING_MM, .volume = SPEAKER_DEFAULT_VOLUME, .ref_delay = 0, .history = true, .barge = true,
};
static esp_netif_t *station, *provisioning_ap;
static bool config_writable, api_key_invalid;
static bool console_mdns_ready;
// The HTTP server executes one request at a time. Allocation failures in
// concurrent audio, Bluetooth and networking tasks belong to those tasks.
static _Thread_local bool request_oom;

static void IRAM_ATTR on_allocation_failure(size_t bytes, uint32_t caps, const char *function)
{
    (void)bytes; (void)caps; (void)function;
    if (!xPortInIsrContext()) request_oom = true;
}

static void begin_http_request(void)
{
    request_oom = false;
}

static esp_err_t out_of_memory(httpd_req_t *req)
{
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no_memory");
}

static char ap_ssid[20];
static atomic_bool wifi_up;
static atomic_bool clock_timed_out;
static SemaphoreHandle_t config_lock;
static EventGroupHandle_t wifi_events;
static bool sta_link;
enum { STA_FAILED = BIT0, STA_GOT_IP = BIT1, STA_STOPPED = BIT2, STA_LOST_IP = BIT3 };
extern const char console_gzip_start[] asm("_binary_console_html_gz_start");
extern const char console_gzip_end[] asm("_binary_console_html_gz_end");

static esp_err_t save_config(const robot_config_t *config)
{
    if (!config_writable) return ESP_ERR_INVALID_STATE;
    return network_config_write(config);
}

void network_load_config(void)
{
    config_lock = xSemaphoreCreateMutex();
    assert(config_lock);
    config_migration_t migrated = CONFIG_CURRENT;
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < 2; ++attempt) {
        err = nvs_flash_init_partition(ROVER_SETTINGS_PARTITION);
        if (err == ESP_OK) err = network_config_read(&robot_config,
                                   rover_store_system_mode() != SYSTEM_NVS_UNAVAILABLE, &migrated, &api_key_invalid);
        if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) break;
    }
    config_writable = err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND;
    if (api_key_invalid) ESP_LOGW(TAG, "Stored API key is invalid; enter a new key in the console");
    robot_config.quiet_pwm = robot_config.quiet_pwm == 1;
    if (robot_config.wake_mode > VOICE_WAKE_NAME) robot_config.wake_mode = VOICE_WAKE_FOLLOWUP;
    robot_config.swap_rear = robot_config.swap_rear == 1;
    robot_config.tts_local = robot_config.tts_local == 1;
    uint32_t wake_id = wake_options[wake_option_index(robot_config.wake_choice)].id;
    bool wake_changed = wake_id != robot_config.wake_choice;
    robot_config.wake_choice = wake_id;
    if (config_writable && err == ESP_OK && !migrated && !wake_changed) return;

    uint32_t entropy[3];
    char random_ap_key[25];
    bootloader_random_enable();
    esp_fill_random(entropy, sizeof(entropy));
    bootloader_random_disable();
    snprintf(random_ap_key, sizeof(random_ap_key), "%08" PRIx32 "%08" PRIx32 "%08" PRIx32,
             entropy[0], entropy[1], entropy[2]);
    network_config_credentials(&robot_config, migrated == CONFIG_LEGACY_CREDENTIALS, random_ap_key);
    if (!config_writable) {
        // A previously customized password may be unreadable. Require the USB
        // recovery password and block all writes until a trusted snapshot loads.
        uint32_t recovery[2];
        bootloader_random_enable();
        esp_fill_random(recovery, sizeof(recovery));
        bootloader_random_disable();
        snprintf(robot_config.console_key, sizeof(robot_config.console_key), "%08" PRIx32 "%08" PRIx32,
                 recovery[0], recovery[1]);
        ESP_LOGE(TAG, "Settings read failed (%s); writes disabled. Temporary console key: %s",
                 esp_err_to_name(err), robot_config.console_key);
        return;
    }
    err = save_config(&robot_config);
    if (err != ESP_OK) ESP_LOGE(TAG, "Could not persist initial or migrated settings: %s", esp_err_to_name(err));
}

bool network_change_volume(int amount, bool relative, int *applied)
{
    xSemaphoreTake(config_lock, portMAX_DELAY);
    int value = relative ? robot_config.volume + amount : amount;
    if (value < 0) value = 0;
    if (value > SPEAKER_MAX_VOLUME) value = SPEAKER_MAX_VOLUME;
    bool ok = !control_restarting();
    if (ok && value != robot_config.volume) {
        robot_config_t config = robot_config;
        config.volume = value;
        ok = save_config(&config) == ESP_OK;
        if (ok) {
            robot_config.volume = value;
            audio_set_volume(value);
        }
    }
    if (ok && applied) *applied = value;
    xSemaphoreGive(config_lock);
    return ok;
}

bool network_config_trusted(void) { return config_writable; }
bool network_wifi_up(void) { return atomic_load(&wifi_up); }
static bool clock_ready(void) { return time(NULL) > 1700000000; }

static bool set_browser_clock(const cJSON *json)
{
    const cJSON *value = cJSON_GetObjectItemCaseSensitive(json, "unix_seconds");
    if (!cJSON_IsNumber(value) || !network_wifi_up()) return false;
    double seconds = value->valuedouble;
    // Accept integer seconds from 2024 through 2099, including on a cold boot.
    if (!(seconds >= 1704067200.0 && seconds < 4102444800.0)) return false;
    time_t timestamp = (time_t)(int64_t)seconds;
    if ((double)timestamp != seconds) return false;
    if (clock_ready()) return true; // SNTP may have succeeded while the page was open.
    const struct timeval now = {.tv_sec = timestamp};
    return settimeofday(&now, NULL) == 0;
}

bool network_ready(void)
{
    return robot_config.api_key[0] && network_wifi_up() && clock_ready() && !control_restarting();
}

static bool set_provisioning(bool enabled)
{
    return esp_wifi_set_mode(enabled ? WIFI_MODE_APSTA : WIFI_MODE_STA) == ESP_OK;
}

static bool start_console_mdns(uint16_t port)
{
    esp_err_t err = mdns_init();
    if (err == ESP_OK) {
        err = mdns_hostname_set(ROVER_CONSOLE_HOSTNAME);
        if (err == ESP_OK) err = mdns_service_add("DeepSeek Rover", "_http", "_tcp", port, NULL, 0);
        if (err == ESP_OK) return true;
        mdns_free();
    }
    ESP_LOGW(TAG, "Local console name unavailable: %s", esp_err_to_name(err));
    return false;
}

static bool reset_station(bool provisioning)
{
    wifi_mode_t mode;
    if (esp_wifi_get_mode(&mode) != ESP_OK) return false;
    if (mode == WIFI_MODE_STA || mode == WIFI_MODE_APSTA) {
        xEventGroupClearBits(wifi_events, STA_STOPPED);
        if (esp_wifi_set_mode(provisioning ? WIFI_MODE_AP : WIFI_MODE_NULL) != ESP_OK) return false;
        EventBits_t stopped = xEventGroupWaitBits(wifi_events, STA_STOPPED, pdTRUE, pdFALSE,
                                                pdMS_TO_TICKS(1500));
        if (!(stopped & STA_STOPPED)) ESP_LOGW(TAG, "Station stop event timed out");
    }
    xEventGroupClearBits(wifi_events, STA_FAILED | STA_GOT_IP | STA_LOST_IP);
    return set_provisioning(provisioning);
}

static void connect_profile(const wifi_profile_t *profile, uint32_t priority)
{
    wifi_config_t config = {0};
    memcpy(config.sta.ssid, profile->ssid, strlen(profile->ssid));
    memcpy(config.sta.password, profile->password, strlen(profile->password));
    ESP_LOGI(TAG, "Trying Wi-Fi priority %lu", (unsigned long)priority);
    if (esp_wifi_set_config(WIFI_IF_STA, &config) != ESP_OK || esp_wifi_connect() != ESP_OK) {
        xEventGroupSetBits(wifi_events, STA_FAILED);
    }
}

// One task owns SNTP configuration, including older builds that kept only
// one server slot in sdkconfig. Never disable timestamp checks to work around NTP.
static void update_time_sync(int64_t now)
{
    static bool started;
    static int64_t online_since = -1;
    static const char *const servers[] = {"ntp.aliyun.com", "pool.ntp.org"};
#if CONFIG_LWIP_SNTP_MAX_SERVERS < 2
    static int64_t retry_at;
    static unsigned current_server;
#endif
    if (!network_wifi_up()) {
        online_since = -1;
        atomic_store(&clock_timed_out, false);
        return;
    }
    if (online_since < 0) online_since = now;
    atomic_store(&clock_timed_out, !clock_ready() && now - online_since >= 30000000);
    if (!started) {
        esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
        esp_sntp_setservername(0, servers[0]);
#if CONFIG_LWIP_SNTP_MAX_SERVERS >= 2
        esp_sntp_setservername(1, servers[1]);
#else
        ESP_LOGW(TAG, "SNTP has one slot: rotating servers until synchronized. Set CONFIG_LWIP_SNTP_MAX_SERVERS=2 for native failover.");
        retry_at = now + 30000000;
#endif
        esp_sntp_init();
        started = true;
    }
#if CONFIG_LWIP_SNTP_MAX_SERVERS < 2
    else if (!clock_ready() && now >= retry_at) {
        esp_sntp_stop();
        current_server ^= 1;
        esp_sntp_setservername(0, servers[current_server]);
        esp_sntp_init();
        retry_at = now + 30000000;
    }
#endif
}

static void connection_task(void *unused)
{
    (void)unused;
    const wifi_profiles_t *profiles = &robot_config.wifi_profiles;
    bool ap = profiles->count == 0;
    bool station_reset_needed = false;
    wifi_order_t order = {.fallback_ap = ap};
    int64_t pressed_at = 0;
    while (true) {
        int64_t now = esp_timer_get_time();
        update_time_sync(now);
        if (gpio_get_level(PIN_BOOT)) {
            pressed_at = 0;
        } else if (!pressed_at) {
            pressed_at = now;
        } else if (now - pressed_at >= 3000000 && !control_provisioning() &&
                   control_enter_provisioning()) {
            ESP_LOGI(TAG, "BOOT requested provisioning at http://192.168.4.1");
        }
        if (!control_restarting()) {
            bool enable_ap = control_provisioning() || order.fallback_ap;
            if (station_reset_needed) {
                if (reset_station(enable_ap)) {
                    station_reset_needed = false;
                    ap = enable_ap;
                }
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }
            EventBits_t events = xEventGroupWaitBits(wifi_events, STA_FAILED | STA_GOT_IP | STA_LOST_IP,
                                                     pdTRUE, pdFALSE, 0);
            bool has_ip = network_wifi_up();
            if (wifi_order_lost_ip(&order, events & STA_LOST_IP, has_ip)) {
                // Association can survive a lost DHCP lease. Stop it before
                // trying the first profile, including when it is the same SSID.
                station_reset_needed = true;
                continue;
            }
            wifi_order_action_t action = wifi_order_step(&order, profiles->count, now / 1000,
                has_ip, events & STA_GOT_IP, events & STA_FAILED);
            if (action == WIFI_ORDER_CONNECT) {
                connect_profile(&profiles->entries[order.next - 1], order.next);
            } else if (action == WIFI_ORDER_RESET_STA) {
                station_reset_needed = !reset_station(ap);
            }
            enable_ap = control_provisioning() || order.fallback_ap;
            if (!station_reset_needed && ap != enable_ap && set_provisioning(enable_ap)) ap = enable_ap;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

static void wifi_event(void *arg, esp_event_base_t base, int32_t event, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && event == WIFI_EVENT_AP_START) ESP_LOGI(TAG, "Provisioning AP active: %s", ap_ssid);
    if (base == WIFI_EVENT && event == WIFI_EVENT_STA_CONNECTED) {
        sta_link = true;
#if CONFIG_LWIP_IPV6
        if (console_mdns_ready) {
            // The mDNS component announces IPv6 once duplicate-address detection completes.
            esp_err_t err = esp_netif_create_ip6_linklocal(station);
            if (err != ESP_OK) ESP_LOGW(TAG, "Could not create local IPv6 address: %s", esp_err_to_name(err));
        }
#endif
    }
    if (base == WIFI_EVENT && (event == WIFI_EVENT_STA_DISCONNECTED || event == WIFI_EVENT_STA_STOP)) {
        sta_link = false;
        if (atomic_exchange(&wifi_up, false)) control_wifi_lost();
        xEventGroupSetBits(wifi_events, event == WIFI_EVENT_STA_STOP ? STA_STOPPED : STA_FAILED);
    }
    if (base == IP_EVENT && event == IP_EVENT_STA_LOST_IP && sta_link) {
        esp_netif_ip_info_t ip;
        if (esp_netif_get_ip_info(station, &ip) == ESP_OK && !ip.ip.addr &&
            atomic_exchange(&wifi_up, false)) {
            control_wifi_lost();
            xEventGroupSetBits(wifi_events, STA_LOST_IP);
        }
    }
    if (base == IP_EVENT && event == IP_EVENT_STA_GOT_IP && sta_link) {
        atomic_store(&wifi_up, true);
        xEventGroupSetBits(wifi_events, STA_GOT_IP);
        const ip_event_got_ip_t *ip = data;
        ESP_LOGI(TAG, "Rover console at http://" IPSTR, IP2STR(&ip->ip_info.ip));
        if (console_mdns_ready) ESP_LOGI(TAG, "Rover console name " ROVER_CONSOLE_URL);
    }
}

static bool authorize(httpd_req_t *request)
{
    begin_http_request();
    char key[32];
    if (httpd_req_get_hdr_value_str(request, "X-Console-Key", key, sizeof(key)) == ESP_OK &&
        network_password_matches(key, robot_config.console_key)) return true;
    httpd_resp_send_err(request, HTTPD_401_UNAUTHORIZED, "Invalid console key");
    return false;
}

static esp_err_t send_json(httpd_req_t *req, cJSON *json)
{
    char *rendered = json && !request_oom ? cJSON_PrintUnformatted(json) : NULL;
    cJSON_Delete(json);
    if (!rendered) return out_of_memory(req);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t result = httpd_resp_sendstr(req, rendered);
    cJSON_free(rendered);
    return result;
}

static bool json_structure_allowed(const char *body, size_t length)
{
    // Bound recursive parsing and cleanup independently of cJSON's build settings.
    char closing[16];
    size_t depth = 0;
    bool in_string = false, escaped = false;
    for (size_t i = 0; i < length; ++i) {
        char c = body[i];
        if (!c) return false;
        if (in_string) {
            if (escaped) escaped = false;
            else if (c == '\\') escaped = true;
            else if (c == '"') in_string = false;
            continue;
        }
        if (c == '"') {
            in_string = true;
        } else if (c == '{' || c == '[') {
            if (depth == sizeof(closing)) return false;
            closing[depth++] = c == '{' ? '}' : ']';
        } else if (c == '}' || c == ']') {
            if (!depth || c != closing[--depth]) return false;
        }
    }
    return !depth && !in_string;
}

static cJSON *read_json(httpd_req_t *req)
{
    if (req->content_len < 2 || req->content_len > 6144) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON length");
        return NULL;
    }
    char *body = malloc(req->content_len + 1);
    if (!body) { out_of_memory(req); return NULL; }
    size_t pos = 0;
    while (pos < req->content_len) {
        int bytes = httpd_req_recv(req, body + pos, req->content_len - pos);
        if (bytes <= 0) {
            free(body);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Incomplete request");
            return NULL;
        }
        pos += bytes;
    }
    if (!json_structure_allowed(body, pos)) {
        free(body);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON structure");
        return NULL;
    }
    body[pos] = 0;
    cJSON *json = cJSON_ParseWithOpts(body, NULL, true);
    free(body);
    if (cJSON_IsObject(json)) return json;
    cJSON_Delete(json);
    if (request_oom) out_of_memory(req);
    else httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
    return NULL;
}

static const char *get_text(const cJSON *json, const char *key)
{
    return cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(json, key));
}

static int get_int(const cJSON *json, const char *key, int fallback)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(json, key);
    return cJSON_IsNumber(item) && item->valuedouble == item->valueint ? item->valueint : fallback;
}

static int64_t remote_issued_ms(const cJSON *json)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(json, "issued_ms");
    if (!cJSON_IsNumber(item)) return -1;
    double value = item->valuedouble;
    if (!(value >= 0 && value <= 9007199254740991.0)) return -1;
    int64_t milliseconds = (int64_t)value;
    return value == milliseconds ? milliseconds : -1;
}

static void set_control_time(httpd_req_t *req, char stamp[24])
{
    snprintf(stamp, 24, "%" PRId64, esp_timer_get_time() / 1000);
    httpd_resp_set_hdr(req, "X-Rover-Time", stamp);
}

static bool get_bool(const cJSON *object, const char *key)
{
    return cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(object, key));
}

static esp_err_t root(httpd_req_t *req)
{
    esp_err_t err = httpd_resp_set_type(req, "text/html; charset=utf-8");
    if (err != ESP_OK) return err;
    err = httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (err != ESP_OK) return err;
    err = httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    if (err != ESP_OK) return err;
    return httpd_resp_send(req, console_gzip_start, console_gzip_end - console_gzip_start);
}

static void add_resource_status(cJSON *json)
{
    cJSON *res = cJSON_AddObjectToObject(json, "resources");
    if (!res) return;
    gamepad_timing_t pad = gamepad_timing();
    cJSON_AddNumberToObject(res, "pad_max_gap_ms", pad.max_gap_ms);
    cJSON_AddNumberToObject(res, "pad_max_wait_ms", pad.max_wait_ms);
    cJSON_AddNumberToObject(res, "pad_merged", pad.merged);
    cJSON_AddNumberToObject(res, "pad_overflows", pad.overflows);
    unsigned caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    cJSON_AddNumberToObject(res, "heap_internal_free_bytes", heap_caps_get_free_size(caps));
    cJSON_AddNumberToObject(res, "heap_internal_largest_bytes", heap_caps_get_largest_free_block(caps));
    cJSON_AddNumberToObject(res, "psram_free_bytes", heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    int64_t sample_us = 0;
#if ROVER_RUNTIME_STATS
    // Only the HTTP server task updates these samples.
    static int64_t last_us = -1, window_us;
    static configRUN_TIME_COUNTER_TYPE last_idle[configNUMBER_OF_CORES];
    static int busy[configNUMBER_OF_CORES];
    int64_t now = esp_timer_get_time();
    int64_t elapsed = now - last_us;
    if (last_us < 0 || elapsed >= 1000000) {
        window_us = last_us >= 0 && (uint64_t)elapsed <= (configRUN_TIME_COUNTER_TYPE)-1 ? elapsed : 0;
        for (int core = 0; core < configNUMBER_OF_CORES; ++core) {
            configRUN_TIME_COUNTER_TYPE idle = ulTaskGetIdleRunTimeCounterForCore(core);
            configRUN_TIME_COUNTER_TYPE delta = idle - last_idle[core];
            if (window_us) {
                uint64_t active = delta < (uint64_t)elapsed ? (uint64_t)elapsed - delta : 0;
                busy[core] = (int)((active * 100 + elapsed / 2) / elapsed);
            }
            last_idle[core] = idle;
        }
        last_us = now;
    }
    sample_us = window_us;
    if (sample_us) cJSON_AddItemToObjectCS(res, "cpu_busy_pct", cJSON_CreateIntArray(busy, configNUMBER_OF_CORES));
#endif
    if (!sample_us) cJSON_AddNullToObject(res, "cpu_busy_pct");
    cJSON_AddNumberToObject(res, "cpu_sample_ms", sample_us / 1000);
}

#if ROVER_RUNTIME_STATS
static UBaseType_t copy_task_snapshot(TaskStatus_t *tasks, UBaseType_t capacity, int64_t *captured_us)
{
    char (*names)[configMAX_TASK_NAME_LEN] = (void *)(tasks + capacity);
    // pcTaskName points into the task's TCB. Keep the IDF scheduler lock until
    // all names are owned by this snapshot, including on the other CPU.
#if configNUMBER_OF_CORES > 1
    prvTakeKernelLock();
#else
    vTaskSuspendAll();
#endif
    UBaseType_t count = uxTaskGetSystemState(tasks, capacity, NULL);
    *captured_us = esp_timer_get_time();
    for (UBaseType_t i = 0; i < count; ++i) {
        memcpy(names[i], tasks[i].pcTaskName, configMAX_TASK_NAME_LEN);
        names[i][configMAX_TASK_NAME_LEN - 1] = '\0';
        tasks[i].pcTaskName = names[i];
    }
#if configNUMBER_OF_CORES > 1
    prvReleaseKernelLock();
#else
    xTaskResumeAll();
#endif
    return count;
}
#endif

static esp_err_t get_resources(httpd_req_t *req)
{
    if (!authorize(req)) return ESP_OK;
#if ROVER_RUNTIME_STATS
    TaskStatus_t *tasks = NULL;
    UBaseType_t count = 0;
    int64_t captured_us = 0;
    for (int attempt = 0; attempt < 3; ++attempt) {
        UBaseType_t capacity = uxTaskGetNumberOfTasks() + 4;
        tasks = heap_caps_calloc_prefer(capacity, sizeof(*tasks) + configMAX_TASK_NAME_LEN, 2,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT,
                                        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!tasks) return out_of_memory(req);
        count = copy_task_snapshot(tasks, capacity, &captured_us);
        if (count) break;
        heap_caps_free(tasks);
        tasks = NULL;
    }
    if (!count) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Task count changed, retry");

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    char row[144 + configMAX_TASK_NAME_LEN * 6];
    int len = snprintf(row, sizeof(row), "{\"timestamp_us\":%" PRId64 ",\"runtime_counter_bits\":%u,"
                       "\"task_count\":%u,\"tasks\":[", captured_us,
                       (unsigned)(sizeof(configRUN_TIME_COUNTER_TYPE) * 8), (unsigned)count);
    esp_err_t err = httpd_resp_send_chunk(req, row, len);
    for (UBaseType_t i = 0; i < count && err == ESP_OK; ++i) {
        char quoted[configMAX_TASK_NAME_LEN * 6 + 8];
        cJSON name = {.type = cJSON_String | cJSON_IsReference, .valuestring = (char *)tasks[i].pcTaskName};
        if (!cJSON_PrintPreallocated(&name, quoted, sizeof(quoted), false)) {
            err = ESP_FAIL;
            break;
        }
        len = snprintf(row, sizeof(row), "%s{\"name\":%s,\"number\":%u,\"runtime_us\":%" PRIu64
                       ",\"stack_min_free_bytes\":%u}", i ? "," : "", quoted, (unsigned)tasks[i].xTaskNumber,
                       (uint64_t)tasks[i].ulRunTimeCounter, (unsigned)tasks[i].usStackHighWaterMark);
        err = httpd_resp_send_chunk(req, row, len);
    }
    heap_caps_free(tasks);
    if (err == ESP_OK) err = httpd_resp_send_chunk(req, "]}", 2);
    if (err == ESP_OK) err = httpd_resp_send_chunk(req, NULL, 0);
    return err;
#else
    return httpd_resp_send_err(req, HTTPD_501_METHOD_NOT_IMPLEMENTED, "Runtime counters disabled");
#endif
}

typedef enum {
    STATUS_FULL, STATUS_LIVE, STATUS_DRIVE, STATUS_MAP, STATUS_VOICE, STATUS_VOICE_DETAIL,
    STATUS_DIAG, STATUS_SETTINGS, STATUS_RESOURCES, STATUS_REMOTE,
} status_view_t;

static status_view_t status_view(httpd_req_t *req, char known_map[9])
{
    char query[80], view[16];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "view", view, sizeof(view)) != ESP_OK) return STATUS_FULL;
    if (!strcmp(view, "map") || !strcmp(view, "live")) {
        if (httpd_query_key_value(query, "map_id", known_map, 9) != ESP_OK) known_map[0] = 0;
        return !strcmp(view, "map") ? STATUS_MAP : STATUS_LIVE;
    }
    if (!strcmp(view, "remote")) return STATUS_REMOTE;
    if (!strcmp(view, "drive")) return STATUS_DRIVE;
    if (!strcmp(view, "diag")) return STATUS_DIAG;
    if (!strcmp(view, "settings")) return STATUS_SETTINGS;
    if (!strcmp(view, "voice")) return STATUS_VOICE;
    if (!strcmp(view, "voice_detail")) return STATUS_VOICE_DETAIL;
    if (!strcmp(view, "resources")) return STATUS_RESOURCES;
    return STATUS_FULL;
}

static void add_network_status(cJSON *json, bool with_ssid)
{
    esp_netif_ip_info_t ip = {0};
    esp_netif_get_ip_info(station, &ip);
    char address[20];
    snprintf(address, sizeof(address), IPSTR, IP2STR(&ip.ip));
    cJSON_AddStringToObject(json, "ip", address);
    bool online = network_wifi_up();
    cJSON_AddBoolToObject(json, "wifi", online);
    if (!with_ssid) return;
    wifi_ap_record_t access_point;
    char ssid[WIFI_SSID_BYTES + 1] = {0};
    if (online && esp_wifi_sta_get_ap_info(&access_point) == ESP_OK) {
        memcpy(ssid, access_point.ssid, WIFI_SSID_BYTES);
    }
    cJSON_AddStringToObject(json, "wifi_ssid", ssid);
    if (online && console_mdns_ready) cJSON_AddStringToObject(json, "console_url", ROVER_CONSOLE_URL);
}

static void add_chassis_status(cJSON *json, status_view_t view, bool legacy)
{
    motion_status_t chassis = motion_status();
    bool last_command = legacy || view == STATUS_DRIVE;
    cJSON_AddBoolToObject(json, "armed", chassis.armed);
    cJSON_AddBoolToObject(json, "moving", chassis.moving);
    if (view != STATUS_REMOTE) {
        cJSON_AddBoolToObject(json, "valid", chassis.valid);
        cJSON_AddBoolToObject(json, "blocked", chassis.blocked);
    }
    if (view != STATUS_MAP) cJSON_AddBoolToObject(json, "drive_blocked", chassis.drive_blocked);
    if (last_command || view == STATUS_DIAG) {
        cJSON_AddStringToObject(json, "sonar_state", sonar_state_name(chassis.sonar));
        cJSON_AddNumberToObject(json, "cm", chassis.cm);
        cJSON_AddNumberToObject(json, "stop_cm", robot_config.stop_cm);
    }
    if (last_command) {
        cJSON_AddStringToObject(json, "gamepad", gamepad_status());
        cJSON_AddStringToObject(json, "gamepad_drive", gamepad_drive_status());
        cJSON_AddStringToObject(json, "action", action_name(chassis.action));
    }
    if (legacy || view == STATUS_DIAG) {
        cJSON_AddNumberToObject(json, "measurement", chassis.measurement);
        cJSON_AddNumberToObject(json, "echo_us", chassis.echo_us);
        cJSON_AddNumberToObject(json, "sample_age_ms", chassis.sample_age_ms);
    }
    cJSON *motor = cJSON_AddObjectToObject(json, "motor");
    const char *results[] = {"idle", "running", "done", "aborted"};
    cJSON_AddStringToObject(motor, "result", results[chassis.result]);
    cJSON_AddBoolToObject(motor, "braking", chassis.braking);
    cJSON_AddBoolToObject(motor, "output_fault", chassis.output_fault);
    if (last_command || view == STATUS_REMOTE || view == STATUS_DIAG) {
        if (chassis.stop_reason) cJSON_AddStringToObject(motor, "stop_reason", chassis.stop_reason);
        if (motor && chassis.ticket) {
            cJSON_AddItemToObjectCS(motor, "last_wheel_pwm", cJSON_CreateIntArray(chassis.last_wheel_pwm, 4));
        }
    }
    if (!last_command) return;
    cJSON_AddNumberToObject(motor, "elapsed_ms", chassis.elapsed_ms);
    cJSON_AddNumberToObject(motor, "ticket", chassis.ticket);
    cJSON_AddStringToObject(motor, "action", action_name(chassis.last_action));
    cJSON_AddNumberToObject(motor, "wheel", chassis.wheel);
    cJSON_AddNumberToObject(motor, "pwm", chassis.pwm);
    if (motor && (legacy || chassis.moving)) {
        int wheel_pwm[4];
        motion_read_wheel_pwm(wheel_pwm);
        cJSON_AddItemToObjectCS(motor, "wheel_pwm", cJSON_CreateIntArray(wheel_pwm, 4));
    }
    cJSON_AddNumberToObject(motor, "duration_ms", chassis.duration_ms);
}

static void add_voice_status(cJSON *json, bool details, bool full)
{
    audio_status_t audio = audio_status(full);
    bool clock = clock_ready();
    cJSON_AddBoolToObject(json, "clock", clock);
    cJSON_AddBoolToObject(json, "clock_timed_out", !clock && atomic_load(&clock_timed_out));
    cJSON_AddBoolToObject(json, "key_set", robot_config.api_key[0]);
    cJSON_AddBoolToObject(json, "api_key_invalid", api_key_invalid);
    cJSON_AddNumberToObject(json, "left_rms", audio.left_rms);
    cJSON_AddNumberToObject(json, "right_rms", audio.right_rms);
    cJSON_AddNumberToObject(json, "volume", audio_volume());
    cJSON_AddStringToObject(json, "doa", direction_name(audio.direction));
    cJSON_AddBoolToObject(json, "listening", audio.listening);
    cJSON_AddBoolToObject(json, "speaking", audio.speaking);
    if (!details) return;
    cJSON_AddNumberToObject(json, "noise_rms", audio.noise_rms);
    cJSON_AddNumberToObject(json, "voice_gate_rms", audio.voice_gate_rms);
    cJSON_AddNumberToObject(json, "capture_ms", audio.capture_ms);
    cJSON_AddNumberToObject(json, "voiced_ms", audio.voiced_ms);
    cJSON_AddNumberToObject(json, "capture_peak_rms", audio.capture_peak_rms);
    cJSON_AddStringToObject(json, "capture_result", audio.capture_result ? audio.capture_result : "");
    cJSON_AddNumberToObject(json, "i2s_rx_errors", audio.i2s_rx_errors);
    cJSON_AddNumberToObject(json, "command_queue_overruns", audio.command_queue_overruns);
    cJSON_AddNumberToObject(json, "i2s_rx_queue_overruns", audio.i2s_rx_queue_overruns);
    cJSON_AddNumberToObject(json, "i2s_tx_errors", audio.i2s_tx_errors);
    cJSON_AddNumberToObject(json, "speaker_pcm_peak", audio.speaker_pcm_peak);
    cJSON_AddNumberToObject(json, "i2s_tx_queue_overruns", audio.i2s_tx_queue_overruns);
    cJSON_AddNumberToObject(json, "playback_underruns", audio.playback_underruns);
    cJSON_AddNumberToObject(json, "barge_checks", audio.barge_checks);
    cJSON_AddNumberToObject(json, "wake_ack_ms", audio.wake_ack_ms);
    cJSON_AddNumberToObject(json, "wake_cue_submit_ms", audio.wake_cue_submit_ms);
    cJSON_AddNumberToObject(json, "play_buffer_ms", audio.play_buffer_ms);
    cJSON_AddStringToObject(json, "playback_result", playback_result_name(audio.playback_result));
    cJSON_AddNumberToObject(json, "wake_cue", audio.wake_cue);
    cJSON_AddNumberToObject(json, "unseparated_wakes", audio.unseparated_wakes);
    cJSON_AddStringToObject(json, "focus_direction", direction_name(audio.focus_direction));
    cJSON_AddNumberToObject(json, "focus_rejected", audio.focus_rejected);
    cJSON_AddNumberToObject(json, "followup_ms", audio.followup_ms);
    cJSON_AddBoolToObject(json, "aec", audio.aec);
    cJSON_AddBoolToObject(json, "wake_ready", audio.wake_ready);
    cJSON_AddBoolToObject(json, "local_commands_ready", audio.local_commands_ready);
    cJSON_AddBoolToObject(json, "require_wake", robot_config.wake_mode == VOICE_WAKE_EVERY_TURN);
    cJSON_AddBoolToObject(json, "hands_free", robot_config.wake_mode == VOICE_WAKE_NEARBY);
    cJSON_AddBoolToObject(json, "name_mode", robot_config.wake_mode == VOICE_WAKE_NAME);
    if (robot_config.wake_mode == VOICE_WAKE_NEARBY)
        cJSON_AddNumberToObject(json, "hands_free_captures", audio.hands_free_captures);
    if (robot_config.wake_mode == VOICE_WAKE_NAME) cJSON_AddNumberToObject(json, "name_captures", audio.name_captures);
    cJSON_AddStringToObject(json, "wake_word", robot_config.wake_mode == VOICE_WAKE_NAME ? "小智" : audio_selected_wake()->phrase);
    if (full) {
        cJSON_AddNumberToObject(json, "speech_rms", audio.speech_rms);
        cJSON_AddNumberToObject(json, "capture_id", audio.capture_id);
        cJSON_AddNumberToObject(json, "array_frames", audio.array_frames);
        cJSON_AddNumberToObject(json, "array_eligible_frames", audio.array_eligible_frames);
        cJSON_AddNumberToObject(json, "command_candidate", audio.command_candidate);
        cJSON_AddNumberToObject(json, "command_score", audio.command_score);
        cJSON_AddNumberToObject(json, "command_graph_candidate", audio.command_graph_candidate);
        cJSON_AddNumberToObject(json, "command_graph_score", audio.command_graph_score);
        cJSON_AddNumberToObject(json, "command_body_ms", audio.command_body_ms);
        cJSON_AddNumberToObject(json, "command_tail_ms", audio.command_tail_ms);
        cJSON_AddNumberToObject(json, "command_span_ms", audio.command_span_ms);
        cJSON_AddNumberToObject(json, "capture_stack_free", audio.capture_stack_free);
        cJSON_AddNumberToObject(json, "array_stack_free", audio.array_stack_free);
        cJSON_AddNumberToObject(json, "focus_rms", audio.focus_rms);
        cJSON_AddNumberToObject(json, "quiet_tail_frames", audio.quiet_tail_frames);
        cJSON_AddNumberToObject(json, "separated_wakes", audio.separated_wakes);
    }
}

static bool add_status_object(cJSON *json, const char *name, cJSON *object)
{
    if (object && cJSON_AddItemToObjectCS(json, name, object)) return true;
    cJSON_Delete(object);
    return false;
}

typedef struct {
    char *text;
    size_t used, capacity;
} status_body_t;

// Keep one subtree in memory at a time. Replace the previous closing brace
// with a comma only after the next complete object has been serialized.
static bool append_status_part(status_body_t *body, cJSON *part)
{
    bool written = false;
    if (part && !request_oom) {
        size_t offset = body->used ? body->used - 1 : 0;
        for (;;) {
            if (cJSON_PrintPreallocated(part, body->text + offset, (int)(body->capacity - offset), false)) {
                body->used = offset + strlen(body->text + offset);
                if (offset) body->text[offset] = ',';
                written = true;
                break;
            }
            if (body->capacity > INT_MAX / 2) break;
            size_t capacity = body->capacity * 2;
            char *expanded = heap_caps_realloc(body->text, capacity, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!expanded) break;
            body->text = expanded;
            body->capacity = capacity;
        }
    }
    cJSON_Delete(part);
    return written;
}

static esp_err_t send_expanded_status(httpd_req_t *req, status_view_t view)
{
    const bool full = view == STATUS_FULL;
    status_body_t body = {.capacity = full ? 4096 : 512};
    body.text = heap_caps_realloc(NULL, body.capacity, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!body.text) return out_of_memory(req);
    cJSON *part = cJSON_CreateObject();
    if (!part) goto failed;
    add_network_status(part, full);
    if (full) add_resource_status(part);
    add_chassis_status(part, view, full);
    if (!append_status_part(&body, part)) goto failed;

    part = cJSON_CreateObject();
    if (!part) goto failed;
    if (!add_status_object(part, "nav", full ? nav_json(NULL) : nav_drive_json())) {
        cJSON_Delete(part);
        goto failed;
    }
    if (!append_status_part(&body, part)) goto failed;

    if (full) {
        part = cJSON_CreateObject();
        if (!part) goto failed;
        add_voice_status(part, true, true);
        if (!append_status_part(&body, part)) goto failed;
        part = cJSON_CreateObject();
        if (!part) goto failed;
        if (!add_status_object(part, "cloud", cloud_json(true))) {
            cJSON_Delete(part);
            goto failed;
        }
        if (!append_status_part(&body, part)) goto failed;
    }

    char stamp[24];
    set_control_time(req, stamp);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t result = httpd_resp_send(req, body.text, body.used);
    heap_caps_free(body.text);
    return result;

failed:
    heap_caps_free(body.text);
    return out_of_memory(req);
}

static esp_err_t get_status(httpd_req_t *req)
{
    if (!authorize(req)) return ESP_OK;
    char known_map[9] = {0};
    status_view_t view = status_view(req, known_map);
    if (view == STATUS_FULL || view == STATUS_DIAG) return send_expanded_status(req, view);

    bool legacy = view == STATUS_LIVE;
    bool chassis = legacy || view == STATUS_DRIVE || view == STATUS_MAP || view == STATUS_REMOTE;
    bool voice = legacy || view == STATUS_VOICE || view == STATUS_VOICE_DETAIL;
    cJSON *json = cJSON_CreateObject();
    if (!json) return out_of_memory(req);
    if (view != STATUS_RESOURCES) add_network_status(json, legacy || view == STATUS_SETTINGS);
    if (view == STATUS_SETTINGS) cJSON_AddNumberToObject(json, "volume", audio_volume());
    if (view == STATUS_RESOURCES) add_resource_status(json);
    if (chassis) {
        add_chassis_status(json, view, legacy);
        cJSON *nav = legacy || view == STATUS_MAP ? nav_json(known_map) : nav_drive_json();
        if (!add_status_object(json, "nav", nav)) goto failed;
    }
    if (voice || view == STATUS_RESOURCES) {
        cJSON *cloud;
        if (voice) {
            bool details = legacy || view == STATUS_VOICE_DETAIL;
            add_voice_status(json, details, false);
            cloud = legacy ? cloud_json(false) : cloud_voice_json(details);
        } else {
            cloud = cloud_memory_json();
        }
        if (!add_status_object(json, "cloud", cloud)) goto failed;
    }
    char stamp[24];
    set_control_time(req, stamp);
    return send_json(req, json);
failed:
    cJSON_Delete(json);
    return out_of_memory(req);
}

static uint32_t socket_ipv4(const struct sockaddr_storage *addr)
{
    if (addr->ss_family == AF_INET) return ((const struct sockaddr_in *)addr)->sin_addr.s_addr;
#if CONFIG_LWIP_IPV6
    if (addr->ss_family == AF_INET6) {
        const struct in6_addr *v6 = &((const struct sockaddr_in6 *)addr)->sin6_addr;
        if (IN6_IS_ADDR_V4MAPPED(v6)) {
            uint32_t ip;
            memcpy(&ip, v6->s6_addr + 12, sizeof(ip));
            return ip;
        }
    }
#endif
    return 0;
}

static bool physical_password_reset(httpd_req_t *req)
{
    if (!control_provisioning() || !config_writable) return false;
    int socket = httpd_req_to_sockfd(req);
    struct sockaddr_storage addr;
    socklen_t bytes = sizeof(addr);
    esp_netif_ip_info_t ap_ip;
    if (getsockname(socket, (struct sockaddr *)&addr, &bytes) ||
        esp_netif_get_ip_info(provisioning_ap, &ap_ip) != ESP_OK ||
        !ap_ip.ip.addr || socket_ipv4(&addr) != ap_ip.ip.addr) return false;
    bytes = sizeof(addr);
    if (getpeername(socket, (struct sockaddr *)&addr, &bytes)) return false;
    uint32_t peer = socket_ipv4(&addr);
    wifi_sta_list_t stations;
    wifi_sta_mac_ip_list_t leases;
    if (!peer || esp_wifi_ap_get_sta_list(&stations) != ESP_OK ||
        esp_wifi_ap_get_sta_list_with_ip(&stations, &leases) != ESP_OK) return false;
    for (int i = 0; i < leases.num; ++i) {
        if (leases.sta[i].ip.addr == peer) return true;
    }
    return false;
}

static esp_err_t get_password_status(httpd_req_t *req)
{
    begin_http_request();
    cJSON *json = cJSON_CreateObject();
    cJSON_AddBoolToObject(json, "can_reset_password", physical_password_reset(req));
    return send_json(req, json);
}

static esp_err_t post_password(httpd_req_t *req)
{
    begin_http_request();
    char key[sizeof(robot_config.console_key)];
    bool has_key = httpd_req_get_hdr_value_str(req, "X-Console-Key", key, sizeof(key)) == ESP_OK;
    xSemaphoreTake(config_lock, portMAX_DELAY);
    bool verified = has_key && network_password_matches(key, robot_config.console_key);
    xSemaphoreGive(config_lock);
    bool recovering = !verified && physical_password_reset(req);
    if (!verified && !recovering) {
        if (request_oom) return out_of_memory(req);
        httpd_resp_send_err(req, HTTPD_401_UNAUTHORIZED, "Invalid current password");
        return ESP_FAIL;
    }
    cJSON *json = read_json(req);
    if (!json) return ESP_FAIL;
    const char *next_key = get_text(json, "new_password");
    if (!network_password_valid(next_key)) {
        cJSON_Delete(json);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid new password");
    }
    bool physically_present = recovering && physical_password_reset(req);
    xSemaphoreTake(config_lock, portMAX_DELAY);
    verified = physically_present || (has_key && network_password_matches(key, robot_config.console_key));
    esp_err_t err = ESP_ERR_INVALID_STATE;
    if (verified && config_writable && !control_restarting()) {
        robot_config_t next = robot_config;
        memset(next.console_key, 0, sizeof(next.console_key));
        strlcpy(next.console_key, next_key, sizeof(next.console_key));
        err = save_config(&next);
        if (err == ESP_OK) memcpy(robot_config.console_key, next.console_key, sizeof(next.console_key));
    }
    xSemaphoreGive(config_lock);
    cJSON_Delete(json);
    if (!verified && request_oom) return out_of_memory(req);
    if (!verified) return httpd_resp_send_err(req, HTTPD_401_UNAUTHORIZED, "Invalid current password");
    if (err != ESP_OK) return err == ESP_ERR_NO_MEM || request_oom ? out_of_memory(req) :
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not save password");
    return httpd_resp_sendstr(req, "saved");
}

static esp_err_t get_config(httpd_req_t *req)
{
    if (!authorize(req)) return ESP_OK;
    cJSON *json = cJSON_CreateObject();
    if (json) {
        cJSON_AddBoolToObject(json, "console_password_default", !strcmp(robot_config.console_key, ROVER_DEFAULT_PASSWORD));
        cJSON_AddBoolToObject(json, "can_reset_password", physical_password_reset(req));
        cJSON_AddBoolToObject(json, "config_writable", config_writable);
        const wifi_profiles_t *profiles = &robot_config.wifi_profiles;
        cJSON_AddStringToObject(json, "ssid", profiles->count ? profiles->entries[0].ssid : "");
        cJSON_AddBoolToObject(json, "has_password", profiles->count && profiles->entries[0].password[0]);
        cJSON_AddNumberToObject(json, "wifi_limit", WIFI_PROFILE_LIMIT);
        cJSON *networks = cJSON_AddArrayToObject(json, "wifi_networks");
        for (uint32_t i = 0; i < profiles->count; ++i) {
            cJSON *item = cJSON_CreateObject();
            if (!item) break;
            cJSON_AddStringToObject(item, "ssid", profiles->entries[i].ssid);
            cJSON_AddBoolToObject(item, "has_password", profiles->entries[i].password[0]);
            if (!cJSON_AddItemToArray(networks, item)) cJSON_Delete(item);
        }
        cJSON_AddStringToObject(json, "voice", robot_config.voice);
        cJSON_AddStringToObject(json, "tts_engine", robot_config.tts_local ? "local" : "deepseek");
        cJSON_AddNumberToObject(json, "wake_choice", wake_option_index(robot_config.wake_choice));
        cJSON *words = cJSON_AddArrayToObject(json, "wake_options");
        for (unsigned i = 0; words && i < wake_option_count; ++i) {
            cJSON_AddItemToArray(words, cJSON_CreateString(wake_options[i].phrase));
        }
        cJSON_AddStringToObject(json, "profile", robot_config.profile);
        cJSON_AddBoolToObject(json, "history", robot_config.history);
        cJSON_AddBoolToObject(json, "barge", robot_config.barge);
        cJSON_AddBoolToObject(json, "require_wake", robot_config.wake_mode == VOICE_WAKE_EVERY_TURN);
        cJSON_AddBoolToObject(json, "hands_free", robot_config.wake_mode == VOICE_WAKE_NEARBY);
        cJSON_AddBoolToObject(json, "name_mode", robot_config.wake_mode == VOICE_WAKE_NAME);
        cJSON_AddBoolToObject(json, "has_api_key", robot_config.api_key[0]);
        cJSON_AddBoolToObject(json, "api_key_invalid", api_key_invalid);
        cJSON_AddBoolToObject(json, "has_ap_password", robot_config.ap_password[0]);
        xSemaphoreTake(config_lock, portMAX_DELAY);
        for (size_t i = 0; i < network_tuning_count; ++i) {
            const network_tuning_t *field = &network_tunings[i];
            cJSON_AddNumberToObject(json, field->name, *network_tuning_value(&robot_config, field));
        }
        xSemaphoreGive(config_lock);
        cJSON_AddBoolToObject(json, "quiet_pwm", robot_config.quiet_pwm);
        cJSON_AddBoolToObject(json, "swap_rear", robot_config.swap_rear);
        cJSON_AddItemToObjectCS(json, "polarity", cJSON_CreateIntArray(robot_config.polarity, 4));
    }
    return send_json(req, json);
}

static bool read_field(const cJSON *json, const char *name, char *target, size_t length)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(json, name);
    if (!item) return true;
    const char *value = cJSON_GetStringValue(item);
    if (!value || strlen(value) >= length) return false;
    strlcpy(target, value, length);
    return true;
}

static bool apply_wifi_profiles(const cJSON *json, wifi_profiles_t *profiles)
{
    const cJSON *networks = cJSON_GetObjectItemCaseSensitive(json, "wifi_networks");
    wifi_profiles_t updated = {0};
    if (networks) {
        if (!cJSON_IsArray(networks) || cJSON_GetArraySize(networks) > WIFI_PROFILE_LIMIT ||
            cJSON_HasObjectItem(json, "ssid") || cJSON_HasObjectItem(json, "password")) return false;
        const cJSON *entry;
        cJSON_ArrayForEach(entry, networks) {
            const cJSON *secret = cJSON_GetObjectItemCaseSensitive(entry, "password");
            if (secret && !cJSON_IsString(secret)) return false;
            if (!wifi_profiles_add(&updated, profiles, get_text(entry, "ssid"),
                                   cJSON_GetStringValue(secret))) return false;
        }
    } else {
        // Older console clients can still update the first profile.
        if (!cJSON_HasObjectItem(json, "ssid") && !cJSON_HasObjectItem(json, "password")) return true;
        wifi_profile_t first = profiles->entries[0];
        if (!read_field(json, "ssid", first.ssid, sizeof(first.ssid)) ||
            !read_field(json, "password", first.password, sizeof(first.password))) return false;
        if (first.ssid[0] && !wifi_profiles_add(&updated, NULL, first.ssid, first.password)) return false;
        for (uint32_t i = 1; i < profiles->count; ++i) {
            const wifi_profile_t *profile = &profiles->entries[i];
            if (!wifi_profiles_add(&updated, NULL, profile->ssid, profile->password)) return false;
        }
    }
    *profiles = updated;
    return true;
}

static bool apply_config(cJSON *json, robot_config_t *next)
{
    const char *ap_password = get_text(json, "ap_password");
    if (!json ||
        !apply_wifi_profiles(json, &next->wifi_profiles) ||
        !read_field(json, "api_key", next->api_key, sizeof(next->api_key)) ||
        !read_field(json, "profile", next->profile, sizeof(next->profile)) ||
        ((!ap_password || *ap_password) &&
         !read_field(json, "ap_password", next->ap_password, sizeof(next->ap_password))) ||
        !read_field(json, "voice", next->voice, sizeof(next->voice))) return false;
    if (strlen(next->ap_password) < 8) return false;
    for (const unsigned char *c = (const unsigned char *)next->ap_password; *c; ++c) {
        if (*c < 32 || *c > 126) return false;
    }
    if (cJSON_HasObjectItem(json, "wake_choice")) {
        int index = get_int(json, "wake_choice", -1);
        if (index < 0 || (unsigned)index >= wake_option_count) return false;
        next->wake_choice = wake_options[index].id;
    }
    if (!network_config_api_key_valid(next->api_key, sizeof(next->api_key)) ||
        !network_config_voice_valid(next->voice)) return false;
    if (cJSON_HasObjectItem(json, "tts_engine")) {
        const char *engine = get_text(json, "tts_engine");
        if (!engine || (strcmp(engine, "local") && strcmp(engine, "deepseek"))) return false;
        next->tts_local = !strcmp(engine, "local");
    }
    if (cJSON_HasObjectItem(json, "history")) next->history = get_bool(json, "history");
    if (cJSON_HasObjectItem(json, "barge")) next->barge = get_bool(json, "barge");
    static const char *const wake_modes[] = {"require_wake", "hands_free", "name_mode"};
    unsigned selected_mode = VOICE_WAKE_FOLLOWUP;
    for (unsigned i = 0; i < sizeof(wake_modes) / sizeof(*wake_modes); ++i) {
        const cJSON *setting = cJSON_GetObjectItemCaseSensitive(json, wake_modes[i]);
        if (!setting) continue;
        if (!cJSON_IsBool(setting)) return false;
        unsigned mode = VOICE_WAKE_EVERY_TURN + i;
        if (cJSON_IsTrue(setting)) {
            if (selected_mode != VOICE_WAKE_FOLLOWUP) return false;
            selected_mode = mode;
        } else if (next->wake_mode == mode) {
            next->wake_mode = VOICE_WAKE_FOLLOWUP;
        }
    }
    if (selected_mode != VOICE_WAKE_FOLLOWUP) next->wake_mode = selected_mode;
    for (size_t i = 0; i < network_tuning_count; ++i) {
        const network_tuning_t *field = &network_tunings[i];
        int *value = network_tuning_value(next, field);
        if (cJSON_HasObjectItem(json, field->name)) *value = get_int(json, field->name, -1);
        if (*value < field->min || *value > field->max) return false;
    }
    const cJSON *quiet = cJSON_GetObjectItemCaseSensitive(json, "quiet_pwm");
    if (quiet) {
        if (!cJSON_IsBool(quiet)) return false;
        next->quiet_pwm = cJSON_IsTrue(quiet);
    }
    const cJSON *swap = cJSON_GetObjectItemCaseSensitive(json, "swap_rear");
    if (swap) {
        if (!cJSON_IsBool(swap)) return false;
        next->swap_rear = cJSON_IsTrue(swap);
    }
    const cJSON *wheels = cJSON_GetObjectItemCaseSensitive(json, "polarity");
    if (wheels) {
        if (!cJSON_IsArray(wheels) || cJSON_GetArraySize(wheels) != 4) return false;
        for (int i = 0; i < 4; ++i) {
            const cJSON *item = cJSON_GetArrayItem(wheels, i);
            if (!cJSON_IsNumber(item) || (item->valuedouble != 1 && item->valuedouble != -1)) return false;
            next->polarity[i] = item->valueint;
        }
    }
    return next->nav_speed <= next->speed;
}

static esp_err_t post_config(httpd_req_t *req)
{
    if (!authorize(req)) return ESP_OK;
    cJSON *json = read_json(req);
    if (!json) return ESP_FAIL;
    if (!config_writable) {
        cJSON_Delete(json);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Settings storage unavailable");
    }
    xSemaphoreTake(config_lock, portMAX_DELAY);
    robot_config_t next = robot_config;
    bool valid = apply_config(json, &next);
    cJSON_Delete(json);
    if (!valid) {
        xSemaphoreGive(config_lock);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid Wi-Fi, API key or tuning value");
    }
    if (!control_begin_restart()) {
        xSemaphoreGive(config_lock);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Already restarting");
    }
    esp_err_t saved = save_config(&next);
    if (saved != ESP_OK) {
        ESP_LOGE(TAG, "Could not save settings: %s", esp_err_to_name(saved));
        control_cancel_restart();
        xSemaphoreGive(config_lock);
        return saved == ESP_ERR_NO_MEM || request_oom ? out_of_memory(req) :
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not save settings");
    }
    bool scheduled = control_schedule_restart();
    xSemaphoreGive(config_lock);
    esp_err_t response = httpd_resp_sendstr(req, "saved");
    if (!scheduled) {
        // The new settings are already durable. Keep the restart interlock and
        // finish the requested reboot, even if the timer or the reply failed.
        ESP_LOGW(TAG, "Restart timer unavailable; restarting after the HTTP response");
        vTaskDelay(pdMS_TO_TICKS(850));
        esp_restart();
    }
    return response;
}

static bool control(const cJSON *json)
{
    const char *cmd = get_text(json, "cmd");
    if (!cmd) return false;
    if (!strcmp(cmd, "emergency")) {
        control_stop(SRC_WEB, true);
        return true;
    }
    if (control_restarting()) return false;
    if (!strcmp(cmd, "set_clock")) return set_browser_clock(json);
    if (!strcmp(cmd, "gamepad_pair")) return gamepad_open_pairing();
    if (!strcmp(cmd, "stop")) {
        control_stop(SRC_WEB, false);
        return true;
    }
    if (!strcmp(cmd, "remote_start")) {
        return control_web_start(action_from_name(get_text(json, "action")), get_int(json, "speed", -1),
                                 get_int(json, "session", 0), get_int(json, "epoch", 0), remote_issued_ms(json));
    }
    if (!strcmp(cmd, "remote_update")) {
        return control_web_update(action_from_name(get_text(json, "action")), get_int(json, "speed", -1),
                                  get_int(json, "session", 0), get_int(json, "epoch", 0), remote_issued_ms(json));
    }
    if (!strcmp(cmd, "remote_keep")) {
        return control_web_keep(get_int(json, "session", 0), get_int(json, "epoch", 0), remote_issued_ms(json));
    }
    if (!strcmp(cmd, "remote_stop")) {
        control_web_release(get_int(json, "session", 0), get_int(json, "epoch", 0));
        return true;
    }
    if (!strcmp(cmd, "tone")) return audio_test_tone();
    if (!strcmp(cmd, "wake_feedback")) return audio_wake_feedback();
    if (!strcmp(cmd, "volume")) {
        int value = get_int(json, "value", -1);
        return value >= 0 && value <= SPEAKER_MAX_VOLUME && network_change_volume(value, false, NULL);
    }
    if (!strcmp(cmd, "listen") || !strcmp(cmd, "debug_asr")) {
        return audio_listen_once(!strcmp(cmd, "debug_asr"), get_bool(json, "compare_streams"));
    }
    if (!strcmp(cmd, "debug_chat") || !strcmp(cmd, "debug_tts") || !strcmp(cmd, "debug_stream") ||
        !strcmp(cmd, "debug_intent")) {
        return cloud_debug_text(get_text(json, "text"), cmd);
    }
    if (!strcmp(cmd, "stop_audio")) {
        audio_interrupt();
        return true;
    }
    if (!strcmp(cmd, "origin")) return nav_set_origin(get_bool(json, "clear"), get_int(json, "heading", NORTH));
    if (!strcmp(cmd, "mark")) return nav_mark(get_text(json, "name")) && nav_save();
    if (!strcmp(cmd, "save_map")) return nav_save();
    if (!strcmp(cmd, "clear_memory")) return harness_clear(get_bool(json, "include_note"));
    action_t action = action_from_name(!strcmp(cmd, "calibrate") ? get_text(json, "action") : cmd);
    cell_pos_t goal = {get_int(json, "x", -1), get_int(json, "y", -1)};
    return nav_web_command(cmd, action, get_int(json, "speed", 105), get_int(json, "duration_ms", 240),
                           get_int(json, "wheel", -1), goal, get_text(json, "name"),
                           get_int(json, "epoch", 0), remote_issued_ms(json));
}

static const char *remote_rejection(action_t action, bool keep)
{
    motion_status_t chassis = motion_status();
    if (!chassis.armed) return "remote_locked";
    if (action != BACK && chassis.drive_blocked) {
        return chassis.sonar == SONAR_DISTANCE ? "remote_blocked" : "remote_echo";
    }
    if (keep && chassis.stop_reason) {
        if (!strcmp(chassis.stop_reason, "obstacle")) return "remote_blocked";
        if (!strcmp(chassis.stop_reason, "echo")) return "remote_echo";
        if (!strcmp(chassis.stop_reason, "lease")) return "remote_expired";
    }
    return "remote_unavailable";
}

static esp_err_t post_control(httpd_req_t *req)
{
    if (!authorize(req)) return ESP_OK;
    cJSON *json = read_json(req);
    if (!json) return ESP_FAIL;
    bool accepted = control(json);
    const char *cmd = get_text(json, "cmd");
    const char *reason = "Action refused";
    if (!accepted && cmd && (!strcmp(cmd, "remote_start") || !strcmp(cmd, "remote_update"))) {
        reason = remote_rejection(action_from_name(get_text(json, "action")), false);
    }
    cJSON_Delete(json);
    if (!accepted && request_oom) return out_of_memory(req);
    if (!accepted) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, reason);
    char stamp[24];
    set_control_time(req, stamp);
    return httpd_resp_sendstr(req, "ok");
}

typedef struct {
    int session, epoch;
    action_t action;
} remote_socket_t;

static void free_remote_socket(void *context)
{
    remote_socket_t *link = context;
    if (link->session) control_web_release(link->session, link->epoch);
    free(link);
}

static esp_err_t remote_same_origin(httpd_req_t *req)
{
    char host[96], origin[112], expected[112];
    if (httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) != ESP_OK ||
        httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof(origin)) != ESP_OK) return ESP_FAIL;
    snprintf(expected, sizeof(expected), "http://%s", host);
    if (!strcmp(origin, expected)) return ESP_OK;
    snprintf(expected, sizeof(expected), "https://%s", host);
    return !strcmp(origin, expected) ? ESP_OK : ESP_FAIL;
}

static esp_err_t remote_socket_reply(httpd_req_t *req, int session, int sequence, const char *error)
{
    char payload[180];
    int length = snprintf(payload, sizeof(payload),
        "{\"session\":%d,\"seq\":%d,\"epoch\":%d,\"time\":%" PRId64 ",\"error\":\"%s\"}",
        session, sequence, control_stop_epoch(), esp_timer_get_time() / 1000, error);
    if (length < 0 || (size_t)length >= sizeof(payload)) return ESP_FAIL;
    httpd_ws_frame_t frame = {.type = HTTPD_WS_TYPE_TEXT, .payload = (uint8_t *)payload, .len = length};
    return httpd_ws_send_frame(req, &frame);
}

static esp_err_t remote_socket_command(httpd_req_t *req, const cJSON *json)
{
    if (!network_password_matches(get_text(json, "key"), robot_config.console_key)) {
        return remote_socket_reply(req, 0, 0, "remote_auth");
    }
    const char *cmd = get_text(json, "cmd");
    if (!cmd) return ESP_FAIL;
    if (!strcmp(cmd, "remote_sync")) return remote_socket_reply(req, 0, 0, "");
    int session = get_int(json, "session", 0), sequence = get_int(json, "seq", 0);
    int epoch = get_int(json, "epoch", 0);
    if (session <= 0 || sequence <= 0 || epoch <= 0) return ESP_FAIL;
    remote_socket_t *link = req->sess_ctx;
    bool start = !strcmp(cmd, "remote_start"), keep = !strcmp(cmd, "remote_keep");
    bool update = !strcmp(cmd, "remote_update"), stop = !strcmp(cmd, "remote_stop");
    if (!start && !keep && !update && !stop) return ESP_FAIL;

    if (start && !link) {
        link = calloc(1, sizeof(*link));
        if (!link) return remote_socket_reply(req, session, sequence, "remote_unavailable");
        req->sess_ctx = link;
        req->free_ctx = free_remote_socket;
    }
    bool owned = link && link->session == session && link->epoch == epoch;
    bool can_send = start ? !link->session : owned;
    action_t action = start || update ? action_from_name(get_text(json, "action")) : link ? link->action : STOP;
    bool accepted = can_send && control(json);
    if (accepted && start) {
        link->session = session;
        link->epoch = epoch;
    }
    if (accepted && (start || update)) link->action = action;
    if (accepted && stop) link->session = 0;
    return remote_socket_reply(req, session, sequence, accepted ? "" : remote_rejection(action, keep));
}

static esp_err_t remote_socket_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) return ESP_OK;
    httpd_ws_frame_t frame = {0};
    uint8_t payload[256];
    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);
    if (err != ESP_OK) return err;
    if (frame.type != HTTPD_WS_TYPE_TEXT || !frame.final || frame.len < 2 || frame.len >= sizeof(payload)) return ESP_FAIL;
    frame.payload = payload;
    err = httpd_ws_recv_frame(req, &frame, frame.len);
    if (err != ESP_OK) return err;
    if (memchr(payload, 0, frame.len) || !json_structure_allowed((const char *)payload, frame.len)) return ESP_FAIL;
    payload[frame.len] = 0;
    cJSON *json = cJSON_ParseWithOpts((const char *)payload, NULL, true);
    err = cJSON_IsObject(json) ? remote_socket_command(req, json) : ESP_FAIL;
    cJSON_Delete(json);
    return err;
}

static esp_err_t get_memory(httpd_req_t *req)
{
    if (!authorize(req)) return ESP_OK;
    return send_json(req, harness_json());
}

static esp_err_t console_socket_open(httpd_handle_t server, int socket)
{
    (void)server;
    int enabled = 1;
    if (setsockopt(socket, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled)) < 0) {
        ESP_LOGW(TAG, "Could not set TCP_NODELAY on console socket");
    }
    return ESP_OK;
}

void network_start(void)
{
    const gpio_config_t button = {
        .pin_bit_mask = 1ULL << PIN_BOOT,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&button));
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    station = esp_netif_create_default_wifi_sta();
    provisioning_ap = esp_netif_create_default_wifi_ap();
    ESP_ERROR_CHECK(station && provisioning_ap ? ESP_OK : ESP_ERR_NO_MEM);
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    if (rover_store_system_mode() != SYSTEM_NVS_WRITABLE) init.nvs_enable = 0;
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    wifi_events = xEventGroupCreate();
    assert(wifi_events);
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL));

    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP, wifi_event, NULL));

    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP));
    snprintf(ap_ssid, sizeof(ap_ssid), "DeepSeekRover-%02X%02X", mac[4], mac[5]);
    wifi_config_t ap = {.ap = {.max_connection = 3, .channel = 6, .authmode = WIFI_AUTH_WPA2_PSK}};
    strlcpy((char *)ap.ap.ssid, ap_ssid, sizeof(ap.ap.ssid));
    strlcpy((char *)ap.ap.password, robot_config.ap_password, sizeof(ap.ap.password));
    // Configure the AP while its interface is enabled, before any beacons are sent.
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    if (robot_config.wifi_profiles.count) ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    httpd_handle_t server;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    // Control replies are small and latency-sensitive on persistent sockets.
    config.open_fn = console_socket_open;
    config.stack_size = 5888;
    config.lru_purge_enable = true;
    config.max_uri_handlers = 10;
    config.recv_wait_timeout = 3;
    config.send_wait_timeout = 3;
    ESP_ERROR_CHECK(heap_caps_register_failed_alloc_callback(on_allocation_failure));
    ESP_ERROR_CHECK(httpd_start(&server, &config));
    const httpd_uri_t routes[] = {
        {.uri = "/", .method = HTTP_GET, .handler = root},
        {.uri = "/api/status", .method = HTTP_GET, .handler = get_status},
        {.uri = "/api/resources", .method = HTTP_GET, .handler = get_resources},
        {.uri = "/api/config", .method = HTTP_GET, .handler = get_config},
        {.uri = "/api/config", .method = HTTP_POST, .handler = post_config},
        {.uri = "/api/control", .method = HTTP_POST, .handler = post_control},
        {.uri = "/api/remote", .method = HTTP_GET, .handler = remote_socket_handler, .is_websocket = true,
         .ws_pre_handshake_cb = remote_same_origin},
        {.uri = "/api/memory", .method = HTTP_GET, .handler = get_memory},
        {.uri = "/api/password", .method = HTTP_GET, .handler = get_password_status},
        {.uri = "/api/password", .method = HTTP_POST, .handler = post_password},
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); ++i) {
        ESP_ERROR_CHECK(httpd_register_uri_handler(server, &routes[i]));
    }
    // Register discovery before Wi-Fi starts posting address changes.
    console_mdns_ready = start_console_mdns(config.server_port);
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_LOGI(TAG, "Setup AP %s (hold BOOT) / http://192.168.4.1 / AP password: %s",
             ap_ssid, robot_config.ap_password);
    BaseType_t watcher = xTaskCreate(connection_task, "wifi-watch", 3072, NULL, 3, NULL);
    ESP_ERROR_CHECK(watcher == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
