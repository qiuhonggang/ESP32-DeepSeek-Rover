#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <sys/time.h>
#include "cJSON.h"
#define SNTP_OPMODE_POLL 0
#define ESP_LOGW(...) ((void)0)

static bool connected, synchronized;
static atomic_bool clock_timed_out;
static bool clock_write_error;
static int64_t manual_seconds;
static unsigned starts;
static const char *names[CONFIG_LWIP_SNTP_MAX_SERVERS];
static bool clock_ready(void) { return synchronized; }
static bool network_wifi_up(void) { return connected; }
static void esp_sntp_setoperatingmode(int mode) { assert(mode == SNTP_OPMODE_POLL); }
static void esp_sntp_setservername(unsigned slot, const char *name)
{
    assert(slot < CONFIG_LWIP_SNTP_MAX_SERVERS);
    names[slot] = name;
}
static void esp_sntp_init(void) { ++starts; }
#if CONFIG_LWIP_SNTP_MAX_SERVERS < 2
static void esp_sntp_stop(void) { assert(starts); }
#endif
static int test_settimeofday(const struct timeval *now, void *zone)
{
    assert(!zone && !now->tv_usec);
    if (clock_write_error) return -1;
    manual_seconds = now->tv_sec;
    synchronized = true;
    return 0;
}
#define settimeofday test_settimeofday
#include "time_sync.inc"
#undef settimeofday

int main(void)
{
    update_time_sync(0);
    assert(!starts);
    connected = true;
    update_time_sync(1000);
    assert(starts == 1 && !strcmp(names[0], "ntp.aliyun.com"));
    update_time_sync(30000999);
    assert(starts == 1 && !atomic_load(&clock_timed_out));
    update_time_sync(30001000);
    assert(atomic_load(&clock_timed_out));
#if CONFIG_LWIP_SNTP_MAX_SERVERS < 2
    assert(starts == 2 && !strcmp(names[0], "pool.ntp.org"));
    synchronized = true;
    update_time_sync(75000000);
    assert(starts == 2);
#else
    assert(starts == 1 && !strcmp(names[1], "pool.ntp.org"));
    assert(!clock_ready());
#endif
    connected = synchronized = false;
    update_time_sync(76000000);
    assert(!atomic_load(&clock_timed_out));
    cJSON *json = cJSON_CreateObject();
    assert(!set_browser_clock(json));
    cJSON *seconds = cJSON_AddNumberToObject(json, "unix_seconds", 1800000000);
    assert(!set_browser_clock(json) && !manual_seconds);
    connected = true;
    update_time_sync(77000000);
    assert(!atomic_load(&clock_timed_out));
    cJSON_SetNumberValue(seconds, 1800000000.5);
    assert(!set_browser_clock(json));
    cJSON_SetNumberValue(seconds, 4102444800.0);
    assert(!set_browser_clock(json));
    cJSON_SetNumberValue(seconds, 1800000000);
    clock_write_error = true;
    assert(!set_browser_clock(json) && !clock_ready());
    clock_write_error = false;
    assert(set_browser_clock(json) && clock_ready() && manual_seconds == 1800000000);
    cJSON_SetNumberValue(seconds, 1800000001);
    assert(set_browser_clock(json) && manual_seconds == 1800000000);
    cJSON_Delete(json);
    printf("PASS SNTP timeout, Wi-Fi reconnect and browser clock recovery with %d slot(s)\n", CONFIG_LWIP_SNTP_MAX_SERVERS);
}
