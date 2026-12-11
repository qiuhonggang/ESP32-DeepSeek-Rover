#include "network_config.h"
#include <assert.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#define CONFIG_LWIP_IPV6 1
#define IPSTR "%u"
#define IP2STR(address) (address)->addr
typedef int esp_event_base_t;
typedef struct { struct { unsigned addr; } ip; } esp_netif_ip_info_t;
typedef struct { esp_netif_ip_info_t ip_info; } ip_event_got_ip_t;
enum { WIFI_EVENT, IP_EVENT };
enum { WIFI_EVENT_AP_START, WIFI_EVENT_STA_CONNECTED, WIFI_EVENT_STA_DISCONNECTED, WIFI_EVENT_STA_STOP };
enum { IP_EVENT_STA_GOT_IP, IP_EVENT_STA_LOST_IP };
enum { STA_FAILED = 1, STA_GOT_IP = 2, STA_STOPPED = 4, STA_LOST_IP = 8 };

static const char *TAG = "network", *ap_ssid = "test-rover-config";
static bool console_mdns_ready, sta_link, fail_ipv6;
static atomic_bool wifi_up;
static int station, wifi_events;
static unsigned frees, ipv6_calls, events, wifi_lost_calls, station_address;
static esp_err_t init_result, hostname_result, service_result;

#undef ESP_LOGI
#undef ESP_LOGW
#define ESP_LOGI(tag, ...) ((void)(tag), (void)snprintf(NULL, 0, __VA_ARGS__))
#define ESP_LOGW(tag, ...) ESP_LOGI(tag, __VA_ARGS__)
static const char *esp_err_to_name(esp_err_t error) { assert(error != ESP_OK); return "test"; }
static esp_err_t mdns_init(void) { return init_result; }
static void mdns_free(void) { ++frees; }
static esp_err_t mdns_hostname_set(const char *hostname)
{
    assert(!strcmp(hostname, "xiaozhi"));
    return hostname_result;
}
static esp_err_t mdns_service_add(const char *name, const char *service, const char *protocol,
                                  uint16_t port, const void *txt, size_t count)
{
    assert(name && !strcmp(service, "_http") && !strcmp(protocol, "_tcp"));
    assert(port == 80 && !txt && !count);
    return service_result;
}
static esp_err_t esp_netif_create_ip6_linklocal(int netif)
{
    assert(netif == station);
    ++ipv6_calls;
    return fail_ipv6 ? ESP_FAIL : ESP_OK;
}
static esp_err_t esp_netif_get_ip_info(int netif, esp_netif_ip_info_t *ip)
{
    assert(netif == station);
    ip->ip.addr = station_address;
    return ESP_OK;
}
static void control_wifi_lost(void) { ++wifi_lost_calls; }
static void xEventGroupSetBits(int group, unsigned bits)
{
    assert(group == wifi_events);
    events |= bits;
}

#include "network_discovery.inc"

int main(void)
{
    init_result = ESP_ERR_NO_MEM;
    assert(!start_console_mdns(80) && !frees);
    wifi_event(NULL, WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, NULL);
    assert(sta_link && !ipv6_calls);
    wifi_event(NULL, WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, NULL);
    assert(!sta_link && !wifi_up && !wifi_lost_calls);

    init_result = ESP_OK;
    hostname_result = ESP_ERR_NO_MEM;
    assert(!start_console_mdns(80) && frees == 1);
    hostname_result = ESP_OK;
    service_result = ESP_ERR_NO_MEM;
    assert(!start_console_mdns(80) && frees == 2);
    service_result = ESP_OK;
    console_mdns_ready = start_console_mdns(80);
    assert(console_mdns_ready && frees == 2);

    ip_event_got_ip_t got = {.ip_info.ip.addr = 27};
    wifi_event(NULL, WIFI_EVENT, WIFI_EVENT_AP_START, NULL);
    wifi_event(NULL, IP_EVENT, IP_EVENT_STA_GOT_IP, &got);
    assert(!wifi_up && !ipv6_calls);
    wifi_event(NULL, WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, NULL);
    wifi_event(NULL, IP_EVENT, IP_EVENT_STA_GOT_IP, &got);
    assert(wifi_up && ipv6_calls == 1 && (events & STA_GOT_IP));

    wifi_event(NULL, WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, NULL);
    assert(!wifi_up && wifi_lost_calls == 1 && (events & STA_FAILED));
    fail_ipv6 = true;
    got.ip_info.ip.addr = 42;
    wifi_event(NULL, WIFI_EVENT, WIFI_EVENT_STA_CONNECTED, NULL);
    wifi_event(NULL, IP_EVENT, IP_EVENT_STA_GOT_IP, &got);
    assert(wifi_up && ipv6_calls == 2);
    wifi_event(NULL, IP_EVENT, IP_EVENT_STA_LOST_IP, NULL);
    assert(!wifi_up && wifi_lost_calls == 2 && (events & STA_LOST_IP));
    puts("PASS local console discovery initialization, IPv6 reconnect and IPv4 fallback");
    return 0;
}
