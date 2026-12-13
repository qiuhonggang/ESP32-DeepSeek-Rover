#include "control_sdk.h"
#include "network_config.h"
#include <stdio.h>
#include <string.h>

typedef struct { const char *key; robot_config_t value; size_t bytes; } slot_t;
static slot_t stores[2];
static bool fail_read, fail_commit;
static int writes;

esp_err_t nvs_open_from_partition(const char *part, const char *ns, int mode, int *handle)
{
    assert(!strcmp(ns, "rover_cfg"));
    *handle = !strcmp(part, "rover_cfg") ? 0 : 1;
    if (fail_read && !*handle && mode == NVS_READONLY) return ESP_FAIL;
    return stores[*handle].key || mode == NVS_READWRITE ? ESP_OK : ESP_ERR_NVS_NOT_FOUND;
}

esp_err_t nvs_get_blob(int handle, const char *key, void *out, size_t *size)
{
    slot_t *slot = &stores[handle];
    if (!slot->key || strcmp(slot->key, key)) return ESP_ERR_NVS_NOT_FOUND;
    if (*size < slot->bytes) return ESP_ERR_INVALID_SIZE;
    memcpy(out, &slot->value, slot->bytes);
    *size = slot->bytes;
    return ESP_OK;
}
void nvs_close(int handle) { (void)handle; }
esp_err_t nvs_set_blob(int handle, const char *key, const void *data, size_t bytes)
{
    assert(handle == 0 && bytes == sizeof(robot_config_t));
    ++writes;
    stores[0] = (slot_t){key, *(const robot_config_t *)data, bytes};
    return ESP_OK;
}
esp_err_t nvs_commit(int handle) { (void)handle; return fail_commit ? ESP_FAIL : ESP_OK; }

#ifndef __APPLE__
size_t test_strlcpy(char *dst, const char *src, size_t capacity)
{
    size_t n = strlen(src);
    if (capacity) {
        size_t take = n < capacity - 1 ? n : capacity - 1;
        memcpy(dst, src, take);
        dst[take] = 0;
    }
    return n;
}
#endif

static robot_config_t valid_config(void)
{
    robot_config_t config = {.voice = "stella", .polarity = {1, 1, 1, 1}};
    for (size_t i = 0; i < network_tuning_count; ++i) {
        const network_tuning_t *field = &network_tunings[i];
        *network_tuning_value(&config, field) = field->min;
    }
    config.speed = MOTOR_MAX_PWM;
    return config;
}

int main(void)
{
    const char *random_key = "aabbccddeeff001122334455";
    const char *old_key = "0123456789abcdef01234567";
    robot_config_t config = valid_config(), original = valid_config();
    original.speed = 160;
    config_migration_t migrate;
    bool bad_key;
    assert(network_config_read(&config, true, &migrate, &bad_key) == ESP_ERR_NVS_NOT_FOUND);
    assert(config.speed == 255);
    assert(network_config_read(&config, false, &migrate, &bad_key) == ESP_ERR_INVALID_STATE);
    network_config_credentials(&config, false, random_key);
    assert(!strcmp(config.console_key, "123456") && !strcmp(config.ap_password, random_key));
    assert(!network_password_matches("", config.console_key) && network_password_matches("123456", config.console_key));
    assert(network_password_valid("123456") && network_password_valid(" abc123") == false);
    assert(network_password_valid("A valid pass phrase") && !network_password_valid("abc12") &&
           !network_password_valid("abcdef ") && !network_password_valid("1234567890123456789012345"));

    strcpy(original.console_key, old_key);
    strcpy(original.api_key, "test-api-key");
    assert(wifi_profiles_add(&original.wifi_profiles, NULL, "saved wifi", "password123"));
    stores[1] = (slot_t){"config-v8", original, offsetof(robot_config_t, reserved_v11)};
    assert(network_config_read(&config, true, &migrate, &bad_key) == ESP_OK && migrate && !bad_key);
    assert(config.speed == 160);
    network_config_credentials(&config, migrate == CONFIG_LEGACY_CREDENTIALS, random_key);
    assert(!strcmp(config.console_key, "123456") && !strcmp(config.ap_password, old_key));
    assert(!strcmp(config.api_key, original.api_key) && !strcmp(config.wifi_profiles.entries[0].password, "password123"));
    assert(network_config_write(&config) == ESP_OK && !strcmp(stores[0].key, "config-v11"));

    strcpy(config.console_key, "abcdefabcdefabcdefabcdef");
    config.speed = 190;
    stores[0] = (slot_t){"config-v9", config, offsetof(robot_config_t, reserved_v11)};
    assert(network_config_read(&config, false, &migrate, &bad_key) == ESP_OK && migrate == CONFIG_RESAVE);
    network_config_credentials(&config, migrate == CONFIG_LEGACY_CREDENTIALS, random_key);
    assert(!strcmp(config.console_key, "abcdefabcdefabcdefabcdef"));
    stores[0] = (slot_t){"config-v10", config, offsetof(robot_config_t, reserved_v11)};
    stores[0].value.wake_mode = VOICE_WAKE_EVERY_TURN;
    assert(network_config_read(&config, false, &migrate, &bad_key) == ESP_OK && migrate == CONFIG_RESAVE);
    assert(config.wake_mode == VOICE_WAKE_EVERY_TURN && !strcmp(config.console_key, "abcdefabcdefabcdefabcdef"));
    assert(network_config_write(&config) == ESP_OK);
    robot_config_t reread = valid_config();
    assert(network_config_read(&reread, false, &migrate, &bad_key) == ESP_OK && !migrate && !bad_key);
    assert(reread.speed == 190 && reread.wake_mode == VOICE_WAKE_EVERY_TURN);
    for (unsigned legacy = 2; legacy <= 3; ++legacy) {
        stores[0].value.wake_mode = legacy;
        assert(network_config_read(&reread, false, &migrate, &bad_key) == ESP_OK);
        assert(reread.wake_mode == VOICE_WAKE_FOLLOWUP);
    }
    stores[0].value.wake_mode = VOICE_WAKE_EVERY_TURN;
    stores[0].value.reserved_v11 = 2;
    assert(network_config_read(&reread, false, &migrate, &bad_key) == ESP_OK);
    assert(!strcmp(reread.console_key, config.console_key) && !strcmp(reread.ap_password, old_key));

    stores[0].value.api_key[0] = '\r';
    memset(stores[0].value.voice, 'x', sizeof(stores[0].value.voice));
    assert(network_config_read(&reread, false, &migrate, &bad_key) == ESP_OK && bad_key);
    assert(!reread.api_key[0] && !strcmp(reread.voice, "stella") && reread.speed == 190);
    assert(reread.wifi_profiles.count == 1 && !strcmp(reread.wifi_profiles.entries[0].ssid, "saved wifi"));
    stores[0].value.stop_cm = -1;
    assert(network_config_read(&reread, true, &migrate, &bad_key) == ESP_ERR_INVALID_STATE && !bad_key);
    stores[0].value = config;

    fail_read = true;
    int previous_writes = writes;
    assert(network_config_read(&reread, true, &migrate, &bad_key) == ESP_FAIL && writes == previous_writes);
    assert(!strcmp(reread.console_key, config.console_key));
    fail_read = false;
    stores[0].bytes--;
    assert(network_config_read(&reread, true, &migrate, &bad_key) == ESP_ERR_INVALID_SIZE && writes == previous_writes);
    stores[0].bytes++;
    memset(stores[0].value.console_key, 'x', sizeof(stores[0].value.console_key));
    assert(network_config_read(&reread, true, &migrate, &bad_key) == ESP_ERR_INVALID_SIZE);
    stores[0] = (slot_t){0};
    strcpy(stores[1].value.ap_password, "custom hotspot");
    config = valid_config();
    assert(network_config_read(&config, true, &migrate, &bad_key) == ESP_OK && migrate);
    network_config_credentials(&config, migrate == CONFIG_LEGACY_CREDENTIALS, random_key);
    assert(!strcmp(config.ap_password, "custom hotspot") && !strcmp(config.console_key, "123456"));

    stores[1] = (slot_t){"config-v3", valid_config(), offsetof(robot_config_t, wifi_profiles)};
    strcpy(stores[1].value.legacy_ssid, "legacy");
    strcpy(stores[1].value.legacy_password, "olderPassword");
    strcpy(stores[1].value.console_key, "myCustomKey");
    config = valid_config();
    assert(network_config_read(&config, true, &migrate, &bad_key) == ESP_OK && migrate);
    network_config_credentials(&config, migrate == CONFIG_LEGACY_CREDENTIALS, random_key);
    assert(!strcmp(config.console_key, "myCustomKey") && !strcmp(config.ap_password, "myCustomKey"));
    assert(config.wifi_profiles.count == 1 && !strcmp(config.wifi_profiles.entries[0].ssid, "legacy"));
    assert(!config.legacy_ssid[0] && !config.legacy_password[0]);
    fail_commit = true;
    assert(network_config_write(&config) == ESP_FAIL);

    wifi_order_t order = {.fallback_ap = true};
    assert(wifi_order_step(&order, 2, 0, true, true, false) == WIFI_ORDER_WAIT);
    assert(!wifi_order_lost_ip(&order, true, true) && order.online);
    assert(wifi_order_lost_ip(&order, true, false) && !order.online && order.fallback_ap);
    assert(wifi_order_step(&order, 2, 10, false, false, false) == WIFI_ORDER_CONNECT && order.next == 1);
    puts("PASS config migration, credential validation, invalid API key isolation, calibration read errors and DHCP recovery");
    return 0;
}
