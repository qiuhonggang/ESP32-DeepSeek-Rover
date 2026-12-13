#include "network_config.h"
#include <string.h>

static const char current_key[] = "config-v11";
static const char v10_key[] = "config-v10";
static const char v9_key[] = "config-v9";
static const struct {const char *key; size_t size;} versions[] = {
    {current_key, sizeof(robot_config_t)},
    {v10_key, offsetof(robot_config_t, reserved_v11)},
    {v9_key, offsetof(robot_config_t, reserved_v11)},
    {"config-v8", offsetof(robot_config_t, reserved_v11)},
    {"config-v7", offsetof(robot_config_t, wake_mode)},
    {"config-v6", offsetof(robot_config_t, quiet_pwm)},
    {"config-v5", offsetof(robot_config_t, swap_rear)},
    {"config-v4", offsetof(robot_config_t, tts_local)},
    {"config-v3", offsetof(robot_config_t, wifi_profiles)},
    {"config-v2", offsetof(robot_config_t, ap_password)},
    {"config-v1", offsetof(robot_config_t, wake_choice)},
};

#define TUNE(f, low, high) {#f, offsetof(robot_config_t, f), low, high}
const network_tuning_t network_tunings[] = {
    TUNE(stop_cm, 10, 100), TUNE(speed, 80, MOTOR_MAX_PWM), TUNE(nav_speed, 65, 180),
    TUNE(step_ms, 130, 1800), TUNE(turn_left_ms, 120, 1700), TUNE(turn_right_ms, 120, 1700),
    TUNE(cell_cm, 20, 45), TUNE(vad_rms, 50, 3500), TUNE(barge_rms, 80, 4500),
    TUNE(volume, 0, SPEAKER_MAX_VOLUME), TUNE(ref_delay, 0, 3),
};
#undef TUNE
const size_t network_tuning_count = sizeof(network_tunings) / sizeof(network_tunings[0]);

int *network_tuning_value(robot_config_t *config, const network_tuning_t *field)
{
    return (int *)((char *)config + field->field);
}

bool network_config_api_key_valid(const char *token, size_t capacity)
{
    for (size_t i = 0; i < capacity; ++i) {
        unsigned char ch = token[i];
        if (!ch) return true;
        if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
            (ch >= '0' && ch <= '9') || ch == '-' || ch == '_' || ch == '.') continue;
        return false;
    }
    return false;
}

bool network_config_voice_valid(const char *voice)
{
    return !strcmp(voice, "stella") || !strcmp(voice, "tide");
}

static bool printable_secret(const char *secret)
{
    for (const unsigned char *p = (const unsigned char *)secret; *p; ++p) {
        if (*p < 32 || *p > 126) return false;
    }
    return true;
}

static bool valid_strings(const robot_config_t *c)
{
#define TERMINATED(field) (memchr((field), 0, sizeof(field)) != NULL)
    if (!TERMINATED(c->legacy_ssid) || !TERMINATED(c->legacy_password) ||
        !TERMINATED(c->console_key) ||
        !TERMINATED(c->ap_password) || !TERMINATED(c->profile) ||
        c->wifi_profiles.count > WIFI_PROFILE_LIMIT) return false;
    if (!printable_secret(c->console_key) || !printable_secret(c->ap_password)) return false;
    for (unsigned i = 0; i < c->wifi_profiles.count; ++i) {
        if (!TERMINATED(c->wifi_profiles.entries[i].ssid) ||
            !TERMINATED(c->wifi_profiles.entries[i].password)) return false;
    }
#undef TERMINATED
    return true;
}

static bool valid_bool_bytes(const bool *value)
{
    const bool yes = true, no = false;
    return !memcmp(value, &yes, sizeof(yes)) || !memcmp(value, &no, sizeof(no));
}

static bool valid_tuning(robot_config_t *config)
{
    for (size_t i = 0; i < network_tuning_count; ++i) {
        const network_tuning_t *field = &network_tunings[i];
        int value = *network_tuning_value(config, field);
        if (value < field->min || value > field->max) return false;
    }
    for (size_t i = 0; i < sizeof(config->polarity) / sizeof(config->polarity[0]); ++i) {
        if (config->polarity[i] != 1 && config->polarity[i] != -1) return false;
    }
    return config->nav_speed <= config->speed && valid_bool_bytes(&config->history) &&
           valid_bool_bytes(&config->barge);
}

esp_err_t network_config_read(robot_config_t *config, bool legacy_available, config_migration_t *migration,
                              bool *invalid_api_key)
{
    *migration = CONFIG_CURRENT;
    *invalid_api_key = false;
    const char *partitions[] = {ROVER_SETTINGS_PARTITION, "nvs"};
    for (unsigned p = 0; p < 2; ++p) {
        if (p == 1 && !legacy_available) return ESP_ERR_INVALID_STATE;
        nvs_handle_t handle;
        esp_err_t err = nvs_open_from_partition(partitions[p], ROVER_SETTINGS_PARTITION, NVS_READONLY, &handle);
        if (err == ESP_ERR_NVS_NOT_FOUND) continue;
        if (err != ESP_OK) return err;
        for (unsigned v = 0; v < sizeof(versions) / sizeof(versions[0]); ++v) {
            // Overlay older prefixes on factory defaults only after a complete read.
            robot_config_t saved = *config;
            size_t bytes = versions[v].size;
            err = nvs_get_blob(handle, versions[v].key, &saved, &bytes);
            if (err == ESP_ERR_NVS_NOT_FOUND) continue;
            nvs_close(handle);
            if (err != ESP_OK) return err;
            if (bytes != versions[v].size || !valid_strings(&saved)) return ESP_ERR_INVALID_SIZE;
            // Retired nearby and name-only modes now require a full wake.
            if (saved.wake_mode > VOICE_WAKE_EVERY_TURN) saved.wake_mode = VOICE_WAKE_FOLLOWUP;
            if (!valid_tuning(&saved)) return ESP_ERR_INVALID_STATE;
            // Legacy customized keys may predate the policy for newly chosen passwords.
            bool modern = versions[v].key == current_key || versions[v].key == v10_key || versions[v].key == v9_key;
            if (modern && (!saved.console_key[0] || strlen(saved.ap_password) < 8))
                return ESP_ERR_INVALID_STATE;
            if (bytes <= offsetof(robot_config_t, wifi_profiles) && saved.legacy_ssid[0]) {
                if (!wifi_profiles_add(&saved.wifi_profiles, NULL, saved.legacy_ssid, saved.legacy_password))
                    return ESP_ERR_INVALID_STATE;
                memset(saved.legacy_ssid, 0, sizeof(saved.legacy_ssid));
                memset(saved.legacy_password, 0, sizeof(saved.legacy_password));
            }
            if (!memchr(saved.voice, 0, sizeof(saved.voice)) || !network_config_voice_valid(saved.voice))
                strlcpy(saved.voice, "stella", sizeof(saved.voice));
            if (!network_config_api_key_valid(saved.api_key, sizeof(saved.api_key))) {
                memset(saved.api_key, 0, sizeof(saved.api_key));
                *invalid_api_key = true;
            }
            *config = saved;
            if (!modern) *migration = CONFIG_LEGACY_CREDENTIALS;
            else if (p || v) *migration = CONFIG_RESAVE;
            return ESP_OK;
        }
        nvs_close(handle);
    }
    return ESP_ERR_NVS_NOT_FOUND;
}

esp_err_t network_config_write(const robot_config_t *config)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open_from_partition(ROVER_SETTINGS_PARTITION, ROVER_SETTINGS_PARTITION,
                                            NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(handle, current_key, config, sizeof(*config));
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

bool network_password_valid(const char *password)
{
    if (!password) return false;
    size_t n = strlen(password);
    if (n < 6 || n >= sizeof(((robot_config_t *)0)->console_key)) return false;
    if (password[0] == ' ' || password[n - 1] == ' ') return false;
    return printable_secret(password);
}

bool network_password_matches(const char *candidate, const char *expected)
{
    if (!candidate || !*expected || strlen(candidate) != strlen(expected)) return false;
    unsigned mismatch = 0;
    for (size_t i = 0; expected[i]; ++i) mismatch |= (unsigned char)candidate[i] ^ (unsigned char)expected[i];
    return mismatch == 0;
}

void network_config_credentials(robot_config_t *config, bool legacy, const char *random_ap_key)
{
    if (!config->ap_password[0]) {
        const char *secret = legacy && strlen(config->console_key) >= 8 ? config->console_key : random_ap_key;
        strlcpy(config->ap_password, secret, sizeof(config->ap_password));
    }
    bool generated = strlen(config->console_key) == 24 &&
                     strspn(config->console_key, "0123456789abcdef") == 24;
    if (!config->console_key[0] || (legacy && generated)) {
        memset(config->console_key, 0, sizeof(config->console_key));
        strlcpy(config->console_key, ROVER_DEFAULT_PASSWORD, sizeof(config->console_key));
    }
}
