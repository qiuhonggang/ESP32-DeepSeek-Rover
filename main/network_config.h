#pragma once

#include "nvs.h"
#include "robot.h"

#define ROVER_SETTINGS_PARTITION "rover_cfg"
#define ROVER_DEFAULT_PASSWORD "123456"
#define ROVER_CONSOLE_HOSTNAME "xiaozhi"
#define ROVER_CONSOLE_URL "http://" ROVER_CONSOLE_HOSTNAME ".local"
enum { DEFAULT_MIC_SPACING_MM = 100 };
typedef enum { CONFIG_CURRENT, CONFIG_RESAVE, CONFIG_LEGACY_CREDENTIALS } config_migration_t;

// False when saved calibrations could not be reliably read on this boot.
bool network_config_trusted(void);

// NOT_FOUND means that both stores were checked and the rover is new.
esp_err_t network_config_read(robot_config_t *config, bool legacy_available, config_migration_t *migration,
                              bool *invalid_api_key);
esp_err_t network_config_write(const robot_config_t *config);
bool network_config_api_key_valid(const char *token, size_t capacity);
bool network_config_voice_valid(const char *voice);
typedef struct { const char *name; size_t field; int min, max; } network_tuning_t;
extern const network_tuning_t network_tunings[];
extern const size_t network_tuning_count;
int *network_tuning_value(robot_config_t *config, const network_tuning_t *field);
void network_config_credentials(robot_config_t *config, bool legacy, const char *random_ap_key);
bool network_password_valid(const char *password);
bool network_password_matches(const char *candidate, const char *expected);
