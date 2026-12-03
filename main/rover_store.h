#pragma once
#include "nvs.h"

typedef enum { STORE_MAP, STORE_DIALOG } rover_data_t;

typedef enum { SYSTEM_NVS_WRITABLE, SYSTEM_NVS_READONLY, SYSTEM_NVS_UNAVAILABLE } system_nvs_mode_t;
void rover_store_set_system_mode(system_nvs_mode_t mode);
system_nvs_mode_t rover_store_system_mode(void);

// Called once after rover_cfg is initialized, before any application writers start.
void rover_store_start(void);
esp_err_t rover_store_open(rover_data_t data, nvs_open_mode_t mode, nvs_handle_t *handle);
