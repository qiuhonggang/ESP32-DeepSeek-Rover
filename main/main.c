#include "robot.h"
#include "crash_trace.h"
#include "rover_store.h"
#include "nav.h"
#include "rover_control.h"
#include "gamepad.h"
#include "harness.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "esp_partition.h"

// Boot snapshots let the console operator compare startup allocations with the
// live task report. Background radio tasks may run between two snapshots.
static void log_heap(const char *stage)
{
    ESP_LOGI("startup_heap", "%s internal=%u external=%u", stage,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
}

static system_nvs_mode_t start_system_nvs(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_OK) return SYSTEM_NVS_WRITABLE;
#if !CONFIG_NVS_ENCRYPTION && !CONFIG_NVS_BDL_STACK
    if (err == ESP_ERR_NVS_NO_FREE_PAGES) {
        const esp_partition_t *partition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                            ESP_PARTITION_SUBTYPE_DATA_NVS, "nvs");
        if (partition) {
            // The NVS driver retains this descriptor for the life of the mount.
            static esp_partition_t read_only;
            read_only = *partition;
            read_only.readonly = true;
            err = nvs_flash_init_partition_ptr(&read_only);
            if (err == ESP_OK) {
                ESP_LOGW("storage", "System NVS is full; mounted read-only, preserving original flash");
                return SYSTEM_NVS_READONLY;
            }
        }
    }
#endif
    ESP_LOGE("storage", "System NVS unavailable (%s); keeping flash intact", esp_err_to_name(err));
    return SYSTEM_NVS_UNAVAILABLE;
}

void app_main(void)
{
    audio_prepare_pins();
    trace_boot();
    log_heap("startup");
    rover_store_set_system_mode(start_system_nvs());
    network_load_config();
    rover_store_start();
    trace_storage_ready();
    log_heap("storage");
    control_start();
    log_heap("control");
    trace_stage(2);
    motion_start();
    log_heap("chassis");
    nav_start();
    log_heap("navigation");
    harness_start();
    log_heap("history");
    cloud_start();
    log_heap("cloud");
    trace_stage(3);
    // Reserve Wi-Fi and HTTP buffers first, but do not start RF or accept
    // requests while the speech models build their transient search graphs.
    network_prepare();
    log_heap("network");
    trace_stage(4);
    if (trace_recovery_mode()) {
        ESP_LOGW("rover", "Repeated abnormal resets: only diagnostics and network are available");
    } else if (!audio_start()) {
        ESP_LOGE("rover", "Audio device initialization failed; use the chassis console to isolate wiring.");
    }
    log_heap("audio");
    trace_stage(9);
    network_start();
    if (trace_recovery_mode()) return;
    // Both Bluetooth libraries retry a failed default-NVS init by erasing it.
    // A read-only mount is valid. An unreadable partition must stay untouched.
    trace_stage(10);
    gamepad_run(rover_store_system_mode() != SYSTEM_NVS_UNAVAILABLE);
}
