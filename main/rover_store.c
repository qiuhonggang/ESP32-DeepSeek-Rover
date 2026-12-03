#include "rover_store.h"
#include "esp_log.h"
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

static const char PARTITION[] = "rover_cfg";
static const char PENDING[] = "copy_pending";
static const struct { const char *ns, *key; } blobs[] = {
    [STORE_MAP] = {"rover_map", "grid"},
    [STORE_DIALOG] = {"rover_memory", "dialog"},
};
typedef struct { bool legacy; esp_err_t write_error; } route_t;
static route_t routes[sizeof(blobs) / sizeof(blobs[0])];

static system_nvs_mode_t system_mode;
void rover_store_set_system_mode(system_nvs_mode_t mode) { system_mode = mode; }
system_nvs_mode_t rover_store_system_mode(void) { return system_mode; }

esp_err_t rover_store_open(rover_data_t data, nvs_open_mode_t mode, nvs_handle_t *handle)
{
    if ((unsigned)data >= sizeof(routes) / sizeof(routes[0])) return ESP_ERR_INVALID_ARG;
    route_t route = routes[data];
    if (mode == NVS_READWRITE && route.write_error != ESP_OK) return route.write_error;
    return nvs_open_from_partition(route.legacy ? "nvs" : PARTITION, blobs[data].ns, mode, handle);
}

static esp_err_t erase_committed(nvs_handle_t handle, const char *key)
{
    esp_err_t err = nvs_erase_key(handle, key);
    if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) return nvs_commit(handle);
    return err;
}

static esp_err_t migrate_blob(unsigned i, nvs_handle_t dest)
{
    const char *key = blobs[i].key;
    uint8_t flag = 0;
    esp_err_t err = nvs_get_u8(dest, PENDING, &flag);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) return err;
    bool pending = err == ESP_OK;
    if (pending && flag != 1) return ESP_ERR_INVALID_STATE;

    size_t target_bytes = 0;
    err = nvs_get_blob(dest, key, NULL, &target_bytes);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) return err;
    bool has_target = err == ESP_OK;
    routes[i].legacy = pending || !has_target;

    if (system_mode == SYSTEM_NVS_UNAVAILABLE) {
        // A verified destination is authoritative. Otherwise preserve both stores
        // until the legacy partition can be read and migration can be settled.
        return has_target && !pending ? ESP_OK : ESP_ERR_INVALID_STATE;
    }

    // Never create a namespace while probing the space-constrained system NVS.
    nvs_handle_t old;
    size_t bytes = 0;
    err = nvs_open(blobs[i].ns, NVS_READONLY, &old);
    if (err == ESP_OK) {
        err = nvs_get_blob(old, key, NULL, &bytes);
        nvs_close(old);
        if (err == ESP_ERR_NVS_NOT_FOUND && pending && has_target) {
            // The previous erase may be visible even if its commit failed.
            // Flush that legacy namespace before removing the recovery marker.
            routes[i].legacy = false;
            if (system_mode == SYSTEM_NVS_READONLY) return erase_committed(dest, PENDING);
            err = nvs_open(blobs[i].ns, NVS_READWRITE, &old);
            if (err != ESP_OK) return err;
            err = erase_committed(old, key);
            nvs_close(old);
            if (err != ESP_OK) return err;
            return erase_committed(dest, PENDING);
        }
    }
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        // The legacy key is removed only after reading back committed target data.
        if (pending && !has_target) return ESP_ERR_INVALID_STATE;
        routes[i].legacy = false;
        return pending ? erase_committed(dest, PENDING) : nvs_commit(dest);
    }
    if (err != ESP_OK) return err;
    if (!bytes) return ESP_ERR_INVALID_SIZE;
    if (!pending && has_target && bytes != target_bytes) {
        ESP_LOGW("storage", "Keeping distinct legacy %s", key);
        return ESP_OK;
    }

    err = nvs_open(blobs[i].ns, system_mode == SYSTEM_NVS_READONLY ? NVS_READONLY : NVS_READWRITE, &old);
    if (err != ESP_OK) return err;
    void *original = malloc(bytes), *check = malloc(bytes);
    if (!original || !check) { err = ESP_ERR_NO_MEM; goto done; }
    err = nvs_get_blob(old, key, original, &bytes);
    if (err != ESP_OK) goto done;
    if (!has_target || pending) {
        // A reset during the copy leaves the source authoritative, even if a
        // partial or complete target is visible after a failed commit.
        if (!pending) {
            err = nvs_set_u8(dest, PENDING, 1);
            if (err != ESP_OK) goto done;
            pending = true;
        }
        err = nvs_commit(dest);
        if (err == ESP_OK) err = nvs_set_blob(dest, key, original, bytes);
        if (err == ESP_OK) err = nvs_commit(dest);
        if (err != ESP_OK) goto done;
    }
    target_bytes = bytes;
    err = nvs_get_blob(dest, key, check, &target_bytes);
    if (err != ESP_OK) goto done;
    if (target_bytes != bytes || memcmp(original, check, bytes)) {
        if (pending) err = ESP_ERR_INVALID_STATE;
        else ESP_LOGW("storage", "Keeping distinct legacy %s", key);
        goto done;
    }
    // Reads may use the verified copy if legacy erase/commit fails. Block
    // writes on that boot until routing is settled, so the copies cannot fork.
    routes[i].legacy = false;
    if (system_mode == SYSTEM_NVS_READONLY) {
        // The old flash contents are preserved. A distinct destination on a
        // subsequent boot belongs to the application and must not be replaced.
        err = pending ? erase_committed(dest, PENDING) : ESP_OK;
        goto done;
    }
    if (!pending) {
        // An identical copy from an older firmware follows the same recovery
        // path if power is lost while retiring its legacy key.
        err = nvs_set_u8(dest, PENDING, 1);
        if (err == ESP_OK) err = nvs_commit(dest);
        if (err != ESP_OK) goto done;
    }
    err = erase_committed(old, key);
    if (err == ESP_OK) err = erase_committed(dest, PENDING);
    if (err == ESP_OK) ESP_LOGI("storage", "Verified migration of %s (%u bytes)", key, (unsigned)bytes);
done:
    free(check);
    free(original);
    nvs_close(old);
    return err;
}

void rover_store_start(void)
{
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); ++i) {
        routes[i].legacy = true;
        for (unsigned attempt = 0; attempt < 2; ++attempt) {
            nvs_handle_t dest;
            esp_err_t err = nvs_open_from_partition(PARTITION, blobs[i].ns, NVS_READWRITE, &dest);
            if (err == ESP_OK) {
                err = migrate_blob(i, dest);
                nvs_close(dest);
            }
            routes[i].write_error = err;
            if (err == ESP_OK) break;
            ESP_LOGW("storage", "%s migration: %s", blobs[i].ns, esp_err_to_name(err));
        }
    }
    nvs_stats_t stats;
    if (nvs_get_stats("nvs", &stats) == ESP_OK)
        ESP_LOGI("storage", "System NVS: %u used, %u available entries",
                 (unsigned)stats.used_entries, (unsigned)stats.available_entries);
}
