#include "gamepad_store.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *const TAG = "pad_store";
static const char partition[] = "rover_cfg", bond_namespace[] = "BTstack";
static nvs_handle_t storage;
static QueueHandle_t jobs;

// Only the BT thread mutates the mirror. Jobs carry independent immutable
// copies, so storage latency never holds a lock needed for an input report.
typedef struct record {
    struct record *next;
    uint32_t tag, size;
    bool erased;
    uint8_t value[];
} record_t;
static record_t *mirror;

typedef struct {
    record_t *records;
    void (*done)(bool);
    uint8_t address[6];
    bool repair_owner;
} store_job_t;

static record_t *make_record(uint32_t tag, const uint8_t *value, uint32_t size, bool erased)
{
    if (size > 65536) return NULL;
    record_t *r = malloc(sizeof(*r) + size);
    if (!r) return NULL;
    r->next = NULL;
    r->tag = tag;
    r->size = size;
    r->erased = erased;
    if (size && value) memcpy(r->value, value, size);
    return r;
}

static void free_records(record_t *r)
{
    while (r) {
        record_t *next = r->next;
        free(r);
        r = next;
    }
}

static record_t **lookup(uint32_t tag)
{
    record_t **entry = &mirror;
    while (*entry && (*entry)->tag != tag) entry = &(*entry)->next;
    return entry;
}

static void replace(record_t *r)
{
    record_t **entry = lookup(r->tag);
    record_t *old = *entry;
    r->next = old ? old->next : NULL;
    *entry = r;
    free(old);
}

int gamepad_store_get(void *unused, uint32_t tag, uint8_t *buffer, uint32_t capacity)
{
    (void)unused;
    record_t *r = *lookup(tag);
    if (!r || r->erased) return 0;
    if (!buffer) return (int)r->size;
    if (r->size > capacity) return 0;
    memcpy(buffer, r->value, r->size);
    return (int)r->size;
}

static int stage(uint32_t tag, const uint8_t *value, uint32_t size, bool erase)
{
    record_t *r = make_record(tag, value, size, erase);
    record_t *copy = make_record(tag, value, size, erase);
    store_job_t job = {.records = copy};
    if (!r || !copy || xQueueSend(jobs, &job, 0) != pdTRUE) {
        free(r);
        free(copy);
        return 1;
    }
    replace(r);
    return 0;
}

int gamepad_store_set(void *unused, uint32_t tag, const uint8_t *value, uint32_t bytes)
{
    (void)unused;
    return stage(tag, value, bytes, false);
}

void gamepad_store_delete(void *unused, uint32_t tag)
{
    (void)unused;
    record_t *r = *lookup(tag);
    if (!r || r->erased) return;
    if (stage(tag, NULL, 0, true) != 0) {
        // BTstack's delete callback has no error return. The next confirmation
        // must still remove this key durably before accepting a controller.
        r->erased = true;
        r->size = 0;
        ESP_LOGW(TAG, "Delayed deletion of a Bluetooth record");
    }
}

bool gamepad_store_confirm(const uint8_t address[6], bool repair_owner, void (*done)(bool))
{
    if (!done) return false;
    store_job_t job = {.done = done, .repair_owner = repair_owner};
    memcpy(job.address, address, sizeof(job.address));
    for (record_t *r = mirror; r; r = r->next) {
        record_t *copy = make_record(r->tag, r->value, r->size, r->erased);
        if (!copy) {
            free_records(job.records);
            return false;
        }
        copy->next = job.records;
        job.records = copy;
    }
    if (xQueueSend(jobs, &job, 0) == pdTRUE) return true;
    free_records(job.records);
    return false;
}

static esp_err_t copy_bond(nvs_handle_t legacy, const char *key)
{
    size_t bytes = 0;
    esp_err_t result = nvs_get_blob(storage, key, NULL, &bytes);
    if (result != ESP_ERR_NVS_NOT_FOUND) return result;
    result = nvs_get_blob(legacy, key, NULL, &bytes);
    if (result != ESP_OK || !bytes) return result;
    uint8_t *value = malloc(bytes);
    if (!value) return ESP_ERR_NO_MEM;
    result = nvs_get_blob(legacy, key, value, &bytes);
    if (result == ESP_OK) result = nvs_set_blob(storage, key, value, bytes);
    free(value);
    return result;
}

static esp_err_t migrate_bonds(void)
{
    uint8_t copied;
    esp_err_t result = nvs_get_u8(storage, "migrated", &copied);
    if (result != ESP_ERR_NVS_NOT_FOUND) return result;

    nvs_handle_t legacy;
    result = nvs_open(bond_namespace, NVS_READONLY, &legacy);
    if (result == ESP_OK) {
        nvs_iterator_t entry = NULL;
        result = nvs_entry_find_in_handle(legacy, NVS_TYPE_BLOB, &entry);
        while (result == ESP_OK) {
            nvs_entry_info_t info;
            esp_err_t copy = nvs_entry_info(entry, &info);
            if (copy == ESP_OK) copy = copy_bond(legacy, info.key);
            if (copy != ESP_OK) {
                nvs_release_iterator(entry);
                nvs_close(legacy);
                return copy;
            }
            result = nvs_entry_next(&entry);
        }
        nvs_release_iterator(entry);
        nvs_close(legacy);
    }
    if (result != ESP_ERR_NVS_NOT_FOUND) return result;
    result = nvs_set_u8(storage, "migrated", 1);
    return result == ESP_OK ? nvs_commit(storage) : result;
}

static esp_err_t read_mirror(void)
{
    nvs_iterator_t entry = NULL;
    esp_err_t err = nvs_entry_find_in_handle(storage, NVS_TYPE_BLOB, &entry);
    if (err == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
    while (err == ESP_OK) {
        nvs_entry_info_t info;
        err = nvs_entry_info(entry, &info);
        if (err != ESP_OK) break;
        if (strlen(info.key) == 8 && strspn(info.key, "0123456789ABCDEF") == 8) {
            size_t size = 0;
            err = nvs_get_blob(storage, info.key, NULL, &size);
            if (err != ESP_OK) break;
            if (size > 65536) { err = ESP_ERR_INVALID_SIZE; break; }
            uint32_t tag = (uint32_t)strtoul(info.key, NULL, 16);
            record_t *r = make_record(tag, NULL, size, false);
            if (!r) { err = ESP_ERR_NO_MEM; break; }
            err = nvs_get_blob(storage, info.key, r->value, &size);
            if (err != ESP_OK || size != r->size) {
                free(r);
                if (err == ESP_OK) err = ESP_ERR_INVALID_SIZE;
                break;
            }
            replace(r);
        }
        err = nvs_entry_next(&entry);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            nvs_release_iterator(entry);
            return ESP_OK;
        }
    }
    nvs_release_iterator(entry);
    return err;
}

static esp_err_t write_blob(nvs_handle_t handle, const char *key, const uint8_t *value,
                            size_t size, uint8_t *check)
{
    esp_err_t err = nvs_set_blob(handle, key, value, size);
    if (err == ESP_OK) err = nvs_commit(handle);
    if (err == ESP_OK) {
        size_t bytes = size;
        err = nvs_get_blob(handle, key, check, &bytes);
        if (err == ESP_OK && (bytes != size || memcmp(check, value, size) != 0)) err = ESP_FAIL;
    }
    return err;
}

// Reuse verified values, especially on ordinary reconnect.
static esp_err_t sync_blob(nvs_handle_t handle, const char *key, const uint8_t *value,
                           size_t size, bool erase)
{
    size_t bytes = 0;
    esp_err_t err = nvs_get_blob(handle, key, NULL, &bytes);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) return err;
    if (erase) {
        if (err == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
        err = nvs_erase_key(handle, key);
        if (err == ESP_OK) err = nvs_commit(handle);
        if (err != ESP_OK) return err;
        err = nvs_get_blob(handle, key, NULL, &bytes);
        return err == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : err == ESP_OK ? ESP_FAIL : err;
    }
    uint8_t *check = malloc(size ? size : 1);
    if (!check) return ESP_ERR_NO_MEM;
    if (err == ESP_OK && bytes == size) {
        err = nvs_get_blob(handle, key, check, &bytes);
        if (err != ESP_OK || (bytes == size && memcmp(check, value, size) == 0)) {
            free(check);
            return err;
        }
    }
    err = write_blob(handle, key, value, size, check);
    free(check);
    return err;
}

static esp_err_t sync_records(const record_t *records)
{
    for (const record_t *r = records; r; r = r->next) {
        char key[9];
        snprintf(key, sizeof(key), "%08lX", (unsigned long)r->tag);
        esp_err_t err = sync_blob(storage, key, r->value, r->size, r->erased);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

esp_err_t gamepad_store_read_owner(nvs_handle_t owner, uint8_t address[6])
{
    size_t size = 6;
    esp_err_t err = nvs_get_blob(owner, "address", address, &size);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        // Some IDF lookups report NOT_FOUND for a key of a different type.
        // Legacy fallback is allowed only if the key is really absent.
        nvs_type_t type;
        err = nvs_find_key(owner, "address", &type);
        if (err == ESP_OK) err = type == NVS_TYPE_BLOB ? ESP_ERR_INVALID_SIZE : ESP_ERR_NVS_TYPE_MISMATCH;
    }
    return err == ESP_OK && size != 6 ? ESP_ERR_INVALID_SIZE : err;
}

static esp_err_t confirm_owner(const uint8_t address[6], bool repair)
{
    nvs_handle_t owner;
    esp_err_t err = nvs_open_from_partition(partition, "rover_pad", NVS_READWRITE, &owner);
    if (err != ESP_OK) return err;
    uint8_t previous[6] = {0};
    err = nvs_commit(owner);
    if (err == ESP_OK) err = gamepad_store_read_owner(owner, previous);
    bool had_owner = err == ESP_OK;
    if (repair && (err == ESP_ERR_INVALID_SIZE || err == ESP_ERR_NVS_INVALID_LENGTH ||
                   err == ESP_ERR_NVS_TYPE_MISMATCH)) {
        uint8_t check[sizeof(previous)];
        err = write_blob(owner, "address", address, sizeof(previous), check);
        if (err != ESP_OK) {
            // An invalid record prevents legacy fallback if verification failed
            // after NVS accepted the new value.
            const uint8_t invalid = 0;
            esp_err_t restore = write_blob(owner, "address", &invalid, sizeof(invalid), check);
            if (restore != ESP_OK) ESP_LOGE(TAG, "Could not invalidate failed repair: %s", esp_err_to_name(restore));
        }
    } else if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) {
        err = sync_blob(owner, "address", address, sizeof(previous), false);
        if (err != ESP_OK) {
            // A write can land before commit or verification reports an error.
            // Restore the last accepted owner before reporting the attempt failed.
            esp_err_t restore = sync_blob(owner, "address", previous, sizeof(previous), !had_owner);
            if (restore != ESP_OK) ESP_LOGE(TAG, "Could not restore previous binding: %s", esp_err_to_name(restore));
        }
    }
    nvs_close(owner);
    return err;
}

static void process_job(store_job_t *job, bool *write_failed)
{
    esp_err_t err = job->done ? nvs_commit(storage) : ESP_OK;
    if (err == ESP_OK) err = sync_records(job->records);
    free_records(job->records);
    if (job->done) {
        if (*write_failed && err == ESP_OK) err = ESP_FAIL;
        *write_failed = false;
        if (err == ESP_OK) err = confirm_owner(job->address, job->repair_owner);
        job->done(err == ESP_OK);
    } else if (err != ESP_OK) {
        *write_failed = true;
    }
    if (err != ESP_OK) ESP_LOGE(TAG, "Bluetooth storage verification failed: %s", esp_err_to_name(err));
}

static void store_worker(void *unused)
{
    (void)unused;
    bool write_failed = false;
    store_job_t job;
    while (xQueueReceive(jobs, &job, portMAX_DELAY) == pdTRUE) process_job(&job, &write_failed);
    vTaskDelete(NULL);
}

bool gamepad_store_start(void)
{
    esp_err_t err = nvs_open_from_partition(partition, bond_namespace, NVS_READWRITE, &storage);
    if (err != ESP_OK) return false;
    err = migrate_bonds();
    if (err == ESP_OK) err = read_mirror();
    if (err == ESP_OK) {
        jobs = xQueueCreate(24, sizeof(store_job_t));
        // NVS requires an internal stack when flash operations disable cache.
        if (jobs && xTaskCreate(store_worker, "pad_store", 3584, NULL, 3, NULL) == pdPASS) return true;
        if (jobs) vQueueDelete(jobs);
        err = ESP_ERR_NO_MEM;
    }
    free_records(mirror);
    mirror = NULL;
    nvs_close(storage);
    ESP_LOGE(TAG, "Could not initialize Bluetooth storage: %s", esp_err_to_name(err));
    return false;
}
