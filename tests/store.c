#include "rover_store.h"
#include "control_sdk.h"
#include <stdio.h>
#include <string.h>

enum { OLD_MAP, NEW_MAP, OLD_CHAT, NEW_CHAT, SLOTS };
typedef struct { bool exists; unsigned char marker; char blob[24]; } slot_t;
static slot_t flash[SLOTS], live[SLOTS], snapshots[32][SLOTS];
static unsigned snapshots_used, sequence, fail_at;
static bool immediate, trace, fail_after, fail_reads, bad_verification;

static void snapshot(void)
{
    if (!trace) return;
    assert(snapshots_used < 32);
    memcpy(snapshots[snapshots_used++], flash, sizeof(flash));
}

static bool fault(int slot)
{
    return slot <= NEW_MAP && ++sequence == fail_at;
}

static int slot_id(const char *ns, bool target)
{
    assert(!strcmp(ns, "rover_map") || !strcmp(ns, "rover_memory"));
    return (!strcmp(ns, "rover_map") ? OLD_MAP : OLD_CHAT) + target;
}

esp_err_t nvs_open_from_partition(const char *partition, const char *ns, int mode, nvs_handle_t *out)
{
    assert(!strcmp(partition, "nvs") || !strcmp(partition, "rover_cfg"));
    int slot = slot_id(ns, !strcmp(partition, "rover_cfg"));
    if (fault(slot)) return ESP_FAIL;
    if (!live[slot].exists && mode == NVS_READONLY) return ESP_ERR_NVS_NOT_FOUND;
    live[slot].exists = flash[slot].exists = true;
    *out = slot + 1;
    return ESP_OK;
}

esp_err_t nvs_open(const char *ns, int mode, nvs_handle_t *out)
{
    return nvs_open_from_partition("nvs", ns, mode, out);
}

void nvs_close(nvs_handle_t h) { assert(h > 0 && h <= SLOTS); }

esp_err_t nvs_get_stats(const char *partition, nvs_stats_t *stats)
{
    assert(!strcmp(partition, "nvs"));
    *stats = (nvs_stats_t){0};
    return ESP_OK;
}

static void check_key(int slot, const char *key)
{
    assert(!strcmp(key, slot <= NEW_MAP ? "grid" : "dialog"));
}

esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *out, size_t *size)
{
    int s = h - 1;
    check_key(s, key);
    if (fault(s) || (fail_reads && s == OLD_MAP)) return ESP_FAIL;
    if (!live[s].blob[0]) return ESP_ERR_NVS_NOT_FOUND;
    size_t used = strlen(live[s].blob) + 1;
    if (out) {
        assert(*size >= used);
        memcpy(out, live[s].blob, used);
    }
    *size = used;
    return ESP_OK;
}

esp_err_t nvs_get_u8(nvs_handle_t h, const char *key, uint8_t *out)
{
    assert(!strcmp(key, "copy_pending"));
    if (fault(h - 1)) return ESP_FAIL;
    *out = live[h - 1].marker;
    return *out ? ESP_OK : ESP_ERR_NVS_NOT_FOUND;
}

static esp_err_t changed(int slot, bool failure, bool commit)
{
    if (immediate || commit) flash[slot] = live[slot];
    snapshot();
    return failure ? ESP_FAIL : ESP_OK;
}

esp_err_t nvs_set_u8(nvs_handle_t h, const char *key, uint8_t value)
{
    int s = h - 1;
    assert(!strcmp(key, "copy_pending"));
    bool failure = fault(s);
    if (failure && !fail_after) return ESP_FAIL;
    live[s].marker = value;
    return changed(s, failure, false);
}

esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *data, size_t bytes)
{
    int s = h - 1;
    check_key(s, key);
    assert(bytes && bytes <= sizeof(live[s].blob));
    bool failure = fault(s);
    if (failure && !fail_after) return ESP_FAIL;
    memcpy(live[s].blob, data, bytes);
    if (bad_verification && s == NEW_MAP) live[s].blob[0] = '!';
    return changed(s, failure, false);
}

esp_err_t nvs_erase_key(nvs_handle_t h, const char *key)
{
    int s = h - 1;
    bool failure = fault(s);
    if (failure && !fail_after) return ESP_FAIL;
    if (!strcmp(key, "copy_pending")) {
        if (!live[s].marker) return ESP_ERR_NVS_NOT_FOUND;
        live[s].marker = 0;
    } else {
        check_key(s, key);
        if (!live[s].blob[0]) return ESP_ERR_NVS_NOT_FOUND;
        live[s].blob[0] = 0;
    }
    return changed(s, failure, false);
}

esp_err_t nvs_commit(nvs_handle_t h)
{
    int s = h - 1;
    bool failure = fault(s);
    if (failure && !fail_after) return ESP_FAIL;
    return changed(s, failure, true);
}

static void boot(void)
{
    memcpy(live, flash, sizeof(live));
    sequence = 0;
    rover_store_start();
}

static void setup(void)
{
    memset(flash, 0, sizeof(flash));
    flash[OLD_MAP] = (slot_t){.exists = true, .blob = "original grid"};
    flash[OLD_CHAT] = (slot_t){.exists = true, .blob = "original conversation"};
    fail_at = 0;
    fail_reads = bad_verification = false;
}

static void migrated(void)
{
    assert(!strcmp(flash[NEW_MAP].blob, "original grid"));
    assert(!strcmp(flash[NEW_CHAT].blob, "original conversation"));
    assert(!flash[OLD_MAP].blob[0] && !flash[OLD_CHAT].blob[0]);
    assert(!flash[NEW_MAP].marker && !flash[NEW_CHAT].marker);
    nvs_handle_t h;
    assert(rover_store_open(STORE_MAP, NVS_READWRITE, &h) == ESP_OK && h == NEW_MAP + 1);
}

static void source_data(bool equal_target)
{
    setup();
    if (equal_target) flash[NEW_MAP] = flash[OLD_MAP];
}

static void interrupted(bool equal_target)
{
    source_data(equal_target);
    snapshots_used = 0;
    trace = true;
    snapshot();
    boot();
    unsigned operations = sequence;
    trace = false;
    migrated();
    for (unsigned i = 0; i < snapshots_used; ++i) {
        memcpy(flash, snapshots[i], sizeof(flash));
        boot();
        migrated();
    }
    for (int after = 0; after != 2; ++after) {
        for (unsigned call = 1; call <= operations; ++call) {
            source_data(equal_target);
            fail_at = call;
            fail_after = after;
            boot();
            fail_at = 0;
            migrated();
            boot();
            migrated();
        }
    }
    printf("PASS %s target, %s writes: %u power-loss snapshots and %u injected I/O failures\n",
           equal_target ? "matching" : "empty", immediate ? "immediate" : "buffered", snapshots_used, 2 * operations);
}

static void read_only_recovery(void)
{
    setup();
    rover_store_set_system_mode(SYSTEM_NVS_READONLY);
    boot();
    nvs_handle_t h;
    assert(rover_store_open(STORE_MAP, NVS_READWRITE, &h) == ESP_OK && h == NEW_MAP + 1);
    assert(!strcmp(flash[NEW_MAP].blob, "original grid") && !strcmp(flash[OLD_MAP].blob, "original grid"));
    assert(!strcmp(flash[NEW_CHAT].blob, "original conversation") &&
           !strcmp(flash[OLD_CHAT].blob, "original conversation"));
    strcpy(flash[NEW_MAP].blob, "last saved map");
    boot();
    assert(!strcmp(flash[NEW_MAP].blob, "last saved map"));
    rover_store_set_system_mode(SYSTEM_NVS_UNAVAILABLE);
    boot();
    assert(rover_store_open(STORE_MAP, NVS_READWRITE, &h) == ESP_OK);
    flash[NEW_MAP] = (slot_t){0};
    boot();
    assert(rover_store_open(STORE_MAP, NVS_READWRITE, &h) == ESP_ERR_INVALID_STATE);
    puts("PASS read-only system NVS, retained legacy records and unavailable-source handling");
}

int main(void)
{
    interrupted(false);
    interrupted(true);
    immediate = true;
    interrupted(false);
    interrupted(true);

    nvs_handle_t h;
    setup();
    fail_reads = true;
    boot();
    assert(rover_store_open(STORE_MAP, NVS_READWRITE, &h) == ESP_FAIL);
    assert(rover_store_open(STORE_MAP, NVS_READONLY, &h) == ESP_OK && h == OLD_MAP + 1);
    fail_reads = false;
    bad_verification = true;
    boot();
    assert(rover_store_open(STORE_MAP, NVS_READWRITE, &h) == ESP_ERR_INVALID_STATE);
    assert(!strcmp(flash[OLD_MAP].blob, "original grid") && flash[NEW_MAP].marker);
    bad_verification = false;
    boot();
    migrated();

    setup();
    flash[NEW_MAP] = (slot_t){.exists = true, .blob = "distinct grid"};
    boot();
    assert(!strcmp(flash[NEW_MAP].blob, "distinct grid"));
    assert(!strcmp(flash[OLD_MAP].blob, "original grid"));
    assert(rover_store_open(STORE_MAP, NVS_READWRITE, &h) == ESP_OK && h == NEW_MAP + 1);
    assert(rover_store_open((rover_data_t)99, NVS_READWRITE, &h) == ESP_ERR_INVALID_ARG);
    puts("PASS persistent read errors, bad readback recovery, and distinct pre-existing copies");
    read_only_recovery();
}
