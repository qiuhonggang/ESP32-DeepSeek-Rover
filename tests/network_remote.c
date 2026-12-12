#include "network_config.h"
#include "cJSON.h"
#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    int method;
    void *sess_ctx;
    void (*free_ctx)(void *);
} httpd_req_t;
typedef struct { int type; size_t len; bool final; uint8_t *payload; } httpd_ws_frame_t;
enum { HTTP_GET, HTTPD_WS_TYPE_TEXT = 1 };

robot_config_t robot_config = {.console_key = "test-key"};
static unsigned applied;
static int released;
static char response[180];
static const char *origin = "http://xiaozhi.local";
static const char *frame_data;

static int control_stop_epoch(void) { return 4; }
int64_t esp_timer_get_time(void) { return 1000000; }
static void control_web_release(int session, int epoch) { assert(epoch == 4); released = session; }
static int get_int(const cJSON *json, const char *key, int fallback)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(json, key);
    return cJSON_IsNumber(item) ? item->valueint : fallback;
}
static const char *get_text(const cJSON *json, const char *key)
{
    return cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(json, key));
}
static bool control(const cJSON *json) { assert(get_text(json, "cmd")); ++applied; return true; }
action_t action_from_name(const char *name) { return name && !strcmp(name, "move_backward") ? BACK : FORWARD; }
static const char *remote_rejection(action_t action, bool keep)
{
    (void)action; (void)keep;
    return "remote_unavailable";
}
static bool json_structure_allowed(const char *body, size_t size) { return body && size >= 2; }
static esp_err_t httpd_req_get_hdr_value_str(httpd_req_t *req, const char *name, char *out, size_t size)
{
    (void)req;
    const char *value = !strcmp(name, "Host") ? "xiaozhi.local" : origin;
    if (!value || strlen(value) >= size) return ESP_FAIL;
    strcpy(out, value);
    return ESP_OK;
}
static esp_err_t httpd_ws_recv_frame(httpd_req_t *req, httpd_ws_frame_t *frame, size_t max)
{
    (void)req;
    frame->final = true;
    frame->type = HTTPD_WS_TYPE_TEXT;
    frame->len = strlen(frame_data);
    if (max) {
        assert(max == frame->len);
        memcpy(frame->payload, frame_data, frame->len);
    }
    return ESP_OK;
}
static esp_err_t httpd_ws_send_frame(httpd_req_t *req, httpd_ws_frame_t *frame)
{
    (void)req;
    assert(frame->type == HTTPD_WS_TYPE_TEXT && frame->len < sizeof(response));
    memcpy(response, frame->payload, frame->len);
    response[frame->len] = 0;
    return ESP_OK;
}

#include "network_remote.inc"

static void frame(httpd_req_t *req, const char *cmd, int session, const char *key, const char *error)
{
    char payload[200];
    snprintf(payload, sizeof(payload), "{\"cmd\":\"%s\",\"session\":%d,\"seq\":1,"
             "\"epoch\":4,\"key\":\"%s\",\"action\":\"move_backward\"}", cmd, session, key);
    frame_data = payload;
    assert(remote_socket_handler(req) == ESP_OK);
    cJSON *reply = cJSON_Parse(response);
    assert(reply && !strcmp(get_text(reply, "error"), error));
    cJSON_Delete(reply);
}

int main(void)
{
    httpd_req_t a = {.method = HTTP_GET + 1}, b = a;
    assert(remote_same_origin(&a) == ESP_OK);
    origin = "http://xiaozhi.local.other";
    assert(remote_same_origin(&a) == ESP_FAIL);
    frame(&a, "remote_start", 100, "wrong", "remote_auth");
    assert(!applied && !a.sess_ctx);
    frame(&a, "remote_sync", 0, "test-key", "");
    frame(&a, "remote_start", 100, "test-key", "");
    frame(&b, "remote_keep", 100, "test-key", "remote_unavailable");
    frame(&a, "remote_keep", 101, "test-key", "remote_unavailable");
    assert(applied == 1 && !b.sess_ctx);
    frame(&a, "remote_keep", 100, "test-key", "");
    assert(applied == 2);
    a.free_ctx(a.sess_ctx);
    assert(released == 100);

    char oversized[257];
    memset(oversized, ' ', sizeof(oversized) - 1);
    oversized[256] = 0;
    frame_data = oversized;
    assert(remote_socket_handler(&b) == ESP_FAIL);
    puts("PASS WebSocket origin, authentication, session ownership, close-stop and frame size");
    return 0;
}
