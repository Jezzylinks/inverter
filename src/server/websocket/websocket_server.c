/**
 * @file websocket_server.c
 * @brief WebSocket server for real-time status updates
 */

#include "server/websocket/websocket_server.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "esp_err.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "lwip/sockets.h"
#include "cJSON.h"

#include "wifi/wifi_events.h"
#include "wifi/wifi_monitor.h"
#include "security/security.h"
#include "system/system_state.h"
#include "inverter/inverter_power_status.h"

static const char *TAG = "WS_SERVER";

#define WS_MAX_CLIENTS 4
#define WS_MAX_COMMAND_BYTES 512U
/* Consecutive updates skipped because a client's socket had no send space.
 * Device status is published about once a second. */
#define WS_MAX_STALLED_FRAMES 10U
#define WS_MAX_CONTROL_PAYLOAD 125U

/*----------------------------------------------------------
 * Client tracking
 *---------------------------------------------------------*/
typedef struct
{
    httpd_handle_t server;
    int fd;
    bool active;
    bool authenticated;
    bool subscribed;
    bool tx_pending;
    uint8_t tx_stalls;
    /* Changes every time the slot is reused. lwIP reuses descriptor numbers,
     * so (server, fd) alone cannot identify the session a frame was queued for. */
    uint32_t generation;
} ws_client_t;

static ws_client_t s_clients[WS_MAX_CLIENTS];
/* Created on first init and never deleted: broadcasters on other tasks and
 * HTTPD close callbacks may still be using it while the server is torn down. */
static SemaphoreHandle_t s_mutex = NULL;
static bool s_initialized = false;
static uint32_t s_next_generation;
extern system_state_t sys_state;

/*----------------------------------------------------------
 * Find or allocate client slot
 *---------------------------------------------------------*/
static int ws_find_client(httpd_handle_t server, int fd)
{
    for (int i = 0; i < WS_MAX_CLIENTS; i++)
    {
        if (s_clients[i].active && s_clients[i].server == server && s_clients[i].fd == fd)
        {
            return i;
        }
    }
    return -1;
}

static int ws_alloc_client(httpd_handle_t server, int fd)
{
    for (int i = 0; i < WS_MAX_CLIENTS; i++)
    {
        if (!s_clients[i].active)
        {
            s_clients[i].server = server;
            s_clients[i].fd = fd;
            s_clients[i].active = true;
            s_clients[i].authenticated = !sys_state.security.enabled;
            s_clients[i].subscribed = false;
            s_clients[i].tx_pending = false;
            s_clients[i].tx_stalls = 0U;
            s_clients[i].generation = ++s_next_generation;
            return i;
        }
    }

    return -1;
}

static void ws_remove_client(httpd_handle_t server, int fd)
{
    int idx = ws_find_client(server, fd);
    if (idx >= 0)
    {
        s_clients[idx].active = false;
        s_clients[idx].server = NULL;
        s_clients[idx].fd = -1;
        s_clients[idx].authenticated = false;
        s_clients[idx].subscribed = false;
        s_clients[idx].tx_pending = false;
        s_clients[idx].tx_stalls = 0U;
    }
}

void websocket_server_session_closed(httpd_handle_t server, int fd)
{
    if (fd < 0) {
        return;
    }
    bool was_websocket = false;
    if (server != NULL && s_mutex != NULL) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        was_websocket = ws_find_client(server, fd) >= 0;
        ws_remove_client(server, fd);
        xSemaphoreGive(s_mutex);
    }
    /* This is the HTTPD close_fn. When one is configured, HTTPD does NOT call
     * close() itself, so every path through this function must close the
     * socket or lwIP's socket table fills and no new client can be served. */
    (void)close(fd);
    if (was_websocket) {
        ESP_LOGI(TAG, "Session cleanup completed for fd %d", fd);
    }
}

static cJSON *status_json_create(const wifi_status_t *status)
{
    if (status == NULL) {
        return NULL;
    }

    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }
    cJSON_AddStringToObject(root, "type", "status");

    const char *state_str = "unknown";
    switch (status->state)
    {
    case WIFI_STATE_CONNECTED:
        state_str = "connected";
        break;
    case WIFI_STATE_CONNECTING:
        state_str = "connecting";
        break;
    case WIFI_STATE_DISCONNECTED:
        state_str = "disconnected";
        break;
    case WIFI_STATE_FAILED:
        state_str = "failed";
        break;
    case WIFI_STATE_RECONNECTING:
        state_str = "reconnecting";
        break;
    case WIFI_STATE_IDLE:
        state_str = "idle";
        break;
    default:
        break;
    }

    cJSON_AddStringToObject(root, "state", state_str);
    cJSON_AddBoolToObject(root, "connected", status->connected);
    cJSON_AddBoolToObject(root, "got_ip", status->got_ip);
    cJSON_AddBoolToObject(root, "internet", status->internet_available);
    cJSON_AddNumberToObject(root, "rssi", status->rssi);
    cJSON_AddNumberToObject(root, "retry_count", status->retry_count);

    char ip_str[16];
    snprintf(ip_str, sizeof(ip_str), IPSTR, IP2STR(&status->ip));
    cJSON_AddStringToObject(root, "ip", ip_str);
    return root;
}

typedef struct {
    httpd_handle_t server;
    int fd;
    uint32_t generation;
    size_t payload_len;
    char payload[];
} ws_send_work_t;

/* Caller holds s_mutex. */
static int ws_find_session(httpd_handle_t server, int fd, uint32_t generation)
{
    const int idx = ws_find_client(server, fd);
    return (idx >= 0 && s_clients[idx].generation == generation) ? idx : -1;
}

/* True when lwIP can take a small frame now. A departed phone stops
 * acknowledging, its send buffer fills, and a blocking send would then stall
 * the single HTTPD task (and every HTTP request) for send_wait_timeout. */
static bool ws_socket_writable(int fd)
{
    fd_set write_set;
    FD_ZERO(&write_set);
    FD_SET(fd, &write_set);
    struct timeval no_wait = { .tv_sec = 0, .tv_usec = 0 };
    return select(fd + 1, NULL, &write_set, NULL, &no_wait) > 0;
}

/* httpd_ws_send_frame_async() performs the socket write synchronously. It must
 * run in the HTTPD task, not in Wi-Fi/event/telemetry callback context. Queue a
 * private payload copy so the caller can release its JSON immediately. */
static void ws_send_work(void *arg)
{
    ws_send_work_t *work = (ws_send_work_t *)arg;
    if (work == NULL) {
        return;
    }

    /* Sessions are only closed on this (HTTPD) task, so a session that is
     * still current here cannot disappear before the send below. */
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    const bool current =
        ws_find_session(work->server, work->fd, work->generation) >= 0;
    xSemaphoreGive(s_mutex);
    if (!current) {
        free(work);
        return;
    }

    const bool writable = ws_socket_writable(work->fd);
    esp_err_t err = ESP_OK;
    if (writable) {
        httpd_ws_frame_t frame = {
            .final = true,
            .fragmented = false,
            .type = HTTPD_WS_TYPE_TEXT,
            .payload = (uint8_t *)work->payload,
            .len = work->payload_len,
        };
        err = httpd_ws_send_frame_async(work->server, work->fd, &frame);
    }

    bool close_session = false;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    const int idx = ws_find_session(work->server, work->fd, work->generation);
    if (idx >= 0) {
        s_clients[idx].tx_pending = false;
        if (err != ESP_OK) {
            /* Part of the frame may already be on the wire, so the stream
             * cannot be resumed. */
            close_session = true;
        } else if (writable) {
            s_clients[idx].tx_stalls = 0U;
        } else if (++s_clients[idx].tx_stalls >= WS_MAX_STALLED_FRAMES) {
            close_session = true;
        }
        if (close_session) {
            ws_remove_client(work->server, work->fd);
        }
    }
    xSemaphoreGive(s_mutex);

    if (close_session) {
        ESP_LOGW(TAG, "Stale session detected: fd %d (%s), closing", work->fd,
                 err != ESP_OK ? esp_err_to_name(err) : "not accepting data");
        (void)httpd_sess_trigger_close(work->server, work->fd);
    }
    free(work);
}

static void websocket_broadcast_json(cJSON *root, bool require_subscription)
{
    typedef struct {
        httpd_handle_t server;
        int fd;
        uint32_t generation;
    } ws_target_t;
    ws_target_t targets[WS_MAX_CLIENTS] = {0};
    size_t target_count = 0U;

    if (!s_initialized || root == NULL) {
        cJSON_Delete(root);
        return;
    }
    char *json_str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (json_str == NULL) {
        return;
    }
    const size_t json_len = strlen(json_str);

    /* Reserve at most one queued frame per client. This coalesces telemetry
     * while a slow client is backpressured instead of filling HTTPD's work
     * queue with obsolete status snapshots. The lock is held across
     * httpd_queue_work() (which does not wait for the send) so that
     * websocket_server_unregister() cannot return, and the server be stopped
     * and freed, while a queue operation is using its handle. */
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    for (int i = 0; i < WS_MAX_CLIENTS; ++i) {
        if (!s_clients[i].active || !s_clients[i].authenticated ||
            (require_subscription && !s_clients[i].subscribed) ||
            s_clients[i].tx_pending || s_clients[i].server == NULL ||
            s_clients[i].fd < 0) {
            continue;
        }
        targets[target_count].server = s_clients[i].server;
        targets[target_count].fd = s_clients[i].fd;
        targets[target_count].generation = s_clients[i].generation;
        target_count++;
    }

    for (size_t i = 0U; i < target_count; ++i) {
        ws_send_work_t *work = malloc(sizeof(*work) + json_len + 1U);
        if (work == NULL) {
            ESP_LOGW(TAG, "Unable to allocate queued WS payload (%u bytes)",
                     (unsigned)json_len);
            continue;
        }
        work->server = targets[i].server;
        work->fd = targets[i].fd;
        work->generation = targets[i].generation;
        work->payload_len = json_len;
        memcpy(work->payload, json_str, json_len + 1U);

        const int idx = ws_find_session(work->server, work->fd, work->generation);
        const esp_err_t queue_err =
            httpd_queue_work(work->server, ws_send_work, work);
        if (queue_err != ESP_OK) {
            ESP_LOGW(TAG, "Unable to queue WS frame for fd %d: %s",
                     targets[i].fd, esp_err_to_name(queue_err));
            free(work);
        } else if (idx >= 0) {
            s_clients[idx].tx_pending = true;
        }
    }
    xSemaphoreGive(s_mutex);
    free(json_str);
}

/*----------------------------------------------------------
 * Broadcast status to authenticated subscribers.
 *---------------------------------------------------------*/
void websocket_broadcast_status(const wifi_status_t *status)
{
    websocket_broadcast_json(status_json_create(status), true);
}

void websocket_broadcast_device_status(void)
{
    extern SemaphoreHandle_t sys_state_mutex;
    system_state_t snapshot = {0};
    if (sys_state_mutex != NULL) {
        xSemaphoreTake(sys_state_mutex, portMAX_DELAY);
        memcpy(&snapshot, &sys_state, sizeof(snapshot));
        xSemaphoreGive(sys_state_mutex);
    } else {
        memcpy(&snapshot, &sys_state, sizeof(snapshot));
    }

    cJSON *root = cJSON_CreateObject();
    cJSON *data = cJSON_CreateObject();
    if (root == NULL || data == NULL) {
        cJSON_Delete(root);
        cJSON_Delete(data);
        return;
    }
    const bool valid = snapshot.adc_data_valid;
    cJSON_AddStringToObject(root, "type", "device");
    cJSON_AddStringToObject(root, "event", "status");
    cJSON_AddStringToObject(data, "inverter_state",
                            snapshot.inverter.inverter_state == INVERTER_ON ? "on" :
                            snapshot.inverter.inverter_state == INVERTER_STARTING ? "starting" :
                            snapshot.inverter.inverter_state == INVERTER_STANDBY ? "standby" :
                            snapshot.inverter.inverter_state == INVERTER_FAULT ? "fault" : "off");
    cJSON_AddBoolToObject(data, "inverter_active", snapshot.inverter.inverter_active);
    cJSON_AddBoolToObject(data, "output_enabled", snapshot.output_enabled);
    inverter_power_status_t power_status = {0};
    inverter_power_status_from_snapshot(&snapshot, &power_status);
    cJSON *power = cJSON_CreateObject();
    if (power != NULL) {
        cJSON_AddBoolToObject(power, "relay_commanded", power_status.relay_commanded);
        cJSON_AddBoolToObject(power, "physical_feedback_supported", power_status.physical_feedback_supported);
        cJSON_AddBoolToObject(power, "physical_feedback_active", power_status.physical_feedback_active);
        cJSON_AddBoolToObject(power, "physical_feedback_mocked", power_status.physical_feedback_mocked);
        cJSON_AddBoolToObject(power, "interlocks_ready", power_status.interlocks_ready);
        cJSON_AddStringToObject(power, "interlock_reason", power_status.interlock_reason);
        cJSON_AddItemToObject(data, "power_control", power);
    }
    cJSON_AddNumberToObject(data, "operating_mode", snapshot.inverter.operating_mode);
    cJSON_AddNullToObject(data, "load_percentage");
    cJSON_AddBoolToObject(data, "load_percentage_available", false);
    cJSON_AddNumberToObject(data, "fault_flags", (double)snapshot.error.error_flags);
    if (valid) {
        cJSON_AddNumberToObject(data, "battery_voltage", snapshot.inverter.battery.voltage);
        cJSON_AddNumberToObject(data, "battery_soc",
                                snapshot.inverter.battery.battery_soc);
        cJSON_AddBoolToObject(data, "battery_soc_estimated", true);
        cJSON_AddNumberToObject(data, "output_voltage", snapshot.inverter.output_voltage);
    } else {
        cJSON_AddNullToObject(data, "battery_voltage");
        cJSON_AddNullToObject(data, "battery_soc");
        cJSON_AddNullToObject(data, "output_voltage");
        cJSON_AddBoolToObject(data, "battery_soc_estimated", true);
    }
    /* No current, frequency, solar, or load sensors are configured in this
     * production hardware profile. Do not publish default struct values as
     * telemetry just because unrelated ADC channels are healthy. */
    cJSON_AddNullToObject(data, "output_current");
    cJSON_AddBoolToObject(data, "output_current_available", false);
    cJSON_AddNullToObject(data, "output_frequency");
    cJSON_AddBoolToObject(data, "output_frequency_available", false);
    cJSON_AddNullToObject(data, "solar_voltage");
    cJSON_AddNullToObject(data, "solar_current");
    cJSON_AddBoolToObject(data, "solar_available", false);
    cJSON_AddBoolToObject(data, "telemetry_valid", valid);
    /* Battery condition flags let the dashboard update its charging/low state
     * and notifications live without waiting for the next HTTP poll. */
    cJSON_AddBoolToObject(data, "battery_charging", snapshot.battery_charging);
    cJSON_AddBoolToObject(data, "battery_low",
                          snapshot.inverter.battery.is_low || snapshot.low_battery);
    cJSON_AddBoolToObject(data, "battery_critical", snapshot.inverter.battery.is_critical);
    cJSON_AddNumberToObject(data, "uptime_seconds",
                            (double)(esp_timer_get_time() / 1000000ULL));
    cJSON_AddItemToObject(root, "data", data);
    websocket_broadcast_json(root, true);
}


void websocket_broadcast_predictive_status(const predictive_result_t *result)
{
    if (result == NULL) {
        return;
    }

    cJSON *root = cJSON_CreateObject();
    cJSON *data = cJSON_CreateObject();
    if (root == NULL || data == NULL) {
        cJSON_Delete(root);
        cJSON_Delete(data);
        return;
    }

    const char *level =
        result->level == PREDICTIVE_LEVEL_CRITICAL ? "critical" :
        result->level == PREDICTIVE_LEVEL_WARNING ? "warning" :
        result->level == PREDICTIVE_LEVEL_NOTICE ? "notice" : "normal";

    cJSON_AddStringToObject(root, "type", "predictive");
    cJSON_AddStringToObject(root, "event", "status");
    cJSON_AddStringToObject(data, "level", level);
    cJSON_AddNumberToObject(data, "flags", (double)result->flags);
    cJSON_AddNumberToObject(data, "valid_samples", result->valid_samples);
    if ((result->flags & PREDICTIVE_FLAG_ADC_INVALID) == 0U) {
        cJSON_AddNumberToObject(data, "battery_voltage_rate_v_per_min",
                                result->battery_voltage_rate_v_per_min);
    } else {
        cJSON_AddNullToObject(data, "battery_voltage_rate_v_per_min");
    }
    /* These inputs are not physically available/calibrated in the current
     * production board profile. Publish null, never synthetic zero readings. */
    cJSON_AddNullToObject(data, "temperature_rate_c_per_min");
    if (result->fan_performance_ratio >= 0.0f) {
        cJSON_AddNumberToObject(data, "fan_performance_ratio",
                                result->fan_performance_ratio);
    } else {
        cJSON_AddNullToObject(data, "fan_performance_ratio");
    }
    cJSON_AddNullToObject(data, "load_percent");
    cJSON_AddBoolToObject(data, "battery_eta_valid",
                          result->battery_eta_valid);
    if (result->battery_eta_valid) {
        cJSON_AddNumberToObject(data, "battery_eta_seconds",
                                result->battery_eta_seconds);
    } else {
        cJSON_AddNullToObject(data, "battery_eta_seconds");
    }
    cJSON_AddItemToObject(root, "data", data);
    websocket_broadcast_json(root, true);
}

void websocket_broadcast_ota_status(const char *state, int progress_percent,
                                    const char *available_version,
                                    const char *error_detail)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *data = cJSON_CreateObject();
    if (root == NULL || data == NULL) {
        cJSON_Delete(root);
        cJSON_Delete(data);
        return;
    }
    cJSON_AddStringToObject(root, "type", "ota");
    cJSON_AddStringToObject(root, "event", "status");
    cJSON_AddStringToObject(data, "state", state ? state : "unknown");
    cJSON_AddNumberToObject(data, "progress_percent", progress_percent);
    cJSON_AddStringToObject(data, "available_version",
                            available_version ? available_version : "");
    cJSON_AddStringToObject(data, "error", error_detail ? error_detail : "");
    cJSON_AddItemToObject(root, "data", data);
    websocket_broadcast_json(root, true);
}

/*----------------------------------------------------------
 * Status callback from wifi_events
 *---------------------------------------------------------*/
static void ws_status_callback(const wifi_status_t *status)
{
    websocket_broadcast_status(status);
}

/*----------------------------------------------------------
 * WebSocket handler
 *---------------------------------------------------------*/
static bool ws_verify_pin_text(const char *pin_text)
{
    if (pin_text == NULL || strlen(pin_text) != SECURITY_PIN_LEN) {
        return false;
    }
    uint8_t pin[SECURITY_PIN_LEN] = {0};
    for (size_t i = 0U; i < SECURITY_PIN_LEN; ++i) {
        if (pin_text[i] < '0' || pin_text[i] > '9') {
            memset(pin, 0, sizeof(pin));
            return false;
        }
        pin[i] = (uint8_t)(pin_text[i] - '0');
    }
    const bool valid = security_verify_pin(pin);
    memset(pin, 0, sizeof(pin));
    return valid;
}

static bool ws_authorized(httpd_req_t *req)
{
    if (!sys_state.security.enabled) {
        return true;
    }
    if (httpd_req_get_hdr_value_len(req, "X-Inverter-PIN") != SECURITY_PIN_LEN) {
        return false;
    }
    char pin_text[SECURITY_PIN_LEN + 1U] = {0};
    if (httpd_req_get_hdr_value_str(req, "X-Inverter-PIN", pin_text,
                                    sizeof(pin_text)) != ESP_OK) {
        return false;
    }
    const bool valid = ws_verify_pin_text(pin_text);
    memset(pin_text, 0, sizeof(pin_text));
    return valid;
}

static esp_err_t ws_send_json(httpd_handle_t server, int fd, cJSON *root)
{
    char *payload = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (payload == NULL || server == NULL) {
        free(payload);
        return ESP_ERR_NO_MEM;
    }
    httpd_ws_frame_t frame = {
        .final = true,
        .fragmented = false,
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)payload,
        .len = strlen(payload),
    };
    const esp_err_t err = httpd_ws_send_frame_async(server, fd, &frame);
    free(payload);
    return err;
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET)
    {
        /* ESP-IDF has already sent "101 Switching Protocols" before calling
         * the handler, so no HTTP error can be written here. Returning
         * ESP_FAIL closes the connection.
         *
         * Browsers cannot set X-Inverter-PIN on a WebSocket constructor. A
         * header remains supported for native clients, while browser clients
         * authenticate with the first JSON message after this handshake. */
        const size_t pin_header_len = httpd_req_get_hdr_value_len(req, "X-Inverter-PIN");
        const bool header_authenticated = !sys_state.security.enabled ||
            (pin_header_len == SECURITY_PIN_LEN && ws_authorized(req));
        if (sys_state.security.enabled && pin_header_len > 0U && !header_authenticated) {
            ESP_LOGW(TAG, "WS client rejected: invalid PIN header");
            return ESP_FAIL;
        }
        const int fd = httpd_req_to_sockfd(req);
        xSemaphoreTake(s_mutex, portMAX_DELAY);
        ws_remove_client(req->handle, fd); /* never inherit an older session */
        const int client_idx = ws_alloc_client(req->handle, fd);
        if (client_idx >= 0) {
            s_clients[client_idx].authenticated = header_authenticated;
        }
        xSemaphoreGive(s_mutex);
        if (client_idx < 0) {
            /* A connection without a tracked slot can never receive data. */
            ESP_LOGW(TAG, "WS client capacity reached; rejecting fd %d", fd);
            return ESP_FAIL;
        }
        ESP_LOGI(TAG, "Client connected (fd %d)", fd);
        return ESP_OK;
    }

    httpd_ws_frame_t ws_pkt;
    memset(&ws_pkt, 0, sizeof(httpd_ws_frame_t));

    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "WS recv frame failed: %s", esp_err_to_name(ret));
        return ret;
    }

    int fd = httpd_req_to_sockfd(req);

    if (ws_pkt.type == HTTPD_WS_TYPE_TEXT)
    {
        if (ws_pkt.len > WS_MAX_COMMAND_BYTES) {
            ESP_LOGW(TAG, "Rejecting oversized WS command from fd %d (%u bytes)",
                     fd, (unsigned)ws_pkt.len);
            return ESP_ERR_INVALID_SIZE;
        }
        char *buf = calloc(1, ws_pkt.len + 1);
        if (buf == NULL)
        {
            return ESP_ERR_NO_MEM;
        }

        ws_pkt.payload = (uint8_t *)buf;
        ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
        if (ret == ESP_OK)
        {
            buf[ws_pkt.len] = '\0';
            /* Never log command payloads: authenticate messages contain the PIN. */
            ESP_LOGD(TAG, "WS message received from fd %d (%u bytes)",
                     fd, (unsigned)ws_pkt.len);

            /* Parse JSON command */
            cJSON *json = cJSON_Parse(buf);
            if (json)
            {
                int client_idx = -1;
                if (s_mutex) {
                    xSemaphoreTake(s_mutex, portMAX_DELAY);
                }
                client_idx = ws_find_client(req->handle, fd);
                if (client_idx < 0) {
                    client_idx = ws_alloc_client(req->handle, fd);
                }
                const bool already_authenticated = client_idx >= 0 &&
                    s_clients[client_idx].authenticated;
                if (s_mutex) {
                    xSemaphoreGive(s_mutex);
                }

                cJSON *cmd = cJSON_GetObjectItem(json, "cmd");
                if (cmd && cJSON_IsString(cmd))
                {
                    const char *cmd_str = cJSON_GetStringValue(cmd);
                    if (strcmp(cmd_str, "authenticate") == 0)
                    {
                        cJSON *pin = cJSON_GetObjectItem(json, "pin");
                        const bool valid = !sys_state.security.enabled ||
                            (pin && cJSON_IsString(pin) &&
                             ws_verify_pin_text(cJSON_GetStringValue(pin)));
                        if (client_idx >= 0 && s_mutex) {
                            xSemaphoreTake(s_mutex, portMAX_DELAY);
                        }
                        if (client_idx >= 0) {
                            s_clients[client_idx].authenticated = valid;
                            s_clients[client_idx].subscribed = false;
                        }
                        if (client_idx >= 0 && s_mutex) {
                            xSemaphoreGive(s_mutex);
                        }
                        cJSON *reply = cJSON_CreateObject();
                        cJSON_AddStringToObject(reply, "type", "authenticated");
                        cJSON_AddBoolToObject(reply, "ok", valid);
                        if (!valid) {
                            cJSON_AddStringToObject(reply, "error", "invalid_pin");
                        }
                        (void)ws_send_json(req->handle, fd, reply);
                    }
                    else if (!already_authenticated)
                    {
                        cJSON *reply = cJSON_CreateObject();
                        cJSON_AddStringToObject(reply, "type", "error");
                        cJSON_AddStringToObject(reply, "error", "authentication_required");
                        (void)ws_send_json(req->handle, fd, reply);
                    }
                    else if (strcmp(cmd_str, "ping") == 0)
                    {
                        /* Browser-level heartbeat: browsers cannot originate WS control PING frames. */
                        cJSON *reply = cJSON_CreateObject();
                        if (reply != NULL) {
                            cJSON_AddStringToObject(reply, "type", "pong");
                            (void)ws_send_json(req->handle, fd, reply);
                        }
                    }
                    else if (strcmp(cmd_str, "get_status") == 0)
                    {
                        /* Request/response: reply only to the requesting client. */
                        wifi_status_t status;
                        if (wifi_events_get_status_copy(&status) == ESP_OK)
                        {
                            (void)ws_send_json(req->handle, fd, status_json_create(&status));
                        }
                    }
                    else if (strcmp(cmd_str, "subscribe") == 0)
                    {
                        /* Client wants updates - register fd */
                        if (s_mutex)
                        {
                            xSemaphoreTake(s_mutex, portMAX_DELAY);
                        }
                        int subscribed_idx = ws_find_client(req->handle, fd);
                        if (subscribed_idx < 0) {
                            subscribed_idx = ws_alloc_client(req->handle, fd);
                        }
                        if (subscribed_idx >= 0) {
                            s_clients[subscribed_idx].subscribed = true;
                            ESP_LOGI(TAG, "Client fd %d subscribed", fd);
                        }
                        if (s_mutex)
                        {
                            xSemaphoreGive(s_mutex);
                        }

                        /* One-time subscription acknowledgement/status is sent
                         * only to the requesting client. Future device events
                         * use the broadcast path. */
                        wifi_status_t status;
                        if (wifi_events_get_status_copy(&status) == ESP_OK)
                        {
                            (void)ws_send_json(req->handle, fd, status_json_create(&status));
                        }
                    }
                }
                cJSON_Delete(json);
            }
        }

        free(buf);
    }
    else if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE ||
             ws_pkt.type == HTTPD_WS_TYPE_PING ||
             ws_pkt.type == HTTPD_WS_TYPE_PONG)
    {
        /* handle_ws_control_frames is set, so the payload must be read here;
         * leaving it in the socket desynchronises the frame stream. */
        uint8_t control[WS_MAX_CONTROL_PAYLOAD];
        if (ws_pkt.len > sizeof(control)) {
            return ESP_ERR_INVALID_SIZE;
        }
        if (ws_pkt.len > 0U) {
            ws_pkt.payload = control;
            ret = httpd_ws_recv_frame(req, &ws_pkt, sizeof(control));
            if (ret != ESP_OK) {
                return ret;
            }
        }
        if (ws_pkt.type == HTTPD_WS_TYPE_PONG) {
            return ESP_OK;
        }
        if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE) {
            ESP_LOGI(TAG, "Client disconnected (fd %d)", fd);
            xSemaphoreTake(s_mutex, portMAX_DELAY);
            ws_remove_client(req->handle, fd);
            xSemaphoreGive(s_mutex);
        } else {
            ws_pkt.type = HTTPD_WS_TYPE_PONG;
        }
        ws_pkt.payload = ws_pkt.len > 0U ? control : NULL;
        ws_pkt.final = true;
        return httpd_ws_send_frame(req, &ws_pkt);
    }

    return ESP_OK;
}

/*----------------------------------------------------------
 * URI
 *---------------------------------------------------------*/
static const httpd_uri_t ws_uri = {
    .uri = "/ws",
    .method = HTTP_GET,
    .handler = ws_handler,
    .user_ctx = NULL,
    .is_websocket = true,
    .handle_ws_control_frames = true,
};

/*----------------------------------------------------------
 * Init / Deinit
 *---------------------------------------------------------*/
esp_err_t websocket_server_init(void)
{
    if (s_initialized)
    {
        return ESP_OK;
    }

    if (s_mutex == NULL)
    {
        s_mutex = xSemaphoreCreateMutex();
        if (s_mutex == NULL)
        {
            return ESP_ERR_NO_MEM;
        }
    }

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    memset(s_clients, 0, sizeof(s_clients));
    xSemaphoreGive(s_mutex);

    /* Register callback to get status updates */
    wifi_events_register_status_callback(ws_status_callback);

    s_initialized = true;

    ESP_LOGI(TAG, "WebSocket server initialized");

    return ESP_OK;
}

esp_err_t websocket_server_deinit(void)
{
    if (!s_initialized)
    {
        return ESP_OK;
    }

    wifi_events_unregister_status_callback(ws_status_callback);

    s_initialized = false;

    return ESP_OK;
}

esp_err_t websocket_server_register(httpd_handle_t server)
{
    if (server == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return httpd_register_uri_handler(server, &ws_uri);
}

esp_err_t websocket_server_unregister(httpd_handle_t server)
{
    if (server == NULL)
    {
        return ESP_OK;
    }

    esp_err_t ret = httpd_unregister_uri_handler(
        server,
        "/ws",
        HTTP_GET);

    /* Drop this server's sessions even if the URI was already gone: the
     * caller is about to stop the server and free the handle. */
    {
        if (s_mutex != NULL) {
            xSemaphoreTake(s_mutex, portMAX_DELAY);
        }
        for (int i = 0; i < WS_MAX_CLIENTS; ++i) {
            if (s_clients[i].active && s_clients[i].server == server) {
                s_clients[i].server = NULL;
                s_clients[i].fd = -1;
                s_clients[i].active = false;
                s_clients[i].authenticated = false;
                s_clients[i].subscribed = false;
                s_clients[i].tx_pending = false;
                s_clients[i].tx_stalls = 0U;
            }
        }
        if (s_mutex != NULL) {
            xSemaphoreGive(s_mutex);
        }
    }

    return ret;
}
