#include "server/json/json_api_server.h"

#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "security/security.h"
#include "system/system_state.h"

#include "server/json/json_api_device.h"
#include "server/json/json_api_cloud.h"
#include "server/json/json_api_mqtt.h"
#include "server/json/json_api_ota.h"
#include "server/json/json_api_system.h"
#include "server/json/json_api_wifi.h"

static const char *TAG = "JSON_API";
static httpd_handle_t s_server = NULL;
extern system_state_t sys_state;

void json_api_add_cors_headers(httpd_req_t *req)
{
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "http://192.168.4.1");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type, X-Inverter-PIN");
    httpd_resp_set_type(req, "application/json");
}

static const char *api_status_line(int status_code)
{
    switch (status_code) {
    case 200: return "200 OK";
    case 202: return "202 Accepted";
    case 400: return "400 Bad Request";
    case 401: return "401 Unauthorized";
    case 403: return "403 Forbidden";
    case 404: return "404 Not Found";
    case 405: return "405 Method Not Allowed";
    case 500: return "500 Internal Server Error";
    case 503: return "503 Service Unavailable";
    default: return "500 Internal Server Error";
    }
}

esp_err_t json_api_send(httpd_req_t *req, cJSON *root, int status_code)
{
    json_api_add_cors_headers(req);
    char *json_str = cJSON_Print(root);
    if (json_str == NULL)
    {
        cJSON_Delete(root);
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"error\":\"JSON serialization failed\"}");
    }

    httpd_resp_set_status(req, api_status_line(status_code));
    const esp_err_t send_err = httpd_resp_sendstr(req, json_str);

    free(json_str);
    cJSON_Delete(root);
    return send_err;
}

esp_err_t json_api_options_handler(httpd_req_t *req)
{
    json_api_add_cors_headers(req);
    httpd_resp_set_hdr(req, "Access-Control-Max-Age", "600");
    httpd_resp_set_status(req, "204 No Content");
    return httpd_resp_send(req, NULL, 0);
}

esp_err_t json_api_receive_json(httpd_req_t *req, cJSON **json)
{
    if (req == NULL || json == NULL || req->content_len == 0 || req->content_len > 2048) {
        return ESP_ERR_INVALID_SIZE;
    }
    char *body = calloc((size_t)req->content_len + 1U, 1U);
    if (body == NULL) {
        return ESP_ERR_NO_MEM;
    }
    size_t received = 0U;
    while (received < (size_t)req->content_len) {
        const int result = httpd_req_recv(req, body + received,
                                           (size_t)req->content_len - received);
        if (result <= 0) {
            free(body);
            return result == HTTPD_SOCK_ERR_TIMEOUT ? ESP_ERR_TIMEOUT : ESP_FAIL;
        }
        received += (size_t)result;
    }
    body[received] = '\0';
    *json = cJSON_Parse(body);
    free(body);
    return *json != NULL ? ESP_OK : ESP_ERR_INVALID_ARG;
}

/* A rejected request has already been answered, so the caller must stop.
 * ESP_ERR_INVALID_STATE says so; a failed send says close the connection. */
static esp_err_t json_api_refuse(httpd_req_t *req, int status,
                                 const char *message)
{
    cJSON *error = cJSON_CreateObject();
    cJSON_AddStringToObject(error, "error", message);
    return json_api_send(req, error, status) == ESP_OK ? ESP_ERR_INVALID_STATE
                                                    : ESP_FAIL;
}

static esp_err_t json_api_reject(httpd_req_t *req, const char *message)
{
    return json_api_refuse(req, 401, message);
}

esp_err_t json_api_auth_result(esp_err_t auth_err)
{
    /* Keep the connection open when the refusal was delivered. */
    return auth_err == ESP_ERR_INVALID_STATE ? ESP_OK : auth_err;
}

esp_err_t json_api_require_pin(httpd_req_t *req)
{
    if (!req || req->method == HTTP_OPTIONS) {
        return ESP_OK;
    }
    const bool changes_state = req->method == HTTP_POST;
    /* A failed security start switches the panel lock off so the unit stays
     * usable locally; that must not open remote control. */
    if (changes_state && !security_is_ready()) {
        return json_api_refuse(req, 403,
                               "Security unavailable; remote control is disabled");
    }
    if (!sys_state.security.enabled) {
        return ESP_OK;
    }
    const size_t header_len = httpd_req_get_hdr_value_len(req, "X-Inverter-PIN");
    if (header_len != SECURITY_PIN_LEN) {
        return json_api_reject(req, "PIN required");
    }
    char pin_text[SECURITY_PIN_LEN + 1U] = {0};
    if (httpd_req_get_hdr_value_str(req, "X-Inverter-PIN", pin_text,
                                    sizeof(pin_text)) != ESP_OK) {
        return json_api_reject(req, "Invalid PIN header");
    }
    uint8_t pin[SECURITY_PIN_LEN] = {0};
    for (size_t i = 0; i < SECURITY_PIN_LEN; ++i) {
        if (pin_text[i] < '0' || pin_text[i] > '9') {
            return json_api_reject(req, "Invalid PIN");
        }
        pin[i] = (uint8_t)(pin_text[i] - '0');
    }
    if (!security_verify_pin(pin)) {
        return json_api_reject(req, "Unauthorized");
    }
    /* Checked after the PIN so strangers cannot probe for the default. */
    if (changes_state && security_pin_change_required()) {
        return json_api_refuse(req, 403,
                               "Change the default PIN on the inverter panel first");
    }
    return ESP_OK;
}

static esp_err_t register_uri_group(const httpd_uri_t *uris, size_t count)
{
    for (size_t i = 0U; i < count; ++i) {
        const esp_err_t err = httpd_register_uri_handler(s_server, &uris[i]);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Required URI registration failed for %s: %s",
                     uris[i].uri, esp_err_to_name(err));
            return err;
        }
    }
    return ESP_OK;
}

static void unregister_uri_group(const httpd_uri_t *uris, size_t count)
{
    for (size_t i = 0U; i < count; ++i) {
        (void)httpd_unregister_uri_handler(s_server, uris[i].uri, uris[i].method);
    }
}

esp_err_t json_api_server_start(httpd_handle_t server)
{
    if (server == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    s_server = server;
    size_t device_count = 0U;
    size_t wifi_count = 0U;
    size_t mqtt_count = 0U;
    size_t ota_count = 0U;
    size_t system_count = 0U;
    size_t cloud_count = 0U;
    const httpd_uri_t *device_uris = json_api_device_uris(&device_count);
    const httpd_uri_t *wifi_uris = json_api_wifi_uris(&wifi_count);
    const httpd_uri_t *mqtt_uris = json_api_mqtt_uris(&mqtt_count);
    const httpd_uri_t *ota_uris = json_api_ota_uris(&ota_count);
    const httpd_uri_t *system_uris = json_api_system_uris(&system_count);
    const httpd_uri_t *cloud_uris = json_api_cloud_uris(&cloud_count);
    esp_err_t err = register_uri_group(device_uris, device_count);
    if (err == ESP_OK) err = register_uri_group(wifi_uris, wifi_count);
    if (err == ESP_OK) err = register_uri_group(mqtt_uris, mqtt_count);
    if (err == ESP_OK) err = register_uri_group(ota_uris, ota_count);
    if (err == ESP_OK) err = register_uri_group(system_uris, system_count);
    if (err == ESP_OK) err = register_uri_group(cloud_uris, cloud_count);

    if (err != ESP_OK) {
        /* Never report a partially registered API as healthy. Roll back every
         * URI group (unregister of an absent URI is intentionally harmless). */
        (void)json_api_server_stop();
        return err;
    }

    ESP_LOGI(TAG, "JSON API server registered");
    return ESP_OK;
}

esp_err_t json_api_server_stop(void)
{
    if (s_server == NULL)
    {
        return ESP_OK;
    }

    size_t device_count = 0U;
    size_t wifi_count = 0U;
    size_t mqtt_count = 0U;
    size_t ota_count = 0U;
    size_t system_count = 0U;
    size_t cloud_count = 0U;
    unregister_uri_group(json_api_device_uris(&device_count), device_count);
    unregister_uri_group(json_api_wifi_uris(&wifi_count), wifi_count);
    unregister_uri_group(json_api_mqtt_uris(&mqtt_count), mqtt_count);
    unregister_uri_group(json_api_ota_uris(&ota_count), ota_count);
    unregister_uri_group(json_api_system_uris(&system_count), system_count);
    unregister_uri_group(json_api_cloud_uris(&cloud_count), cloud_count);
    s_server = NULL;
    return ESP_OK;
}
