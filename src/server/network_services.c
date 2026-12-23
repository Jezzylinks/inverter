#include "server/network_services.h"
#include "system/core_affinity.h"

#include <string.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>

#include "esp_http_server.h"
#include "esp_https_server.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "server/json/json_api_server.h"
#include "server/mdns/mdns_service.h"
#include "server/ntp/ntp_client.h"
#include "server/mqtt/mqtt_client_manager.h"
#include "server/websocket/websocket_server.h"
#include "server/web/web_dashboard_server.h"
#include "utility/quiet_hours.h"
#include "wifi/wifi_config.h"
#include "system/device_identity.h"
#include "wifi/wifi_events.h"
#include "wifi/wifi_controller.h"
#include "wifi/wifi_manager.h"
#include "wifi/wifi_dns_server.h"

#define NETWORK_SERVICES_TAG "NET_SERVICES"
#define NETWORK_HTTP_PORT 80U
#define NETWORK_HTTPS_PORT 443U
#define NETWORK_HTTP_STACK_SIZE 8192U
/* Keep the persistent dashboard WebSocket alive alongside parallel REST polls. */
#define NETWORK_HTTP_MAX_OPEN_SOCKETS 6U
#define NETWORK_HTTPS_STACK_SIZE 10240U
#define NETWORK_HTTPS_MAX_OPEN_SOCKETS 2U
#define NETWORK_HTTPS_MAX_PEM_BYTES 8192U
#define NETWORK_HTTPS_CERT_PATH "/www/https_server.crt"
#define NETWORK_HTTPS_KEY_PATH "/www/https_server.key"
#define NETWORK_SYNC_TASK_STACK_SIZE 8192U
#define NETWORK_SYNC_RETRY_MIN_MS 1000U
#define NETWORK_SYNC_RETRY_MAX_MS 30000U
/* A phone that leaves the AP sends no FIN. TCP keep-alive reclaims its HTTP
 * and WebSocket sessions after about 15 + 3 * 5 = 30 seconds of silence. */
#define NETWORK_KEEPALIVE_IDLE_S 15
#define NETWORK_KEEPALIVE_INTERVAL_S 5
#define NETWORK_KEEPALIVE_COUNT 3
#define NETWORK_HEALTH_PERIOD_US (60ULL * 1000000ULL)
/* JSON API (64 handlers incl. OPTIONS) + dashboard (3) + WebSocket (1) = 68.
 * Each spare slot costs one pointer, so keep generous headroom: when this was
 * 64 the last handlers failed with ESP_ERR_HTTPD_HANDLERS_FULL, the WebSocket
 * registration failed, start was torn down and retried on every Wi-Fi status
 * change, leaking heap until allocations failed. */
#define NETWORK_HTTP_MAX_URI_HANDLERS 96U

/* Diagnostic: free/largest heap after each start/stop step, to find which
 * service does not give its memory back across a stop/start cycle. */
#define NS_HEAP(label)                                                        \
    ESP_LOGI(NETWORK_SERVICES_TAG,                                             \
             "NSHEAP %-24s heap8=%u largest8=%u internal=%u largest_internal=%u", \
             (label),                                                         \
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),               \
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),      \
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT), \
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT))
static esp_err_t network_services_start_station_services(void);
static esp_err_t network_services_stop_station_services(void);

static SemaphoreHandle_t s_mutex;
/* Serialises network_services_start() / network_services_stop() end to end.
 * Without it two sync tasks could both pass the "not running" check and call
 * httpd_start() at once; the loser failed with listen() errno 112 (address in
 * use) and the services ended up half started. */
static SemaphoreHandle_t s_lifecycle_mutex;
static httpd_handle_t s_http_server;
static httpd_handle_t s_https_server;
static network_mqtt_config_t s_mqtt_config;
static bool s_initialized;
static bool s_running;
static bool s_mdns_running;
static bool s_captive_dns_running;
static bool s_ntp_running;
static bool s_websocket_running;
static bool s_dashboard_running;
static bool s_station_ready;
static bool s_internet_ready;
static bool s_station_services_running;
static bool s_suspended_for_ota;
static bool s_sync_scheduled;
static esp_timer_handle_t s_retry_timer;
static esp_timer_handle_t s_health_timer;
static uint32_t s_retry_delay_ms;
/* Detect status updates that arrive while the sync worker is already running. */
static uint32_t s_status_generation;
/* Set atomically by network_services_begin_teardown() before any Wi-Fi
 * disable sequence.  Prevents network_services_sync_task from calling
 * network_services_start() after teardown has been initiated, which would
 * race esp_wifi_stop() destroying the lwIP TCP/IP mailbox and cause:
 *   assert failed: tcpip_callback ... (Invalid mbox)
 * Cleared only by network_services_init() on re-initialisation. */
static volatile bool s_teardown_pending;

static void network_services_log_sync_create_failure(const char *reason,
                                                       BaseType_t result);
static void network_services_request_sync(const char *reason);

static void services_lock(void)
{
    if (s_mutex != NULL) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
    }
}

static void services_unlock(void)
{
    if (s_mutex != NULL) {
        xSemaphoreGive(s_mutex);
    }
}


static void mqtt_status_callback(mqtt_status_t status)
{
    ESP_LOGI(NETWORK_SERVICES_TAG, "MQTT status: %d", (int)status);
    if (status == MQTT_STATUS_CONNECTED) {
        network_mqtt_config_t config;
        if (network_services_get_mqtt_config(&config) == ESP_OK &&
            config.subscribe_topic[0] != '\0') {
            (void)mqtt_client_subscribe(config.subscribe_topic, config.qos);
        }
    }
}

typedef struct {
    bool local_ready;
    bool ap_ready;
    bool station_wanted;
} network_desired_t;

/* What should be running for the current interface state. */
static network_desired_t network_services_desired(void)
{
    services_lock();
    const bool station_ready = s_station_ready;
    const bool internet_ready = s_internet_ready;
    services_unlock();

    const wifi_mode_t mode = wifi_manager_get_mode();
    const bool station_capable = mode == WIFI_MODE_STA || mode == WIFI_MODE_APSTA;
    const bool ap_capable = mode == WIFI_MODE_AP || mode == WIFI_MODE_APSTA;

    network_desired_t desired;
    desired.ap_ready = ap_capable && wifi_events_is_ap_active();
    desired.local_ready = station_ready || desired.ap_ready;
    desired.station_wanted = station_capable && station_ready && internet_ready;
    return desired;
}

/* True when the running services differ from the desired ones. The local
 * listener is deliberately never stopped from here (see the sync pass). */
static bool network_services_sync_needed(void)
{
    const network_desired_t desired = network_services_desired();
    services_lock();
    const bool needed =
        (desired.local_ready && !s_running) ||
        desired.ap_ready != (s_captive_dns_running &&
                             wifi_dns_server_is_running()) ||
        desired.station_wanted != s_station_services_running;
    services_unlock();
    return needed;
}

/* Caller holds the lifecycle lock. */
static void network_services_sync_portal_and_station(
    const network_desired_t *desired)
{
    /* AP/APSTA owns the captive-DNS side of the local portal.  The
     * normal HTTP/API/dashboard server remains shared with the local service
     * layer, so we start only the DNS redirector here rather than creating a
     * second HTTP server on port 80. */
    services_lock();
    const bool captive_dns_running =
        s_captive_dns_running && wifi_dns_server_is_running();
    services_unlock();
    if (desired->ap_ready && !captive_dns_running) {
        if (wifi_dns_server_start() == ESP_OK) {
            services_lock();
            s_captive_dns_running = true;
            services_unlock();
            ESP_LOGI(NETWORK_SERVICES_TAG, "Captive portal DNS started for AP");
        }
    } else if (!desired->ap_ready && captive_dns_running) {
        (void)wifi_dns_server_stop();
        services_lock();
        s_captive_dns_running = false;
        services_unlock();
        ESP_LOGI(NETWORK_SERVICES_TAG, "Captive portal DNS stopped");
    }

    /* NTP/MQTT are upstream services, not merely station-IP services.
     * Keep them stopped until the monitor confirms outbound connectivity;
     * losing internet must not stop the local AP/web control path above. */
    services_lock();
    const bool station_services_running = s_station_services_running;
    services_unlock();
    if (desired->station_wanted && !station_services_running) {
        (void)network_services_start_station_services();
    } else if (!desired->station_wanted && station_services_running) {
        (void)network_services_stop_station_services();
    }
}

static void network_services_sync_pass(void)
{
    /* Synchronize local/AP services and station/internet services separately.
     * AP readiness is sufficient for the local HTTP/WebSocket/mDNS layer, but
     * it must never be treated as station/internet readiness for NTP or MQTT. */
    const network_desired_t desired = network_services_desired();

    if (desired.local_ready && !network_services_is_running()) {
        for (unsigned attempt = 0U; attempt < 3U; ++attempt) {
            if (s_teardown_pending) {
                break;
            }
            const esp_err_t start_err = network_services_start();
            if (start_err == ESP_OK) {
                break;
            }
            ESP_LOGW(NETWORK_SERVICES_TAG,
                     "Local server start retry %u/3 failed: %s",
                     attempt + 1U, esp_err_to_name(start_err));
            if (attempt < 2U) {
                vTaskDelay(pdMS_TO_TICKS(500U * (attempt + 1U)));
            }
        }
    }
    /* Do not stop the shared HTTP/WebSocket listener just because a STA link
     * temporarily loses association or DHCP. network_services_stop() latches
     * teardown for an intentional radio shutdown; using it for a transient
     * disconnect prevented the listener from restarting on the next IP event.
     * Keep the listener alive while Wi-Fi remains enabled; explicit Wi-Fi OFF,
     * provisioning and OTA paths still stop it through their existing owners. */

    /* Hold the lifecycle lock while changing DNS/NTP/MQTT, so that
     * network_services_stop() (Wi-Fi off, OTA) cannot finish while one of them
     * is still starting and leave it running. */
    if (s_lifecycle_mutex != NULL &&
        xSemaphoreTake(s_lifecycle_mutex, pdMS_TO_TICKS(20000)) != pdTRUE) {
        return;
    }
    if (!s_teardown_pending) {
        network_services_sync_portal_and_station(&desired);
    }
    if (s_lifecycle_mutex != NULL) {
        xSemaphoreGive(s_lifecycle_mutex);
    }
}

static void network_services_schedule_retry(void)
{
    if (s_retry_timer == NULL || s_teardown_pending) {
        return;
    }
    services_lock();
    s_retry_delay_ms = s_retry_delay_ms == 0U ? NETWORK_SYNC_RETRY_MIN_MS
                                              : s_retry_delay_ms * 2U;
    if (s_retry_delay_ms > NETWORK_SYNC_RETRY_MAX_MS) {
        s_retry_delay_ms = NETWORK_SYNC_RETRY_MAX_MS;
    }
    const uint32_t delay_ms = s_retry_delay_ms;
    services_unlock();
    /* ESP_ERR_INVALID_STATE means a retry is already pending. */
    if (esp_timer_start_once(s_retry_timer, (uint64_t)delay_ms * 1000ULL) == ESP_OK) {
        ESP_LOGW(NETWORK_SERVICES_TAG, "Synchronization retry in %u ms",
                 (unsigned)delay_ms);
    }
}

static void network_services_sync_task(void *arg)
{
    (void)arg;
    for (;;) {
        services_lock();
        const uint32_t status_generation = s_status_generation;
        services_unlock();

        if (!s_teardown_pending) {
            network_services_sync_pass();
        }
        const bool unmet = !s_teardown_pending && network_services_sync_needed();

        bool recovered = false;
        services_lock();
        /* A Wi-Fi/internet event that arrived during this pass is applied by
         * running again in this task, without allocating another one. */
        const bool rerun =
            s_status_generation != status_generation && !s_teardown_pending;
        if (!rerun) {
            s_sync_scheduled = false;
            if (!unmet) {
                recovered = s_retry_delay_ms != 0U;
                s_retry_delay_ms = 0U;
            }
        }
        services_unlock();

        if (rerun) {
            continue;
        }
        if (unmet) {
            ESP_LOGW(NETWORK_SERVICES_TAG, "Synchronization incomplete");
            network_services_schedule_retry();
        } else if (recovered) {
            ESP_LOGI(NETWORK_SERVICES_TAG, "Recovery completed");
        }
        break;
    }
    vTaskDelete(NULL);
}

/* Start the worker only when there is something to change, at most one at a
 * time. Never blocks, so it is safe from Wi-Fi status callbacks. */
static void network_services_request_sync(const char *reason)
{
    if (!s_initialized || s_teardown_pending || !network_services_sync_needed()) {
        return;
    }
    services_lock();
    const bool schedule = !s_sync_scheduled;
    s_sync_scheduled = true;
    services_unlock();
    if (!schedule) {
        return;
    }
    const BaseType_t create_result =
        xTaskCreatePinnedToCore(network_services_sync_task, "net_services_sync",
                                NETWORK_SYNC_TASK_STACK_SIZE, NULL, 4U, NULL,
                                APP_CORE_SYSTEM);
    if (create_result != pdPASS) {
        services_lock();
        s_sync_scheduled = false;
        services_unlock();
        network_services_log_sync_create_failure(reason, create_result);
        network_services_schedule_retry();
    }
}

static void network_services_retry_cb(void *arg)
{
    (void)arg;
    network_services_request_sync("retry");
}

/* One line a minute. "sockets" counts open lwIP descriptors directly, so a
 * leak shows up as a number that climbs and never comes back down. */
static void network_services_health_cb(void *arg)
{
    (void)arg;
    if (!network_services_is_running()) {
        return;
    }
    /* No Wi-Fi event follows a captive DNS task that failed on its own. */
    network_services_request_sync("health");
    unsigned open_sockets = 0U;
    for (int fd = LWIP_SOCKET_OFFSET; fd < FD_SETSIZE; ++fd) {
        if (fcntl(fd, F_GETFL, 0) >= 0) {
            ++open_sockets;
        }
    }
    ESP_LOGI(NETWORK_SERVICES_TAG,
             "Health: sockets=%u/%d heap=%u largest=%u min=%u",
             open_sockets, CONFIG_LWIP_MAX_SOCKETS,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
}

static void network_services_log_sync_create_failure(const char *reason,
                                                       BaseType_t result)
{
    ESP_LOGW(NETWORK_SERVICES_TAG,
             "Sync task create failed (%s): result=%ld tasks=%u heap8=%u largest8=%u internal=%u largest_internal=%u stack=%u",
             reason != NULL ? reason : "unknown", (long)result,
             (unsigned)uxTaskGetNumberOfTasks(),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)NETWORK_SYNC_TASK_STACK_SIZE);
}

static void network_wifi_status_callback(const wifi_status_t *status)
{
    if (status == NULL || !s_initialized || s_mutex == NULL || s_teardown_pending) {
        return;
    }
    const wifi_mode_t mode = wifi_manager_get_mode();
    /* In APSTA, the public state enum can represent AP_ACTIVE while the STA
     * is connected (or CONNECTED while the AP is also active). Use the
     * independent interface flags rather than treating the enum as exclusive. */
    const bool station_ready = status->connected && status->got_ip;
    const bool provisioning = wifi_controller_get_state() == WIFI_CONTROLLER_PROVISIONING;
    const bool ap_ready = !provisioning &&
                          (mode == WIFI_MODE_AP || mode == WIFI_MODE_APSTA) &&
                          wifi_events_is_ap_active();
    const bool local_ready = !provisioning && (station_ready || ap_ready);
    bool mdns_running = false;
    services_lock();
    mdns_running = s_mdns_running;
    services_unlock();
    if (mdns_running) {
        const char *state = local_ready ? "connected" : "offline";
        (void)mdns_service_update_status(state, status->rssi);
    }
    services_lock();
    s_station_ready = !provisioning && station_ready;
    s_internet_ready = !provisioning && station_ready &&
                       status->internet_available;
    ++s_status_generation;
    services_unlock();
    network_services_request_sync("status-event");
}

static void mqtt_message_callback(const mqtt_message_t *message)
{
    if (message == NULL) {
        return;
    }
    ESP_LOGI(NETWORK_SERVICES_TAG, "MQTT message received: topic_len=%d data_len=%d",
             message->topic_len, message->data_len);
}

static void cleanup_http_services(void)
{
    /* json_api_server_stop() unregisters from the most recently registered
     * handle (HTTPS when active). The plain HTTP listener is stopped below,
     * which releases its own URI table as well. */
    (void)json_api_server_stop();
    if (s_https_server != NULL) {
        (void)websocket_server_unregister(s_https_server);
        (void)web_dashboard_server_unregister(s_https_server);
        (void)httpd_ssl_stop(s_https_server);
        s_https_server = NULL;
    }
    (void)web_dashboard_server_unregister(s_http_server);
    s_dashboard_running = false;
    (void)websocket_server_unregister(s_http_server);
    s_websocket_running = false;
    if (s_http_server != NULL) {
        (void)httpd_stop(s_http_server);
        s_http_server = NULL;
    }
    /* Keep the WebSocket client mutex alive until both HTTPD instances have
     * run their close_fn callbacks during shutdown. */
    (void)websocket_server_deinit();
    (void)web_dashboard_server_deinit();
}

static esp_err_t start_mqtt_if_enabled(void)
{
    network_mqtt_config_t config;
    services_lock();
    config = s_mqtt_config;
    services_unlock();
    if (!config.enabled || config.broker_url[0] == '\0') {
        return ESP_OK;
    }

    mqtt_config_t mqtt = {
        .broker_url = config.broker_url,
        .client_id = config.client_id,
        .username = config.username[0] != '\0' ? config.username : NULL,
        .password = config.password[0] != '\0' ? config.password : NULL,
        .keepalive_sec = config.keepalive_sec,
    };
    esp_err_t err = mqtt_client_init(&mqtt);
    if (err == ESP_OK) {
        (void)mqtt_client_register_status_callback(mqtt_status_callback);
        (void)mqtt_client_register_message_callback(mqtt_message_callback);
        err = mqtt_client_connect();
    }
    if (err != ESP_OK) {
        ESP_LOGW(NETWORK_SERVICES_TAG, "MQTT startup failed: %s", esp_err_to_name(err));
    }
    return err;
}

/* Start a second TLS listener for the same dashboard/API/WebSocket handlers.
 * The dashboard already owns the SPIFFS mount at /www, so read the per-device
 * certificate from that mount. HTTPS is optional: missing certs or TLS startup
 * failure must never take down the existing HTTP service or inverter control. */
static void network_https_wipe_free(char *buffer)
{
    if (buffer == NULL) {
        return;
    }
    volatile unsigned char *p = (volatile unsigned char *)buffer;
    size_t n = strlen(buffer);
    while (n-- > 0U) {
        *p++ = 0U;
    }
    free(buffer);
}

static char *network_https_read_pem(const char *path, size_t *out_len)
{
    struct stat info;
    if (path == NULL || out_len == NULL || stat(path, &info) != 0 ||
        info.st_size <= 0 || (size_t)info.st_size > NETWORK_HTTPS_MAX_PEM_BYTES) {
        return NULL;
    }
    FILE *file = fopen(path, "rb");
    if (file == NULL) {
        return NULL;
    }
    const size_t size = (size_t)info.st_size;
    char *pem = calloc(size + 1U, 1U);
    if (pem == NULL) {
        fclose(file);
        return NULL;
    }
    const size_t count = fread(pem, 1U, size, file);
    fclose(file);
    if (count != size || strstr(pem, "-----BEGIN ") == NULL ||
        strstr(pem, "-----END ") == NULL) {
        network_https_wipe_free(pem);
        return NULL;
    }
    *out_len = size + 1U;
    return pem;
}

/* A failed TLS handshake never attaches a transport context, and HTTPD closes
 * that socket itself after this callback. Closing it here as well could close a
 * descriptor another task has just been given. */
static void network_services_https_session_closed(httpd_handle_t server, int fd)
{
    if (httpd_sess_get_transport_ctx(server, fd) == NULL) {
        return;
    }
    websocket_server_session_closed(server, fd);
}

static esp_err_t network_services_start_https_dashboard(void)
{
    if (s_https_server != NULL) {
        return ESP_OK;
    }
    size_t cert_len = 0U;
    size_t key_len = 0U;
    char *cert_pem = network_https_read_pem(NETWORK_HTTPS_CERT_PATH, &cert_len);
    char *key_pem = network_https_read_pem(NETWORK_HTTPS_KEY_PATH, &key_len);
    if (cert_pem == NULL || key_pem == NULL) {
        network_https_wipe_free(cert_pem);
        network_https_wipe_free(key_pem);
        ESP_LOGW(NETWORK_SERVICES_TAG,
                 "HTTPS dashboard unavailable: certificate/key missing under /www; upload the SPIFFS image with per-device PEM files");
        return ESP_ERR_NOT_FOUND;
    }

    httpd_ssl_config_t config = HTTPD_SSL_CONFIG_DEFAULT();
    config.port_secure = NETWORK_HTTPS_PORT;
    config.httpd.max_uri_handlers = NETWORK_HTTP_MAX_URI_HANDLERS;
    config.httpd.max_open_sockets = NETWORK_HTTPS_MAX_OPEN_SOCKETS;
    config.httpd.stack_size = NETWORK_HTTPS_STACK_SIZE;
    config.httpd.lru_purge_enable = true;
    config.httpd.close_fn = network_services_https_session_closed;
    config.httpd.keep_alive_enable = true;
    config.httpd.keep_alive_idle = NETWORK_KEEPALIVE_IDLE_S;
    config.httpd.keep_alive_interval = NETWORK_KEEPALIVE_INTERVAL_S;
    config.httpd.keep_alive_count = NETWORK_KEEPALIVE_COUNT;
    config.servercert = (const uint8_t *)cert_pem;
    config.servercert_len = cert_len;
    config.prvtkey_pem = (const uint8_t *)key_pem;
    config.prvtkey_len = key_len;

    NS_HEAP("https:before");
    httpd_handle_t server = NULL;
    esp_err_t err = httpd_ssl_start(&server, &config);
    network_https_wipe_free(cert_pem);
    network_https_wipe_free(key_pem);
    if (err != ESP_OK) {
        NS_HEAP("https:start-failed");
        ESP_LOGW(NETWORK_SERVICES_TAG, "HTTPS dashboard TLS startup failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    bool https_api_registered = false;
    err = web_dashboard_server_register(server);
    if (err == ESP_OK) {
        err = json_api_server_start(server);
        https_api_registered = (err == ESP_OK);
    }
    if (err == ESP_OK) {
        err = websocket_server_register(server);
    }
    if (err != ESP_OK) {
        (void)websocket_server_unregister(server);
        if (https_api_registered) {
            (void)json_api_server_stop();
        }
        (void)web_dashboard_server_unregister(server);
        (void)httpd_ssl_stop(server);
        ESP_LOGW(NETWORK_SERVICES_TAG, "HTTPS dashboard route registration failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    s_https_server = server;
    NS_HEAP("https:started");
    ESP_LOGI(NETWORK_SERVICES_TAG,
             "HTTPS dashboard/API/WebSocket started on port %u", NETWORK_HTTPS_PORT);
    return ESP_OK;
}

static esp_err_t network_services_start_station_services(void)
{
    if (!s_initialized || s_teardown_pending) {
        return ESP_ERR_INVALID_STATE;
    }

    services_lock();
    if (!s_internet_ready) {
        services_unlock();
        ESP_LOGI(NETWORK_SERVICES_TAG,
                 "Station services deferred: internet is not available");
        return ESP_ERR_INVALID_STATE;
    }
    if (s_station_services_running) {
        services_unlock();
        return ESP_OK;
    }
    services_unlock();

    esp_err_t first_err = ESP_OK;
    const esp_err_t ntp_err = ntp_client_init(NULL);
    if (ntp_err == ESP_OK) {
        services_lock();
        s_ntp_running = true;
        services_unlock();
        quiet_hours_sntp_init();
    } else {
        ESP_LOGW(NETWORK_SERVICES_TAG,
                 "NTP startup failed; station services continue: %s",
                 esp_err_to_name(ntp_err));
        first_err = ntp_err;
    }

    const esp_err_t mqtt_err = start_mqtt_if_enabled();
    if (mqtt_err != ESP_OK && first_err == ESP_OK) {
        first_err = mqtt_err;
    }

    services_lock();
    s_station_services_running = true;
    services_unlock();
    return first_err;
}

static esp_err_t network_services_stop_station_services(void)
{
    if (!s_initialized) {
        return ESP_OK;
    }

    services_lock();
    const bool running = s_station_services_running;
    const bool ntp_running = s_ntp_running;
    s_station_services_running = false;
    s_ntp_running = false;
    services_unlock();

    if (!running) {
        return ESP_OK;
    }

    esp_err_t first_err = ESP_OK;
    (void)mqtt_client_disconnect();
    (void)mqtt_client_deinit();
    if (ntp_running) {
        const esp_err_t err = ntp_client_deinit();
        if (err != ESP_OK) {
            first_err = err;
        }
    }
    return first_err;
}

esp_err_t network_services_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }
    s_mutex = xSemaphoreCreateMutex();
    if (s_lifecycle_mutex == NULL) {
        s_lifecycle_mutex = xSemaphoreCreateMutex();
    }
    if (s_mutex == NULL || s_lifecycle_mutex == NULL) {
        if (s_mutex != NULL) {
            vSemaphoreDelete(s_mutex);
            s_mutex = NULL;
        }
        ESP_LOGE(NETWORK_SERVICES_TAG,
                 "Unable to create network-service lifecycle mutexes");
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = mqtt_config_load(&s_mqtt_config);
    if (err != ESP_OK) {
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
        return err;
    }
    s_http_server = NULL;
    s_https_server = NULL;
    s_running = false;
    s_mdns_running = false;
    s_captive_dns_running = false;
    s_ntp_running = false;
    s_websocket_running = false;
    s_dashboard_running = false;
    s_station_ready = false;
    s_internet_ready = false;
    s_station_services_running = false;
    s_sync_scheduled = false;
    s_status_generation = 0U;
    s_teardown_pending = false;
    s_retry_delay_ms = 0U;
    if (s_retry_timer == NULL) {
        const esp_timer_create_args_t retry_args = {
            .callback = network_services_retry_cb, .name = "net_retry"};
        err = esp_timer_create(&retry_args, &s_retry_timer);
        if (err != ESP_OK) {
            vSemaphoreDelete(s_mutex);
            s_mutex = NULL;
            return err;
        }
    }
    if (s_health_timer == NULL) {
        const esp_timer_create_args_t health_args = {
            .callback = network_services_health_cb, .name = "net_health"};
        /* Diagnostics only: run without it if it cannot be created. */
        if (esp_timer_create(&health_args, &s_health_timer) != ESP_OK) {
            s_health_timer = NULL;
        }
    }
    const esp_err_t dns_init_err = wifi_dns_server_init();
    if (dns_init_err != ESP_OK) {
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
        return dns_init_err;
    }
    const esp_err_t callback_err = wifi_events_register_status_callback(network_wifi_status_callback);
    if (callback_err != ESP_OK) {
        (void)wifi_dns_server_deinit();
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
        return callback_err;
    }
    s_initialized = true;
    if (s_health_timer != NULL) {
        (void)esp_timer_start_periodic(s_health_timer, NETWORK_HEALTH_PERIOD_US);
    }
    return ESP_OK;
}

esp_err_t network_services_deinit(void)
{
    if (!s_initialized) {
        return ESP_OK;
    }
    /* Prevent new status events from queuing sync work while teardown waits. */
    s_teardown_pending = true;
    (void)wifi_events_unregister_status_callback(network_wifi_status_callback);
    const esp_err_t stop_err = network_services_stop();
    if (stop_err != ESP_OK) {
        return stop_err;
    }
    /* A worker may have been queued immediately before callback removal. It
     * must finish its final mutex access before s_mutex can be destroyed. */
    for (unsigned wait_ms = 0U; wait_ms < 3000U; wait_ms += 10U) {
        services_lock();
        const bool sync_pending = s_sync_scheduled;
        services_unlock();
        if (!sync_pending) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10U));
    }
    services_lock();
    const bool sync_pending = s_sync_scheduled;
    services_unlock();
    if (sync_pending) {
        ESP_LOGE(NETWORK_SERVICES_TAG,
                 "Network sync worker did not drain; retaining mutexes safely");
        return ESP_ERR_TIMEOUT;
    }
    if (s_retry_timer != NULL) {
        (void)esp_timer_stop(s_retry_timer);
    }
    if (s_health_timer != NULL) {
        (void)esp_timer_stop(s_health_timer);
    }
    (void)wifi_dns_server_stop();
    (void)wifi_dns_server_deinit();
    services_lock();
    s_initialized = false;
    services_unlock();
    if (s_mutex != NULL) {
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
    }
    return ESP_OK;
}

static esp_err_t network_services_start_locked(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    /* Refuse to start if a Wi-Fi disable sequence has set s_teardown_pending.
     * At this point esp_wifi_stop() may already be running or may have already
     * destroyed the lwIP TCP/IP mailbox; calling httpd_start() or any other
     * network API would invoke tcpip_callback() on an invalid mbox and assert. */
    if (s_teardown_pending) {
        ESP_LOGW(NETWORK_SERVICES_TAG,
                 "network_services_start() suppressed: teardown in progress");
        return ESP_ERR_INVALID_STATE;
    }
    services_lock();
    if (s_running) {
        services_unlock();
        return ESP_OK;
    }
    services_unlock();

    httpd_config_t http_config = HTTPD_DEFAULT_CONFIG();
    http_config.server_port = NETWORK_HTTP_PORT;
    http_config.max_uri_handlers = NETWORK_HTTP_MAX_URI_HANDLERS;
    /* Leave room in LWIP for the TLS listener, captive DNS, MQTT and NTP. */
    http_config.max_open_sockets = NETWORK_HTTP_MAX_OPEN_SOCKETS;
    http_config.stack_size = NETWORK_HTTP_STACK_SIZE;
    http_config.lru_purge_enable = true;
    http_config.close_fn = websocket_server_session_closed;
    http_config.keep_alive_enable = true;
    http_config.keep_alive_idle = NETWORK_KEEPALIVE_IDLE_S;
    http_config.keep_alive_interval = NETWORK_KEEPALIVE_INTERVAL_S;
    http_config.keep_alive_count = NETWORK_KEEPALIVE_COUNT;

    NS_HEAP("start:begin");
    httpd_handle_t server = NULL;
    esp_err_t err = ESP_FAIL;
    /* The listening socket of a just-stopped server can take a moment to be
     * released by lwIP (listen() errno 112). Retry briefly before giving up. */
    for (unsigned attempt = 0U; attempt < 4U; ++attempt) {
        err = httpd_start(&server, &http_config);
        if (err == ESP_OK) {
            break;
        }
        ESP_LOGW(NETWORK_SERVICES_TAG, "httpd_start attempt %u failed: %s",
                 attempt + 1U, esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(250));
        if (s_teardown_pending) {
            return ESP_ERR_INVALID_STATE;
        }
    }
    if (err != ESP_OK) {
        return err;
    }
    s_http_server = server;
    NS_HEAP("start:httpd");

    err = web_dashboard_server_init();
    if (err == ESP_OK) {
        err = web_dashboard_server_register(server);
        if (err == ESP_OK) {
            s_dashboard_running = true;
        } else {
            (void)web_dashboard_server_deinit();
        }
    }
    if (err != ESP_OK) {
        ESP_LOGW(NETWORK_SERVICES_TAG, "Dashboard unavailable: %s", esp_err_to_name(err));
    }

    NS_HEAP("start:dashboard");
    err = json_api_server_start(server);
    if (err != ESP_OK) {
        cleanup_http_services();
        return err;
    }
    NS_HEAP("start:json_api");
    err = websocket_server_init();
    if (err == ESP_OK) {
        err = websocket_server_register(server);
    }
    if (err != ESP_OK) {
        cleanup_http_services();
        return err;
    }
    s_websocket_running = true;
    NS_HEAP("start:websocket");

    /* HTTPS mirrors the same local interface. It is optional so a missing
     * device-local certificate never breaks the existing HTTP UI. */
    (void)network_services_start_https_dashboard();

    err = mdns_service_init(device_identity_hostname());
    if (err == ESP_OK) {
        s_mdns_running = true;
    } else {
        ESP_LOGW(NETWORK_SERVICES_TAG, "mDNS startup failed: %s", esp_err_to_name(err));
    }

    /* Local services are architecture-neutral: they can run on STA, AP, or
     * APSTA once a usable local interface exists. The sync worker manages
     * NTP/MQTT separately after the monitor confirms upstream connectivity. */
    NS_HEAP("start:mdns");
    services_lock();
    s_running = true;
    services_unlock();

    ESP_LOGI(NETWORK_SERVICES_TAG, "HTTP server startup completed");
    ESP_LOGI(NETWORK_SERVICES_TAG, "Local network services started for %s mode",
             wifi_manager_get_mode() == WIFI_MODE_STA ? "STA" :
             wifi_manager_get_mode() == WIFI_MODE_AP ? "AP" : "APSTA");
    return ESP_OK;
}

esp_err_t network_services_start(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_lifecycle_mutex != NULL &&
        xSemaphoreTake(s_lifecycle_mutex, pdMS_TO_TICKS(20000)) != pdTRUE) {
        ESP_LOGW(NETWORK_SERVICES_TAG, "network_services_start(): lifecycle busy");
        return ESP_ERR_TIMEOUT;
    }
    const esp_err_t err = network_services_start_locked();
    if (s_lifecycle_mutex != NULL) {
        xSemaphoreGive(s_lifecycle_mutex);
    }
    return err;
}

void network_services_allow_start(void)
{
    /* Clear the teardown flag so network_services_start() can run again
     * after a previous Wi-Fi disable cycle set s_teardown_pending.
     * Called from execute_wifi_toggle() on the enable path, before
     * wifi_controller_start(), so the flag is clear by the time Wi-Fi
     * connects and the sync task fires network_services_start(). */
    s_teardown_pending = false;
}

static esp_err_t network_services_stop_locked(void)
{
    if (!s_initialized) {
        return ESP_OK;
    }
    /* Signal teardown intent before touching any service state.
     * network_services_sync_task and network_services_start() check this
     * flag and refuse to start services while it is set, preventing the
     * race where a Wi-Fi-event-driven sync task calls network_services_start()
     * → httpd_start() → tcpip_callback() after esp_wifi_stop() has already
     * destroyed the lwIP TCP/IP mailbox, causing the 'Invalid mbox' assert. */
    s_teardown_pending = true;
    if (s_retry_timer != NULL) {
        (void)esp_timer_stop(s_retry_timer);
    }
    services_lock();
    s_retry_delay_ms = 0U;
    const bool was_running = s_running;
    const bool mdns_running = s_mdns_running;
    s_running = false;
    s_mdns_running = false;
    s_websocket_running = false;
    services_unlock();

    NS_HEAP("stop:begin");
    (void)network_services_stop_station_services();
    NS_HEAP("stop:station(ntp/mqtt)");

    services_lock();
    const bool captive_dns_running = s_captive_dns_running;
    s_captive_dns_running = false;
    services_unlock();
    if (captive_dns_running) {
        (void)wifi_dns_server_stop();
    }
    NS_HEAP("stop:captive_dns");

    if (!was_running) {
        return ESP_OK;
    }

    if (mdns_running) {
        (void)mdns_service_deinit();
    }
    NS_HEAP("stop:mdns");
    cleanup_http_services();
    NS_HEAP("stop:http_ws_dashboard");
    ESP_LOGI(NETWORK_SERVICES_TAG, "Local network services stopped");
    return ESP_OK;
}

esp_err_t network_services_stop(void)
{
    if (!s_initialized) {
        return ESP_OK;
    }
    /* Raise the teardown flag before waiting, so a start that is queued behind
     * us (or runs right after) refuses instead of racing the teardown. */
    s_teardown_pending = true;
    if (s_lifecycle_mutex != NULL &&
        xSemaphoreTake(s_lifecycle_mutex, pdMS_TO_TICKS(20000)) != pdTRUE) {
        ESP_LOGW(NETWORK_SERVICES_TAG, "network_services_stop(): lifecycle busy");
        return ESP_ERR_TIMEOUT;
    }
    const esp_err_t err = network_services_stop_locked();
    if (s_lifecycle_mutex != NULL) {
        xSemaphoreGive(s_lifecycle_mutex);
    }
    return err;
}

esp_err_t network_services_suspend_for_ota(void)
{
    if (!s_initialized) {
        return ESP_OK;
    }
    ESP_LOGI(NETWORK_SERVICES_TAG,
             "Suspending local network services for firmware download");
    const esp_err_t err = network_services_stop();
    s_suspended_for_ota = true;
    return err;
}

void network_services_resume_after_ota(void)
{
    if (!s_initialized || !s_suspended_for_ota) {
        return;
    }
    s_suspended_for_ota = false;
    s_teardown_pending = false;
    ESP_LOGI(NETWORK_SERVICES_TAG,
             "Resuming local network services after firmware download");
    services_lock();
    ++s_status_generation;
    services_unlock();
    network_services_request_sync("resume");
}

bool network_services_is_running(void)
{
    services_lock();
    const bool running = s_running;
    services_unlock();
    return running;
}

void network_services_get_status(network_services_status_t *status)
{
    if (status == NULL) {
        return;
    }
    memset(status, 0, sizeof(*status));
    if (!s_initialized) {
        return;
    }
    services_lock();
    status->http_running = s_http_server != NULL;
    status->https_running = s_https_server != NULL;
    status->dashboard_running = s_dashboard_running;
    status->websocket_running = s_websocket_running;
    status->mdns_running = s_mdns_running;
    status->ntp_running = s_ntp_running;
    status->ntp_time_set = s_ntp_running && ntp_client_time_is_set();
    status->mqtt_configured = s_mqtt_config.enabled && s_mqtt_config.broker_url[0] != '\0';
    services_unlock();
    status->mqtt_connected = mqtt_client_is_connected();
}

esp_err_t network_services_get_mqtt_config(network_mqtt_config_t *config)
{
    if (config == NULL || !s_initialized) {
        return ESP_ERR_INVALID_ARG;
    }
    services_lock();
    *config = s_mqtt_config;
    services_unlock();
    return ESP_OK;
}

esp_err_t network_services_set_mqtt_config(const network_mqtt_config_t *config)
{
    if (!s_initialized || !mqtt_config_validate(config)) {
        return ESP_ERR_INVALID_ARG;
    }
    const esp_err_t save_err = mqtt_config_save(config);
    if (save_err != ESP_OK) {
        return save_err;
    }

    services_lock();
    s_mqtt_config = *config;
    const bool running = s_running;
    services_unlock();
    if (running) {
        (void)mqtt_client_disconnect();
        (void)mqtt_client_deinit();
        (void)start_mqtt_if_enabled();
    }
    return ESP_OK;
}

esp_err_t network_services_mqtt_connect(void)
{
    if (!network_services_is_running()) {
        return ESP_ERR_INVALID_STATE;
    }
    network_mqtt_config_t config;
    if (network_services_get_mqtt_config(&config) != ESP_OK ||
        !config.enabled || config.broker_url[0] == '\0') {
        return ESP_ERR_NOT_FOUND;
    }
    return start_mqtt_if_enabled();
}

esp_err_t network_services_mqtt_disconnect(void)
{
    return mqtt_client_disconnect();
}

int network_services_mqtt_publish(const char *topic, const char *data, int qos, bool retain)
{
    char default_topic[NETWORK_MQTT_TOPIC_MAX] = {0};
    if (topic == NULL || topic[0] == '\0') {
        network_mqtt_config_t config;
        if (network_services_get_mqtt_config(&config) != ESP_OK) {
            return -1;
        }
        strncpy(default_topic, config.publish_topic, sizeof(default_topic) - 1U);
        topic = default_topic;
    }
    if (data == NULL || topic[0] == '\0' || qos < 0 || qos > 2) {
        return -1;
    }
    return mqtt_client_publish(topic, data, qos, retain ? 1 : 0);
}

int network_services_mqtt_subscribe(const char *topic, int qos)
{
    char default_topic[NETWORK_MQTT_TOPIC_MAX] = {0};
    if (topic == NULL || topic[0] == '\0') {
        network_mqtt_config_t config;
        if (network_services_get_mqtt_config(&config) != ESP_OK) {
            return -1;
        }
        strncpy(default_topic, config.subscribe_topic, sizeof(default_topic) - 1U);
        topic = default_topic;
    }
    if (topic[0] == '\0' || qos < 0 || qos > 2) {
        return -1;
    }
    return mqtt_client_subscribe(topic, qos);
}
