/**
 * @file websocket_server.h
 * @brief WebSocket Server Interface
 */

#ifndef WEBSOCKET_SERVER_H
#define WEBSOCKET_SERVER_H

#ifdef __cplusplus
extern "C"
{
#endif

#include "esp_err.h"
#include "esp_http_server.h"
#include "wifi/wifi_events.h"
#include "predictive/predictive_monitor.h"

    /**
     * @brief Initialize WebSocket server subsystem
     * @return ESP_OK on success
     */
    esp_err_t websocket_server_init(void);

    /**
     * @brief Deinitialize WebSocket server
     * @return ESP_OK on success
     */
    esp_err_t websocket_server_deinit(void);

    /**
     * @brief Register WebSocket URI on an HTTP server
     * @param server HTTP server handle
     * @return ESP_OK on success
     */
    esp_err_t websocket_server_register(httpd_handle_t server);

    /**
     * @brief Unregister WebSocket URI
     * @param server HTTP server handle
     * @return ESP_OK on success
     */
    esp_err_t websocket_server_unregister(httpd_handle_t server);

    /**
     * @brief HTTPD close_fn for both listeners.
     *
     * Removes tracked WebSocket state and closes the socket. HTTPD does not
     * call close() itself when close_fn is set.
     */
    void websocket_server_session_closed(httpd_handle_t server, int fd);

    /**
     * @brief Broadcast status to all connected WebSocket clients
     * @param status Current WiFi status
     */
    void websocket_broadcast_status(const wifi_status_t *status);

    /** Broadcast the current inverter/battery/solar/load data to subscribers. */
    void websocket_broadcast_device_status(void);

    /** Broadcast advisory predictive-monitor state to authenticated subscribers. */
    void websocket_broadcast_predictive_status(const predictive_result_t *result);

    /** Broadcast OTA state/progress to authenticated subscribers. */
    void websocket_broadcast_ota_status(const char *state, int progress_percent,
                                        const char *available_version,
                                        const char *error_detail);

#ifdef __cplusplus
}
#endif

#endif /* WEBSOCKET_SERVER_H */