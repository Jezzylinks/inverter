#include "app/app_input.h"

#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "app/app_menu.h"
#include "sdkconfig.h"
#include "app/app_services.h"
#include "battery/battery_estimator.h"
#include "events/system_events.h"
#include "events/fault_log.h"
#include "lcd/error_log_scroll.h"
#include "system/system_error_codes.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "hardware/hardware_config.h"
#include "lcd/lcd.h"
#include "lcd/lcd_flash_queue.h"
#include "lcd/lcd_writer.h"
#include "system/utils.h"
#include "wifi/wifi_controller.h"
#include "server/network_services.h"
#include "security/change_pin_flow.h"
#include "security/factory_reset.h"
#include "security/security.h"
#include "system/system_state.h"
#include "utility/buzzer.h"
#include "utility/led.h"

#define APP_INPUT_TAG "APP_INPUT"
#define APP_SEQUENCE_TIMEOUT_MS 3000U

extern system_state_t sys_state;

/* A timed flash notification owns the LCD until it expires. Ignore all
 * navigation input during that interval so a save confirmation cannot be
 * overwritten or accidentally navigate away before the user sees it. */
static bool flash_message_blocks_input(void)
{
    if (!lcd_flash_is_active())
        return false;

    bool flash_screen;
    LCD_LOCK();
    flash_screen = (sys_lcd.screen == LCD_SCREEN_FLASH_MSG);
    LCD_UNLOCK();
    return flash_screen;
}

static void log_button_callback(const char *name,
                                const button_event_info_t *event_info,
                                bool system_ready)
{
#if defined(CONFIG_INVERTER_BUTTON_DIAGNOSTICS) && CONFIG_INVERTER_BUTTON_DIAGNOSTICS
    if (event_info != NULL)
    {
        ESP_LOGI(APP_INPUT_TAG, "CALLBACK %s event=%s ready=%d",
                 name, button_event_to_string(event_info->event),
                 system_ready);
    }
#else
    (void)name;
    (void)event_info;
    (void)system_ready;
#endif
}

static bool require_system_ready_for_inverter_action(const char *action)
{
    if (sys_state.system_ready)
    {
        return true;
    }

    ESP_LOGW(APP_INPUT_TAG, "Blocked %s: system not ready; POST/safety lock remains active",
             action != NULL ? action : "inverter action");
    lcd_flash_info("SYSTEM NOT READY", "CONTROL LOCKED  ", 1500U);
    post_buzzer_event(false);
    return false;
}

extern lcd_render_state_t sys_lcd;
extern battery_estimator_t bat_estimate;
extern SemaphoreHandle_t change_pin_mutex;
extern change_pin_ctx_t change_pin_ctx;

/* Format the value that was actually committed for the reusable settings
 * confirmation. Keep this in the input layer so every editor entry path uses
 * the same LCD feedback without changing persistence or apply semantics. */
static void format_saved_setting_value(const value_edit_context_t *ctx,
                                       char *out, size_t out_size)
{
    if (out == NULL || out_size == 0U)
        return;

    out[0] = '\0';
    if (ctx == NULL)
        return;

    switch (ctx->edit_type)
    {
    case VALUE_EDIT_NUMERIC:
        (void)snprintf(out, out_size, "%.*f %s",
                       ctx->decimal_places, ctx->current_value,
                       ctx->unit != NULL ? ctx->unit : "");
        break;
    case VALUE_EDIT_BOOL:
        (void)snprintf(out, out_size, "%s",
                       ctx->current_value != 0.0f ? "ON" : "OFF");
        break;
    case VALUE_EDIT_SELECT:
        if (ctx->options != NULL && ctx->selection_index >= 0 &&
            ctx->selection_index < ctx->max_selection)
            (void)snprintf(out, out_size, "%s",
                           ctx->options[ctx->selection_index]);
        break;
    case VALUE_EDIT_LIST:
        if (ctx->list != NULL && ctx->list_index >= 0 &&
            ctx->list_index < ctx->list_size)
            (void)snprintf(out, out_size, "%s", ctx->list[ctx->list_index]);
        break;
    default:
        break;
    }
}

static uint8_t s_ota_auth_selection = 1U;
static bool s_ota_pending_apply_auth = false;
static bool s_ota_pending_apply_authorized = false;
static uint32_t s_ota_pending_apply_authorized_at_ms = 0U;
static bool s_ota_feedback_active = false;
static bool s_wifi_settings_child_active = false;
static bool s_wifi_client_delete_confirmation = false;
static uint8_t s_wifi_client_delete_choice = 0U; /* 0=Delete, 1=Exit */
static uint8_t s_wifi_client_delete_index = 0U;

static void show_wifi_client_delete_confirmation(void)
{
    char rows[LCD_ROWS][LCD_LINE_SIZE];
    const char *row_ptrs[LCD_ROWS];
    uint8_t selected = s_wifi_client_delete_choice;
    uint8_t client_index = s_wifi_client_delete_index;
    char mac[18] = {0};

    LCD_LOCK();
    if (client_index < sys_lcd.wifi_clients.count)
    {
        snprintf(mac, sizeof(mac), "%s", sys_lcd.wifi_clients.mac[client_index]);
    }
    LCD_UNLOCK();

    for (uint8_t i = 0U; i < LCD_ROWS; ++i)
    {
        row_ptrs[i] = rows[i];
        snprintf(rows[i], LCD_LINE_SIZE, "%-*s", LCD_COLS, "");
    }

    if (lcd_geometry_is_20x4())
    {
        snprintf(rows[0], LCD_LINE_SIZE, "%-*s", LCD_COLS, "Delete AP Client?");
        snprintf(rows[1], LCD_LINE_SIZE, "%-*s", LCD_COLS, mac);
        snprintf(rows[2], LCD_LINE_SIZE, "%c%-*s", selected == 0U ? '>' : ' ', LCD_COLS - 1, "Delete");
        snprintf(rows[3], LCD_LINE_SIZE, "%c%-*s", selected == 1U ? '>' : ' ', LCD_COLS - 1, "Exit");
        lcd_show_menu_rows(row_ptrs, LCD_ROWS);
    }
    else
    {
        snprintf(rows[0], LCD_LINE_SIZE, "%c%-*.*s", '>', LCD_COLS - 1, LCD_COLS - 1, "Delete AP client");
        snprintf(rows[1], LCD_LINE_SIZE, "%c%s", selected == 0U ? '>' : ' ', selected == 0U ? "Delete" : "Exit");
        lcd_show_menu_rows(row_ptrs, 2U);
    }
}

static void begin_wifi_client_delete_confirmation(void)
{
    LCD_LOCK();
    if (sys_lcd.wifi_clients.count == 0U)
    {
        LCD_UNLOCK();
        return;
    }
    s_wifi_client_delete_index = sys_lcd.wifi_clients.selected;
    LCD_UNLOCK();
    s_wifi_client_delete_choice = 0U;
    s_wifi_client_delete_confirmation = true;
    show_wifi_client_delete_confirmation();
}

static void cancel_wifi_client_delete_confirmation(void)
{
    s_wifi_client_delete_confirmation = false;
    s_wifi_client_delete_choice = 0U;
}

static void handle_wifi_client_delete_confirmation_enter(void)
{
    if (s_wifi_client_delete_choice == 1U)
    {
        s_wifi_client_delete_confirmation = false;
        app_services_show_ap_clients();
        return;
    }

    const esp_err_t err = app_services_disconnect_ap_client_at(s_wifi_client_delete_index);
    s_wifi_client_delete_confirmation = false;
    if (err == ESP_OK)
    {
        app_services_show_ap_clients();
    }
    else
    {
        lcd_flash_message("Remove Failed", "Try again", 1200U);
        app_services_show_ap_clients();
    }
}

static void return_factory_reset_to_menu(void)
{
    const uint8_t selection = sys_state.menu_selection;
    factory_reset_cancel(&sys_lcd.factory_reset);
    sys_state.in_detail_view = false;
    sys_state.menu_state = MENU_FACTORY_RESET;
    sys_state.menu_selection = selection;
    sys_state.last_activity_time = esp_timer_get_time() / 1000;
    show_menu_screen(MENU_FACTORY_RESET, selection);
}

static void exit_factory_reset_to_home(void)
{
    factory_reset_cancel(&sys_lcd.factory_reset);
    sys_state.in_detail_view = false;
    sys_state.menu_state = MENU_NONE;
    sys_state.menu_selection = 0;
    clear_menu_history();
    go_to_main_screen();
}

static void exit_factory_reset_to_previous_menu(void)
{
    factory_reset_cancel(&sys_lcd.factory_reset);

    menu_state_t previous_menu;
    int previous_selection;
    if (pop_menu_history(&previous_menu, &previous_selection))
    {
        sys_state.menu_state = previous_menu;
        sys_state.menu_selection = previous_selection;
        sys_state.last_activity_time = esp_timer_get_time() / 1000;
        if (previous_menu == MENU_NONE)
        {
            go_to_main_screen();
        }
        else
        {
            show_menu_screen(previous_menu, previous_selection);
        }
    }
    else
    {
        exit_factory_reset_to_home();
    }
}

static void begin_ota_auth(uint8_t selection)
{
    s_ota_pending_apply_auth = false;
    s_ota_pending_apply_authorized = false;
    s_ota_pending_apply_authorized_at_ms = 0U;
    s_ota_auth_selection = selection;
    xSemaphoreTake(change_pin_mutex, portMAX_DELAY);
    change_pin_start_ex(&change_pin_ctx, CHANGE_PIN_MODE_VERIFY_ONLY);
    xSemaphoreGive(change_pin_mutex);

    sys_state.menu_state = MENU_SECURITY;
    sys_state.menu_selection = 0U;
    atomic_store(&sys_lcd.security.action, SECURITY_ACTION_OTA_AUTH);
    atomic_store(&sys_lcd.security.phase, SECURITY_PHASE_PIN_FLOW);
    sys_lcd.screen = LCD_SCREEN_SECURITY;
}

static void begin_ota_pending_apply_auth(void)
{
    begin_ota_auth(1U);
    s_ota_pending_apply_auth = true;
}

static void return_from_ota_auth(bool authenticated)
{
    const bool pending_apply_auth = s_ota_pending_apply_auth;
    s_ota_pending_apply_auth = false;

    atomic_store(&sys_lcd.security.phase, SECURITY_PHASE_IDLE);
    atomic_store(&sys_lcd.security.action, SECURITY_ACTION_NONE);
    sys_state.menu_state = MENU_OTA;
    sys_state.menu_selection = s_ota_auth_selection;
    lcd_flash_clear();

    if (pending_apply_auth)
    {
        /* PIN protects the destructive staged-image apply path. Keep the
         * pending prompt visible and require a fresh ENTER to actually apply. */
        s_ota_pending_apply_authorized = authenticated;
        s_ota_pending_apply_authorized_at_ms = authenticated
            ? (uint32_t)(esp_timer_get_time() / 1000LL) : 0U;
        app_services_show_ota_status_screen();
        return;
    }

    show_menu_screen(MENU_OTA, sys_state.menu_selection);
    if (authenticated)
    {
        (void)app_services_request_update_confirmation();
    }
}

extern void post_button_click_event(void);
extern void inverter_power_on(void);
extern void shutdown_inverter(void);
extern bool check_safety_conditions(void);
extern void inverter_show_last_start_error(void);
extern void enter_diagnostic_mode(void);
extern void exit_diagnostic_mode(void);
extern void perform_factory_reset(void);
extern void clear_settings(void);
extern void reload_default_settings(void);
extern bool save_settings(void);
extern void erase_logs(void);
extern void lcd_draw_diagnostics_screen(uint8_t index);
extern void lcd_show_memory_usage_diagnostic(void);
extern void lcd_draw_settings_view_screen(uint8_t index);
extern void lcd_show_monitoring_detail(const char *label, float value, const char *unit);
extern void enter_detail_view(menu_state_t parent_menu, int parent_selection);
extern void exit_detail_view(void);
extern void increase_value(bool fast_mode, bool precision_mode);
extern void decrease_value(bool fast_mode, bool precision_mode);
extern bool exit_value_edit_mode(bool save_changes);
extern void handle_value_confirmation(void);
extern void update_system_parameter(value_edit_context_t *config, float new_value);
extern value_edit_context_t *get_current_value_config(void);
extern float *get_current_value_pointer(void);
extern void lcd_show_factory_reset_screen(void);
extern void lcd_show_value_saved_screen(void);
extern void lcd_show_value_canceled_screen(void);
extern void lcd_show_value_edit_screen(void);
extern const char *get_error_string(uint32_t flags);
extern void edit_voltage_threshold(void);
extern void edit_current_limit(void);
extern void edit_frequency_range(void);
extern void edit_temperature_alarm(void);
extern void edit_system_timeout(void);
extern void edit_auto_shutdown(void);
extern void edit_scroll_enable(void);
extern void edit_scroll_speed(void);
extern void edit_battery_type(void);
extern void edit_battery_capacity(void);
extern void edit_battery_cutoff_voltage(void);
extern void edit_battery_capacity(void);
extern void edit_battery_voltage_system(void);
extern void edit_wifi_auto_rec(void);
extern void edit_wifi_auto_on(void);
extern void edit_sound_enable(void);
extern void edit_quiet_hours_enable(void);
extern void edit_quiet_hours_start(void);
extern void edit_quiet_hours_end(void);
extern void edit_utc_offset(void);
extern void edit_set_time_hour(void);
extern void edit_set_time_minute(void);

static bool ota_confirmation_is_pending(void)
{
    app_ota_status_t status;
    app_services_get_ota_status(&status);
    return status.confirmation_pending;
}

/*
 * A press that wakes the display from standby (or a transient fault screen)
 * belongs entirely to the wake action. One physical press produces several
 * events (PRESS, CLICK/DOUBLE_CLICK, LONG_PRESS, REPEAT, RELEASE), and on the
 * multi-click buttons the CLICK only arrives after RELEASE. Consuming just the
 * first event would let the rest of the press turn the home page or trigger an
 * action once the screen is already back on the home page. So the button is
 * latched and every remaining event of that press is swallowed. A PRESS that
 * carries click_count > 0 continues the same multi-click chain (a quick second
 * tap), so it is swallowed too; only a PRESS that starts a fresh chain ends the
 * latch and is handled normally.
 */
static bool s_wake_gesture_swallow[BTN_COUNT];

/* Consume the whole button press that wakes a display-only state. */
static bool consume_display_wakeup_event(const button_event_info_t *event_info)
{
    if (event_info == NULL || event_info->button_id >= BTN_COUNT)
    {
        return false;
    }

    const button_id_t button_id = event_info->button_id;

    if (s_wake_gesture_swallow[button_id])
    {
        if (event_info->event != BUTTON_EVENT_PRESS ||
            event_info->click_count > 0U)
        {
            sys_state.last_activity_time = event_info->timestamp_us / 1000;
            sys_state.flags.last_user_activity = xTaskGetTickCount();
            return true;
        }
        /* A press that starts a fresh chain: the waking gesture is over. */
        s_wake_gesture_swallow[button_id] = false;
    }

    bool wake_from_standby = false;
    bool wake = false;
    LCD_LOCK();
    wake_from_standby = (sys_lcd.screen == LCD_SCREEN_STANDBY);
    wake = wake_from_standby ||
           (sys_lcd.screen == LCD_SCREEN_FAULT && sys_lcd.fault.transient);
    LCD_UNLOCK();

    if (!wake)
    {
        return false;
    }

    s_wake_gesture_swallow[button_id] = true;
    sys_state.last_activity_time = event_info->timestamp_us / 1000;
    sys_state.flags.last_user_activity = xTaskGetTickCount();

    /* Waking from standby always lands on the first home page, whichever page
     * was showing before the display went idle. Reset before switching screens
     * so no frame of the old page is drawn. */
    if (wake_from_standby)
    {
        lcd_main_reset_page();
    }
    go_to_main_screen();
    return true;
}

static void handle_wifi_scan_move(bool up)
{
    uint8_t count = 0U;
    uint8_t selected = 0U;
    uint8_t top = 0U;
    LCD_LOCK();
    if (sys_lcd.screen != LCD_SCREEN_WIFI_SCAN)
    {
        LCD_UNLOCK();
        return;
    }
    count = sys_lcd.wifi_scan.count;
    selected = sys_lcd.wifi_scan.selected_index;
    top = sys_lcd.wifi_scan.top_index;
    LCD_UNLOCK();
    if (count == 0U)
    {
        return;
    }

    selected = up
                   ? (selected == 0U ? count - 1U : selected - 1U)
                   : (selected + 1U) % count;
    const uint8_t visible = lcd_geometry_is_20x4() ? 3U : 2U;
    if (selected < top)
    {
        top = selected;
    }
    else if (selected >= top + visible)
    {
        top = selected - visible + 1U;
    }
    lcd_update_wifi_selection(selected, top);
}

static void handle_wifi_clients_move(bool up)
{
    uint8_t count = 0U;
    uint8_t selected = 0U;
    LCD_LOCK();
    count = sys_lcd.wifi_clients.count;
    selected = sys_lcd.wifi_clients.selected;
    LCD_UNLOCK();
    if (count == 0U)
        return;
    selected = up
                   ? (selected == 0U ? count - 1U : selected - 1U)
                   : (selected + 1U) % count;
    lcd_update_wifi_client_selection(selected);
}

static void handle_wifi_password_char(bool up)
{
    static const char alphabet[] = " abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789!#$%&()*+,-./:;=?@[]_";
    char password[LCD_WIFI_PASSWORD_MAX_LEN + 1U] = {0};
    char current = 'a';
    uint8_t length = 0U;
    LCD_LOCK();
    current = sys_lcd.wifi_password.current_char;
    length = sys_lcd.wifi_password.length;
    strncpy(password, sys_lcd.wifi_password.password, sizeof(password) - 1U);
    LCD_UNLOCK();
    const char *found = strchr(alphabet, current);
    size_t index = found ? (size_t)(found - alphabet) : 1U;
    const size_t count = sizeof(alphabet) - 1U;
    index = up ? (index + count - 1U) % count : (index + 1U) % count;
    lcd_update_wifi_password(alphabet[index], password, length);
}

static void handle_wifi_password_append(void)
{
    char password[LCD_WIFI_PASSWORD_MAX_LEN + 1U] = {0};
    char current = 'a';
    uint8_t length = 0U;
    LCD_LOCK();
    current = sys_lcd.wifi_password.current_char;
    length = sys_lcd.wifi_password.length;
    strncpy(password, sys_lcd.wifi_password.password, sizeof(password) - 1U);
    LCD_UNLOCK();
    if (length >= LCD_WIFI_PASSWORD_MAX_LEN)
    {
        lcd_flash_message("Password full", "Double=connect", 900U);
        return;
    }
    password[length++] = current;
    password[length] = '\0';
    lcd_update_wifi_password(current, password, length);
}

static void handle_wifi_password_submit(void)
{
    const esp_err_t err = app_services_wifi_submit_password();
    if (err != ESP_OK && err != ESP_ERR_WIFI_CONN && err != ESP_ERR_INVALID_STATE)
    {
        lcd_flash_message("Connect failed", "Try again", 1200U);
    }
}

static void app_input_show_web_server_status(void)
{
    network_services_status_t services = {0};
    wifi_status_t wifi = {0};
    network_services_get_status(&services);
    (void)wifi_events_get_status_copy(&wifi);
    char ip[16] = "No IP";
    if (wifi_events_is_ap_active()) {
        esp_netif_t *ap_netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
        esp_netif_ip_info_t ap_ip = {0};
        if (ap_netif != NULL && esp_netif_get_ip_info(ap_netif, &ap_ip) == ESP_OK) {
            snprintf(ip, sizeof(ip), IPSTR, IP2STR(&ap_ip.ip));
        } else {
            snprintf(ip, sizeof(ip), "192.168.4.1");
        }
    } else if (wifi.got_ip) {
        snprintf(ip, sizeof(ip), IPSTR, IP2STR(&wifi.ip));
    }
#if LCD_GEOMETRY_20X4
    char rows[4][LCD_LINE_SIZE];
    const char *row_ptrs[4] = {rows[0], rows[1], rows[2], rows[3]};
    snprintf(rows[0], LCD_LINE_SIZE, "%-*s", LCD_COLS,
             services.http_running ? "WEB SERVER ONLINE" : "WEB SERVER OFFLINE");
    snprintf(rows[1], LCD_LINE_SIZE, "HTTP:%s HTTPS:%s",
             services.http_running ? "ON" : "OFF",
             services.https_running ? "ON" : "OFF");
    snprintf(rows[2], LCD_LINE_SIZE, "WebSocket: %s",
             services.websocket_running ? "ON" : "OFF");
    snprintf(rows[3], LCD_LINE_SIZE, "IP: %s", ip);
    lcd_show_menu_rows(row_ptrs, 4U);
#else
    char line1[LCD_LINE_SIZE];
    char line2[LCD_LINE_SIZE];
    /* Compact labels keep all three listeners and the active IP visible on
     * a 16x2 display: H=HTTP, T=HTTPS/TLS, W=WebSocket. */
    snprintf(line1, sizeof(line1), "H:%s T:%s W:%s",
             services.http_running ? "ON" : "--",
             services.https_running ? "ON" : "--",
             services.websocket_running ? "ON" : "--");
    /* A full IPv4 address needs 15 columns, so it gets no prefix. */
    snprintf(line2, sizeof(line2), "%s", ip);
    lcd_show_menu(line1, line2);
#endif
}

static void handle_wifi_menu_action(uint8_t selection)
{
    switch (app_menu_wifi_config_action_at(selection))
    {
    case APP_WIFI_MENU_TOGGLE:
        show_menu_screen(MENU_WIFI_CONFIG, selection);
        (void)app_services_set_wifi_enabled(!app_services_wifi_enabled());
        break;
    case APP_WIFI_MENU_STATUS:
        app_services_show_wifi_status();
        break;
    case APP_WIFI_MENU_CONNECT:
    {
        /* Avoid reopening the disconnect confirmation or submitting duplicate
         * station requests while a Wi-Fi operation is still active. */
        if (app_services_wifi_operation_in_progress()) {
            break;
        }
        const char *action_label = app_services_wifi_connect_action_label();
        if (strcmp(action_label, "Disconnect") == 0)
        {
            (void)app_services_wifi_request_disconnect();
        }
        else if (strncmp(action_label, "Connecting", 10U) != 0 &&
                 strncmp(action_label, "Disconnecting", 13U) != 0)
        {
            (void)app_services_wifi_reconnect();
        }
        /* A second ENTER while connecting is deliberately idempotent. */
        break;
    }
    case APP_WIFI_MENU_SCAN:
        (void)app_services_wifi_scan();
        break;
    case APP_WIFI_MENU_AP_CLIENTS:
        s_wifi_settings_child_active = true;
        app_services_show_ap_clients();
        break;
    case APP_WIFI_MENU_SETTINGS:
        s_wifi_settings_child_active = false;
        push_menu_history(MENU_WIFI_CONFIG, selection);
        sys_state.menu_state = MENU_WIFI_SETTINGS;
        sys_state.menu_selection = 0U;
        show_menu_screen(MENU_WIFI_SETTINGS, 0);
        break;
    case APP_WIFI_MENU_WEB_SERVER:
        enter_detail_view(MENU_WIFI_CONFIG, selection);
        app_input_show_web_server_status();
        break;
    default:
        break;
    }
}

static void handle_wifi_settings_action(uint8_t selection)
{
    switch (app_menu_wifi_settings_action_at(selection))
    {
    case APP_WIFI_SETTINGS_SAVED_NETWORK:
        s_wifi_settings_child_active = false;
        (void)app_services_wifi_request_forget_saved();
        break;
    case APP_WIFI_SETTINGS_MODE:
        if (!app_services_wifi_mode_edit_active())
        {
            const esp_err_t err = app_services_wifi_mode_edit_begin();
            if (err != ESP_OK)
            {
                lcd_flash_message("Mode Unavailable", "Try again", 1200U);
                break;
            }
            s_wifi_settings_child_active = true;
            show_menu_screen(MENU_WIFI_SETTINGS, selection);
        }
        else
        {
            const esp_err_t err = app_services_wifi_mode_edit_confirm();
            if (err != ESP_OK)
            {
                lcd_flash_message("Mode Not Saved", "Try again", 1200U);
            }
            else
            {
                s_wifi_settings_child_active = false;
            }
        }
        break;
    case APP_WIFI_SETTINGS_DHCP:
        s_wifi_settings_child_active = false;
        (void)app_services_wifi_toggle_dhcp();
        show_menu_screen(MENU_WIFI_SETTINGS, selection);
        break;
    case APP_WIFI_SETTINGS_AP_CLIENTS:
        s_wifi_settings_child_active = true;
        app_services_show_ap_clients();
        break;
    default:
        break;
    }
}

static bool ota_operation_active(app_ota_state_t state)
{
    /* The published state alone can be stale; also require the OTA service
     * lifecycle (or an active check) to confirm the operation is running. */
    return (state == APP_OTA_CHECKING ||
            state == APP_OTA_PREPARING ||
            state == APP_OTA_DOWNLOADING ||
            state == APP_OTA_VERIFYING) &&
           app_services_ota_lifecycle_active();
}
/* Return from an OTA status/menu Back action without allowing the flash
 * expiry path to restore the screen that was visible before the action.
 * The menu is made current before the existing no-update feedback is queued,
 * so its auto-captured return target is always the OTA menu. */
static void return_to_ota_menu_after_back(void)
{
    app_ota_status_t status;

    /* Back dismisses a previous failure so the next check starts fresh. */
    app_services_ota_clear_error();
    app_services_get_ota_status(&status);
    s_ota_feedback_active = false;
    sys_state.menu_state = MENU_OTA;
    if (sys_state.menu_selection >= 3U) {
        sys_state.menu_selection = 0U;
    }
    show_menu_screen(MENU_OTA, sys_state.menu_selection);

    /* A genuinely active operation stays untouched. For an idle or
     * terminated operation, retain the established flash message and let it
     * expire back to the OTA menu. */
    if (!ota_operation_active(status.state)) {
        s_ota_feedback_active = true;
        (void)app_services_request_cancel_update();
    }
}
/* Power on an OTA stage (menu, status, prompts) with no update running:
 * go to the Main Menu (its Firmware Update item), via the normal history. */
static void exit_ota_to_main_menu(void)
{
    app_services_ota_clear_error();
    s_ota_feedback_active = false;
    s_ota_pending_apply_authorized = false;
    s_ota_pending_apply_authorized_at_ms = 0U;
    s_ota_pending_apply_auth = false;

    menu_state_t prev = MAIN_MENU;
    int prev_sel = 4;
    if (!pop_menu_history(&prev, &prev_sel) || prev == MENU_NONE)
    {
        prev = MAIN_MENU;
        prev_sel = 4;
    }
    sys_state.menu_state = prev;
    sys_state.menu_selection = prev_sel;
    sys_state.last_activity_time = esp_timer_get_time() / 1000;
    show_menu_screen(prev, prev_sel);
}

/* The OTA menu's Exit item and the physical Back button leave the OTA menu
 * for the Main Menu. With no update running the existing "No Update Running /
 * Current kept" flash is kept; it expires onto the Main Menu. A running update
 * is never cancelled by leaving the menu. */
static void exit_ota_menu_via_back(void)
{
    app_ota_status_t status;
    app_services_get_ota_status(&status);
    const bool active = ota_operation_active(status.state);

    exit_ota_to_main_menu();
    if (!active)
    {
        (void)app_services_request_cancel_update();
    }
}

static void show_ota_entry_screen(void)
{
    app_ota_status_t status;
    app_services_get_ota_status(&status);
    if (ota_operation_active(status.state))
    {
        s_ota_feedback_active = true;
        app_services_show_ota_status_screen();
    }
    else
    {
        s_ota_feedback_active = false;
        show_menu_screen(MENU_OTA, sys_state.menu_selection);
    }
}

static void handle_ota_menu_action(uint8_t selection)
{
    switch (selection)
    {
    case 0:
        s_ota_feedback_active = true;
        (void)app_services_check_for_update(true);
        break;
    case 1:
    {
        s_ota_feedback_active = true;
        app_ota_status_t ota_status;
        app_services_get_ota_status(&ota_status);

        /* The user has already authenticated and started this transaction.
         * Install while busy must return straight to progress, never reopen
         * the PIN flow or show an intervening flash message. */
        if (ota_operation_active(ota_status.state)) {
            app_services_show_ota_status_screen();
            break;
        }
        /* A staged image is already verified. Open its action prompt directly;
         * do not require the OTA PIN a second time just to resume/defer it. */
        if (ota_status.state == APP_OTA_PENDING_APPLY ||
            ota_status.state == APP_OTA_DELETE_CONFIRM ||
            app_services_update_pending()) {
            app_services_show_ota_status_screen();
            break;
        }
        if (ota_status.state == APP_OTA_ERROR)
        {
            (void)app_services_check_for_update(true);
            break;
        }

        /*
         * Run the Wi-Fi prerequisite before entering the OTA PIN flow.  If
         * Wi-Fi is OFF, app_services_request_update_confirmation() creates
         * only the Wi-Fi prerequisite prompt and returns; it does not bypass
         * the existing authentication path.
         */
        if (ota_status.update_available &&
            !wifi_controller_is_connected() &&
            !app_services_wifi_enabled())
        {
            (void)app_services_request_update_confirmation();
            break;
        }

        if (sys_state.security.enabled && security_is_ready())
        {
            begin_ota_auth(selection);
        }
        else
        {
            (void)app_services_request_update_confirmation();
        }
        break;
    }
    case 2:
    {
        app_ota_status_t ota_status;
        app_services_get_ota_status(&ota_status);
        if (ota_operation_active(ota_status.state))
        {
            /* Item reads "Cancel Update" while running: ask to confirm. */
            s_ota_feedback_active = true;
            (void)app_services_request_cancel_update();
        }
        else
        {
            /* Exit: leave for the Main Menu (previous failure cleared, flash
             * kept). */
            exit_ota_menu_via_back();
        }
        break;
    }
    default:
        break;
    }
}

/* ── handle_power_button_event() ─────────────────────────────────────────── */
void handle_power_button_event(button_event_info_t *event_info,
                               void *user_data)
{
    log_button_callback("Power", event_info, sys_state.system_ready);

    /* Startup owns the panel until the final boot screen is released. */
    if (lcd_is_startup_active())
    {
        return;
    }

    if (flash_message_blocks_input())
    {
        return;
    }

    if (consume_display_wakeup_event(event_info))
    {
        return;
    }

    sys_state.last_activity_time = event_info->timestamp_us / 1000;
    sys_state.flags.last_user_activity = xTaskGetTickCount();

    if (event_info->event == BUTTON_EVENT_PRESS)
    {
        post_button_click_event();
    }
    int64_t current_time = event_info->timestamp_us / 1000;

    /* Never let the power button interrupt an in-progress factory reset.
     * The erase/format sequence must run to completion undisturbed. */
    if (atomic_load(&sys_lcd.factory_reset.phase) == FACTORY_PHASE_PROGRESS)
    {
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        app_services_wifi_prerequisite_pending())
    {
        app_services_cancel_wifi_prerequisite();
        exit_ota_to_main_menu();
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK && ota_confirmation_is_pending())
    {
        (void)app_services_cancel_update();
        exit_ota_to_main_menu();
        return;
    }

    /* Power while an OTA check/update is running cancels it entirely, but only
     * after confirmation: ENTER confirms (existing handler), Back or Power
     * dismisses the prompt and the update continues. */
    if (event_info->event == BUTTON_EVENT_CLICK &&
        app_services_ota_cancel_confirmation_pending())
    {
        app_services_cancel_cancel_update();
        show_menu_screen(MENU_OTA, sys_state.menu_selection);
        return;
    }
    if (event_info->event == BUTTON_EVENT_CLICK &&
        (sys_state.menu_state == MENU_OTA || sys_lcd.screen == LCD_SCREEN_OTA))
    {
        app_ota_status_t ota_status;
        app_services_get_ota_status(&ota_status);
        if (ota_operation_active(ota_status.state))
        {
            (void)app_services_request_cancel_update();
            return;
        }
        /* No update running: Power on any OTA stage goes to the Main Menu.
         * (The OTA PIN stage keeps its existing behaviour.) */
        if (atomic_load(&sys_lcd.security.action) != SECURITY_ACTION_OTA_AUTH)
        {
            exit_ota_to_main_menu();
            return;
        }
    }

    if (sys_state.menu_state == MENU_FACTORY_RESET &&
        atomic_load(&sys_lcd.factory_reset.phase) == FACTORY_RESET_PIN_ENTRY)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            exit_factory_reset_to_home();
        }
        return;
    }

    switch (event_info->event)
    {

    case BUTTON_EVENT_CLICK:
    {
        if (app_services_wifi_scan_is_active())
        {
            (void)app_services_wifi_scan_cancel();
        }
        /* Cancel the active edit, then continue through the normal power
         * path so the power button always returns to the whole main page. */
        /* Always forget an abandoned edit/confirmation/detail operation before
         * continuing. The power button is the full-page exit. */
        exit_value_edit_mode(false);
        sys_state.in_confirmation_screen = false;
        sys_state.in_info_screen = false;
        if (sys_state.in_detail_view)
        {
            sys_state.in_detail_view = false;
            sys_state.inverter.inverter_state = sys_state.pre_detail_inverter_state;
        }
        /* P4: exit diagnostic mode */
        if (sys_state.inverter.inverter_state == INVERTER_DIAGNOSTIC)
        {
            exit_diagnostic_mode();
            sys_state.power_button_sequence_count = 0;
            break;
        }
        /* P5: close menu and clear any pending factory-reset session. */
        if (sys_state.menu_state != MENU_NONE)
        {
            factory_reset_cancel(&sys_lcd.factory_reset);
            sys_state.menu_state = MENU_NONE;
            sys_state.menu_selection = 0;
            sys_state.in_detail_view = false;
            clear_menu_history();
            go_to_main_screen();
            break;
        }
        /* P6: contextual main screen */
        sys_state.power_button_sequence_count = 0;
        clear_menu_history();
        switch (sys_state.inverter.inverter_state)
        {
        case INVERTER_ON:
        case INVERTER_STARTING:
            go_to_main_screen();
            break;
        case INVERTER_STANDBY:
        {
            uint8_t pct = (uint8_t)battery_estimator_get_soc(&bat_estimate);
            lcd_show_standby(sys_state.inverter.battery.voltage, pct,
                             sys_state.inverter.connected);
            break;
        }
        case INVERTER_FAULT:
        {
            char r0[LCD_LINE_SIZE], r1[LCD_LINE_SIZE];
            snprintf(r0, LCD_LINE_SIZE, "%-*s", LCD_COLS, "** FAULT ACTIVE ");
            snprintf(r1, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS,
                     get_error_string(sys_state.error.error_flags));
            lcd_show_fault(r0, r1);
            vTaskDelay(pdMS_TO_TICKS(2000));
            go_to_main_screen();
            break;
        }
        default:
            go_to_main_screen();
            break;
        }
        break;
    } /* end BUTTON_EVENT_CLICK */

    case BUTTON_EVENT_LONG_PRESS:
    {

        /* A power hold abandons any setting edit; it must never leave a
         * stale option that can be reopened after the power operation. */
        if (sys_state.value_edit_mode)
            exit_value_edit_mode(false);
        if (sys_state.inverter.inverter_state == INVERTER_DIAGNOSTIC)
        {
            exit_diagnostic_mode();
            break;
        }
        /* Confirmed factory reset via triple-click + hold */
        if (sys_state.menu_state == MENU_FACTORY_RESET &&
            sys_state.power_button_sequence_count > 0)
        {
            sys_state.power_button_sequence_count = 0;
            clear_menu_history();
            lcd_show_factory_progress(0);
            vTaskDelay(pdMS_TO_TICKS(500));
            perform_factory_reset();
            break;
        }
        if (sys_state.menu_state != MENU_NONE)
        {
            sys_state.menu_state = MENU_NONE;
            sys_state.menu_selection = 0;
            sys_state.in_detail_view = false;
            clear_menu_history();
        }
        switch (sys_state.inverter.inverter_state)
        {
        case INVERTER_OFF:
        case INVERTER_STANDBY:
            if (require_system_ready_for_inverter_action("inverter enable"))
            {
                inverter_power_on();
                if (sys_state.inverter.inverter_state != INVERTER_ON &&
                    sys_state.inverter.inverter_state != INVERTER_STARTING)
                {
                    const uint32_t fault_flags = (uint32_t)sys_state.error.error_flags;
                    fault_log_add(FAULT_SEV_FAULT, FAULT_SRC_OTHER,
                                  (float)fault_flags,
                                  fault_flags != 0U
                                      ? get_error_string(sys_state.error.error_flags)
                                      : "Inverter failed to start");
                    /* inverter_power_on() already displays the detailed
                     * start error when it enters INVERTER_FAULT. */
                    if (sys_state.inverter.inverter_state != INVERTER_FAULT)
                    {
                        inverter_show_last_start_error();
                    }
                }
            }
            break;
        case INVERTER_ON:
        case INVERTER_STARTING:
            /* shutdown_inverter() already sets menu_state = MENU_NONE and
             * redraws the main screen — don't stomp on that afterward. */
            shutdown_inverter();
            break;
        case INVERTER_FAULT:
            if (!require_system_ready_for_inverter_action("fault recovery enable"))
            {
                break;
            }
            lcd_show_fault("Clearing fault  ", "Please wait...  ");
            vTaskDelay(pdMS_TO_TICKS(1000));
            sys_state.error.error_flags &= (ERR_EEPROM | ERR_FAN_FAIL);
            sys_state.inverter.inverter_state = INVERTER_OFF;
            if (check_safety_conditions())
            {
                inverter_power_on();
                if (sys_state.inverter.inverter_state == INVERTER_ON)
                    gpio_set_level(GPIO_POWER_RELAY, 1);
            }
            else
            {
                sys_state.inverter.inverter_state = INVERTER_FAULT;
                sys_state.inverter.inverter_active = false;
                sys_state.output_enabled = false;
                led_set_inverter_active(false);
                inverter_show_last_start_error();
                post_buzzer_event(false);
                return;
            }
            break;
        default:
            break;
        }
        break;
    }

    case BUTTON_EVENT_DOUBLE_CLICK:
    {
        ESP_LOGI("POWER BUTTON", "Button clicked twice");
        if (sys_state.value_edit_mode)
            exit_value_edit_mode(false);
        if (sys_state.inverter.inverter_state == INVERTER_ON ||
            sys_state.inverter.inverter_state == INVERTER_STARTING)
        {
            /* was 10000ms — every other flash in this file is ~1500ms */
            lcd_flash_info("Stop inverter   ", "before diag!    ", 1500);
            break;
        }
        if (sys_state.inverter.inverter_state != INVERTER_DIAGNOSTIC)
        {
            sys_state.in_detail_view = false;
            sys_state.in_confirmation_screen = false;
            sys_state.value_edit_mode = false;
            sys_state.value_changed = false;
            sys_state.pending_confirmation = false;
            clear_menu_history();
            enter_diagnostic_mode();
        }
        else
        {
            exit_diagnostic_mode();
        }
        sys_state.power_button_sequence_count = 0;
        break;
    }

    case BUTTON_EVENT_TRIPLE_CLICK:
    {
        ESP_LOGI("POWER BUTTON", "Clicked three times");
        if (sys_state.inverter.inverter_state == INVERTER_ON ||
            sys_state.inverter.inverter_state == INVERTER_STARTING)
        {
            lcd_flash_info("Stop inverter   ", "before reset!   ", 1500);
            break;
        }
        if (sys_state.inverter.inverter_state == INVERTER_DIAGNOSTIC)
            exit_diagnostic_mode();
        if (sys_state.value_edit_mode)
            exit_value_edit_mode(false);
        sys_state.in_detail_view = false;
        sys_state.in_confirmation_screen = false;
        push_menu_history(sys_state.menu_state, sys_state.menu_selection);
        sys_state.menu_state = MENU_FACTORY_RESET;
        sys_state.menu_selection = 0;
        sys_state.power_button_sequence_count = 1;
        sys_state.power_sequence_start_time = current_time;
        lcd_show_confirm("FACTORY RESET?  ", "Confirm reset?  ");
        break;
    }

    default:
        break;
    }

    /* Factory reset confirmation timeout */
    if (sys_state.power_button_sequence_count > 0 &&
        (current_time - sys_state.power_sequence_start_time) > APP_SEQUENCE_TIMEOUT_MS)
    {
        sys_state.power_button_sequence_count = 0;
        menu_state_t prev;
        int prev_sel;
        if (pop_menu_history(&prev, &prev_sel))
        {
            sys_state.menu_state = prev;
            sys_state.menu_selection = prev_sel;
        }
        else
        {
            sys_state.menu_state = MENU_NONE;
            sys_state.menu_selection = 0;
        }
        factory_reset_cancel(&sys_lcd.factory_reset);
        go_to_main_screen();
    }

    sys_state.last_activity_time = current_time;
}

/* ── display_menu_state() ───────────────────────────────────────────────── */
menu_state_t display_menu_state(void)
{
    const char *r0, *r1;
    switch (sys_state.menu_state)
    {
    case MENU_NONE:
        r0 = "Main Screen     ";
        r1 = "                ";
        break;
    case MAIN_MENU:
        r0 = "Main Menu       ";
        r1 = "                ";
        break;
    case MENU_SETTINGS:
        r0 = "Settings        ";
        r1 = "                ";
        break;
    case MENU_MONITORING:
        r0 = "Monitoring      ";
        r1 = "                ";
        break;
    case MENU_DIAGNOSTIC:
        r0 = "Diagnostic      ";
        r1 = "                ";
        break;
    case MENU_FACTORY_RESET:
        r0 = "Factory Reset?  ";
        r1 = "Confirm reset?  ";
        break;
    case MENU_WIFI_CONFIG:
        r0 = "WiFi Config     ";
        r1 = "                ";
        break;
    default:
        r0 = "Unknown Menu    ";
        r1 = "                ";
        break;
    }
    lcd_show_menu(r0, r1);
    vTaskDelay(pdMS_TO_TICKS(1500));
    return sys_state.menu_state;
}

// ENTER/MENU BUTTON - Navigate menus and enter/confirm values
/* ── handle_enter_menu_button_event() ──────────────────────────────────── */

void handle_enter_menu_button_event(button_event_info_t *event_info,
                                    void *user_data)
{
    log_button_callback("Enter/Menu", event_info, sys_state.system_ready);

    if (event_info->event == BUTTON_EVENT_CLICK)
    {
        const uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000LL);
        const uint64_t event_ms = event_info->timestamp_us > 0
                                      ? (uint64_t)event_info->timestamp_us / 1000ULL
                                      : now_ms;
        ESP_LOGI(APP_INPUT_TAG, "ENTER click delivered after %llums",
                 (unsigned long long)(now_ms >= event_ms ? now_ms - event_ms : 0U));
    }

    if (atomic_load(&sys_lcd.factory_reset.phase) == FACTORY_PHASE_PROGRESS)
    {
        return;
    }

    /* Do not emit click events or allow navigation while startup owns the LCD. */
    if (lcd_is_startup_active())
    {
        return;
    }

    if (flash_message_blocks_input())
    {
        return;
    }

    if (event_info->event == BUTTON_EVENT_PRESS)
    {
        post_button_click_event();
    }

    if (consume_display_wakeup_event(event_info))
    {
        return;
    }

    sys_state.last_activity_time = event_info->timestamp_us / 1000;
    sys_state.flags.last_user_activity = xTaskGetTickCount();

    /* Error-log selection and definition reading are separate states.
     * Short ENTER opens the selected error definition; long ENTER returns
     * to the scrollable log list. UP/DOWN are handled by error_log_scroll. */
    if (sys_state.in_detail_view &&
        sys_state.menu_state == MENU_DIAGNOSTIC &&
        sys_state.menu_selection == 1U) {
        if (event_info->event == BUTTON_EVENT_CLICK) {
            if (!error_log_scroll_is_detail())
                error_log_scroll_select_detail();
            return;
        }
        if (event_info->event == BUTTON_EVENT_LONG_PRESS) {
            error_log_scroll_return_to_list();
            return;
        }
        if (event_info->event != BUTTON_EVENT_PRESS &&
            event_info->event != BUTTON_EVENT_RELEASE) {
            return;
        }
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        app_services_wifi_prerequisite_pending())
    {
        (void)app_services_confirm_wifi_prerequisite();
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK && ota_confirmation_is_pending())
    {
        (void)app_services_confirm_update();
        return;
    }
    if (event_info->event == BUTTON_EVENT_CLICK &&
        app_services_ota_cancel_confirmation_pending())
    {
        (void)app_services_confirm_cancel_update();
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        app_services_wifi_forget_confirmation_pending())
    {
        (void)app_services_wifi_confirm_forget_saved();
        return;
    }
    if (event_info->event == BUTTON_EVENT_CLICK &&
        app_services_wifi_disconnect_confirmation_pending())
    {
        (void)app_services_wifi_confirm_disconnect();
        return;
    }

    /* ── Factory reset PIN gate (intercept before everything else) ── */
    if (sys_state.menu_state == MENU_FACTORY_RESET &&
        atomic_load(&sys_lcd.factory_reset.phase) == FACTORY_RESET_PIN_ENTRY)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            factory_reset_handle_pin_entry(&sys_lcd.factory_reset, BTN_ENTER);
        }
        return;
    }

    if (sys_state.menu_state == MENU_SECURITY)
    {
        security_phase_t phase = atomic_load(&sys_lcd.security.phase);

        if (phase == SECURITY_PHASE_VIEW_STATUS)
        {
            atomic_store(&sys_lcd.security.phase, SECURITY_PHASE_IDLE);
            atomic_store(&sys_lcd.security.action, SECURITY_ACTION_NONE);
            return;
        }

        if (phase == SECURITY_PHASE_PIN_FLOW)
        {
            if (event_info->event != BUTTON_EVENT_CLICK)
            {
                return;
            }

            bool flow_done = false;

            xSemaphoreTake(change_pin_mutex, portMAX_DELAY);
            const security_action_t security_action =
                atomic_load(&sys_lcd.security.action);
            switch (security_action)
            {
            case SECURITY_ACTION_CHANGE_PIN:
            case SECURITY_ACTION_RESET_PIN:
            case SECURITY_ACTION_OTA_AUTH:
                flow_done = change_pin_handle_button(&change_pin_ctx, BTN_ENTER);
                break;
            default:
                flow_done = true;
                break;
            }
            xSemaphoreGive(change_pin_mutex);

            if (flow_done)
            {
                const bool ota_authenticated =
                    security_action == SECURITY_ACTION_OTA_AUTH &&
                    change_pin_ctx.phase == CHANGE_PIN_SUCCESS;
                if (security_action == SECURITY_ACTION_OTA_AUTH)
                {
                    return_from_ota_auth(ota_authenticated);
                }
                else
                {
                    atomic_store(&sys_lcd.security.phase, SECURITY_PHASE_IDLE);
                    atomic_store(&sys_lcd.security.action, SECURITY_ACTION_NONE);
                    sys_lcd.screen = LCD_SCREEN_SECURITY;
                }
            }
            return;
        }
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_CONNECTING)
    {
        /* The connection screen is intentionally non-interactive while the
         * controller is connecting or showing its terminal result. Enter
         * must not fall through to the parent Wi-Fi menu; Back owns exit. */
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_PASSWORD)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            handle_wifi_password_append();
        }
        else if (event_info->event == BUTTON_EVENT_LONG_PRESS)
        {
            handle_wifi_password_submit();
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_NETWORK_DETAILS)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            uint8_t page = 0U;
            LCD_LOCK();
            page = sys_lcd.wifi_network_detail.page;
            LCD_UNLOCK();
            /* The first ENTER on a selected network must start the action:
             * open networks connect; secured networks open password entry. */
            (void)page;
            (void)app_services_wifi_connect_selected(0U);
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_SCAN)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            lcd_wifi_scan_stage_t stage;
            uint8_t selected;
            uint8_t count;
            LCD_LOCK();
            stage = sys_lcd.wifi_scan.stage;
            selected = sys_lcd.wifi_scan.selected_index;
            count = sys_lcd.wifi_scan.count;
            LCD_UNLOCK();
            if (stage == LCD_WIFI_SCAN_SCANNING && count == 0U)
            {
                /* Nothing to select yet: ENTER only stops the scan. */
                (void)app_services_wifi_scan_cancel();
            }
            else if (stage == LCD_WIFI_SCAN_FAILED || count == 0U)
            {
                (void)app_services_wifi_scan();
            }
            else
            {
                /* One selection is enough, also while the list is still live:
                 * open networks connect, secured networks ask for a password. */
                (void)app_services_wifi_connect_selected(selected);
            }
        }
        return;
    }

    if (s_wifi_client_delete_confirmation)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            handle_wifi_client_delete_confirmation_enter();
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_CLIENTS)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            begin_wifi_client_delete_confirmation();
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_STATUS)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            uint8_t page;
            LCD_LOCK();
            page = sys_lcd.wifi_status.page;
            LCD_UNLOCK();
            lcd_update_wifi_status_page((uint8_t)(page + 1U));
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_OTA)
    {
        if (event_info->event != BUTTON_EVENT_CLICK)
        {
            return;
        }
        lcd_ota_view_state_t ota_view;
        LCD_LOCK();
        ota_view = sys_lcd.ota.state;
        LCD_UNLOCK();

        if (ota_view == LCD_OTA_VIEW_DELETE_CONFIRM)
        {
            const esp_err_t delete_err = app_services_delete_pending_update();
            if (delete_err == ESP_OK) {
                show_menu_screen(MENU_OTA, 0U);
                lcd_flash_info_to("UPDATE DELETED", "CHECK TO REDOWNLOAD",
                                  1800U, LCD_SCREEN_MENU);
            } else {
                ESP_LOGE(APP_INPUT_TAG, "Could not fully erase staged OTA image: %s",
                         esp_err_to_name(delete_err));
                if (app_services_update_pending()) {
                    lcd_flash_warning_to("DELETE FAILED", "UPDATE KEPT",
                                         1800U, LCD_SCREEN_OTA);
                } else {
                    show_menu_screen(MENU_OTA, 0U);
                    lcd_flash_warning_to("ERASE FAILED", "UPDATE NOT PENDING",
                                         1800U, LCD_SCREEN_MENU);
                }
            }
            return;
        }

        if (ota_view == LCD_OTA_VIEW_PENDING_APPLY)
        {
            /* The background manifest check may have replaced this prompt with
             * a newer release. Never apply based on a stale LCD snapshot. */
            if (!app_services_update_pending())
            {
                s_ota_pending_apply_authorized = false;
                app_services_show_ota_status_screen();
                return;
            }
            if (app_services_pending_manifest_check_active())
            {
                lcd_flash_info_to("VERIFYING UPDATE", "PLEASE WAIT",
                                  1200U, LCD_SCREEN_OTA);
                return;
            }

            /* Never hash a megabyte-scale image in the button callback.
             * The background preflight must have verified it before PIN/apply. */
            if (!ota_service_pending_image_verified())
            {
                app_services_show_ota_status_screen();
                if (app_services_pending_manifest_check_active())
                {
                    lcd_flash_info_to("VERIFYING UPDATE", "PLEASE WAIT",
                                      1200U, LCD_SCREEN_OTA);
                }
                else
                {
                    lcd_flash_info_to("UPDATE NOT READY", "VERIFY RETRY",
                                      1600U, LCD_SCREEN_OTA);
                }
                return;
            }

            /* Applying a staged image can interrupt inverter output. Require
             * authentication at apply time, including after a boot reminder.
             * A PIN grant expires after 30 seconds and cannot survive a prompt
             * timeout or an abandoned apply attempt. */
            const uint32_t auth_now_ms =
                (uint32_t)(esp_timer_get_time() / 1000LL);
            const bool pending_auth_fresh = s_ota_pending_apply_authorized &&
                (uint32_t)(auth_now_ms - s_ota_pending_apply_authorized_at_ms) <= 30000U;
            if (sys_state.security.enabled && security_is_ready() && !pending_auth_fresh)
            {
                s_ota_pending_apply_authorized = false;
                s_ota_pending_apply_authorized_at_ms = 0U;
                begin_ota_pending_apply_auth();
                return;
            }
            s_ota_pending_apply_authorized = false;
            s_ota_pending_apply_authorized_at_ms = 0U;

            ESP_LOGI(APP_INPUT_TAG, "Pending OTA passed background SHA-256 preflight");
            if (sys_state.inverter.inverter_state == INVERTER_ON ||
                sys_state.inverter.inverter_state == INVERTER_STARTING)
            {
                shutdown_inverter();
            }
            if (sys_state.output_enabled ||
                sys_state.inverter.inverter_state == INVERTER_ON ||
                sys_state.inverter.inverter_state == INVERTER_STARTING)
            {
                lcd_flash_info_to("SHUTDOWN FAILED", "UPDATE NOT APPLIED",
                                  2000U, LCD_SCREEN_OTA);
                return;
            }
            const esp_err_t apply_err = app_services_apply_pending_update();
            if (apply_err != ESP_OK)
            {
                ESP_LOGE(APP_INPUT_TAG, "Could not select pending OTA image: %s",
                         esp_err_to_name(apply_err));
                lcd_flash_info_to("UPDATE NOT APPLIED", "CURRENT KEPT",
                                  2000U, LCD_SCREEN_OTA);
                return;
            }
            lcd_flash_info_to("UPDATE SELECTED", "RESTARTING SAFELY",
                              1000U, LCD_SCREEN_OTA);
            vTaskDelay(pdMS_TO_TICKS(1000U));
            esp_restart();
            return;
        }

        if (ota_view == LCD_OTA_VIEW_AVAILABLE)
        {
            if (sys_state.security.enabled && security_is_ready())
            {
                begin_ota_auth(1U);
            }
            else
            {
                (void)app_services_request_update_confirmation();
            }
        }
        else
        {
            /*
             * ENTER on any informational/progress page returns to the OTA
             * menu without cancelling a running transfer. AVAILABLE is the
             * only view where ENTER confirms the install flow above.
             */
            s_ota_feedback_active = false;
            sys_state.menu_state = MENU_OTA;
            if (sys_state.menu_selection >= 3U) {
                sys_state.menu_selection = 0U;
            }
            show_menu_screen(MENU_OTA, sys_state.menu_selection);
        }
        return;
    }

    /* Standby is intentionally idle. Enter is the only control that changes
     * its information page; Up/Down and timer-driven rotation do nothing. */
    if (event_info->event == BUTTON_EVENT_CLICK &&
        sys_state.menu_state == MENU_NONE &&
        sys_state.inverter.inverter_state == INVERTER_STANDBY)
    {
        lcd_standby_next_page();
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        sys_state.menu_state == MENU_NONE &&
        sys_lcd.screen == LCD_SCREEN_MAIN)
    {
        lcd_main_next_page();
        return;
    }

    switch (event_info->event)
    {

    case BUTTON_EVENT_CLICK:
        /* Value edit save */

        if (sys_state.value_edit_mode)
        {
            if (sys_state.pending_confirmation)
            {
                handle_value_confirmation();
            }
            else
            {
                const menu_state_t parent_menu = sys_state.menu_state;
                const int parent_selection = sys_state.menu_selection;
                const bool had_changes = sys_state.value_changed;
                value_edit_context_t *edit_ctx = sys_state.current_value_type;
                const bool wifi_async_save =
                    edit_ctx != NULL && edit_ctx->label != NULL &&
                    strcmp(edit_ctx->label, "WiFi") == 0;
                char saved_value[LCD_LINE_SIZE] = {0};
                char saved_label[LCD_LINE_SIZE] = {0};
                if (edit_ctx != NULL)
                {
                    (void)snprintf(saved_label, sizeof(saved_label), "%s",
                                   edit_ctx->label != NULL ? edit_ctx->label : "Setting");
                    format_saved_setting_value(edit_ctx, saved_value,
                                               sizeof(saved_value));
                }
                const bool saved = exit_value_edit_mode(true);
                show_menu_screen(parent_menu, parent_selection);
                if (!saved)
                {
                    lcd_flash_warning_to("Save Failed", "Previous restored",
                                         1400U, LCD_SCREEN_MENU);
                }
                else if (had_changes && !wifi_async_save)
                {
                    lcd_flash_saved(saved_label[0] != '\0' ? saved_label : "Setting",
                                    saved_value);
                }
                else if (!had_changes)
                {
                    lcd_flash_message("No Changes Made", "Setting unchanged", 1000U);
                }
            }
            break;
        }

        if (sys_state.menu_state == MENU_FACTORY_RESET &&
            atomic_load(&sys_lcd.factory_reset.phase) == FACTORY_PHASE_CONFIRM)
        {
            const char *done_msg = "                ";
            switch (atomic_load(&sys_lcd.factory_reset.action))
            {
            case FACTORY_ACTION_RESET_ALL:
                ESP_LOGI(APP_INPUT_TAG, "Factory reset confirmed by user");
                atomic_store(&sys_lcd.factory_reset.phase, FACTORY_PHASE_PROGRESS);
                atomic_store(&sys_lcd.factory_reset.progress_pct, 0);
                perform_factory_reset();
                atomic_store(&sys_lcd.factory_reset.phase, FACTORY_PHASE_DONE);
                break;

            case FACTORY_ACTION_CLEAR_SETTINGS:
                ESP_LOGI(APP_INPUT_TAG, "Clear Settings confirmed by user");
                atomic_store(&sys_lcd.factory_reset.phase, FACTORY_PHASE_PROGRESS);
                atomic_store(&sys_lcd.factory_reset.progress_pct, 0);
                clear_settings();
                reload_default_settings();
                save_settings();
                atomic_store(&sys_lcd.factory_reset.progress_pct, 100);
                post_buzzer_event(true);
                sys_state.power_button_sequence_count = 0;
                atomic_store(&sys_lcd.factory_reset.phase, FACTORY_PHASE_DONE);
                done_msg = "Settings Cleared";
                break;

            case FACTORY_ACTION_ERASE_LOGS:
                ESP_LOGI(APP_INPUT_TAG, "Erase Logs confirmed by user");
                atomic_store(&sys_lcd.factory_reset.phase, FACTORY_PHASE_PROGRESS);
                atomic_store(&sys_lcd.factory_reset.progress_pct, 0);
                erase_logs();
                atomic_store(&sys_lcd.factory_reset.phase, FACTORY_PHASE_DONE);
                done_msg = "Logs Erased     ";
                break;

            default:
                break;
            }

            factory_reset_cancel(&sys_lcd.factory_reset);
            sys_state.menu_state = MENU_NONE;
            sys_state.menu_selection = 0;
            clear_menu_history();
            go_to_main_screen();
            (void)done_msg;
            break;
        }

        /* Menu navigation */
        switch (sys_state.menu_state)
        {
        case MAIN_MENU:
        {
            menu_state_t next = MENU_NONE;
            switch (sys_state.menu_selection)
            {
            case 0:
                next = MENU_SETTINGS;
                break;
            case 1:
                next = MENU_MONITORING;
                break;
            case 2:
                next = MENU_DIAGNOSTIC;
                break;
            case 3:
                next = MENU_WIFI_CONFIG;
                break;
            case 4:
                next = MENU_OTA;
                break;
            case 5:
                next = MENU_FACTORY_RESET;
                break;
            case 6:
                next = MENU_SECURITY;
                break;
            case 7:
                next = MENU_SYSTEM_INFO;
                break;
            }
            if (next != MENU_NONE)
            {
                push_menu_history(sys_state.menu_state, sys_state.menu_selection);
                sys_state.menu_state = next;
                sys_state.menu_selection = 0;
                if (next == MENU_OTA)
                {
                    show_ota_entry_screen();
                }
                else
                {
                    show_menu_screen(next, sys_state.menu_selection);
                }

                if (next == MENU_SYSTEM_INFO)
                {
                    lcd_draw_settings_view_screen(0);
                }
            }
            break;
        }

        case MENU_SETTINGS:
            /* Rows are sorted A-Z; the table that owns the labels also owns
             * the editor each row opens. */
            app_menu_settings_edit(sys_state.menu_selection);
            break;

        case MENU_MONITORING:

            if (sys_state.menu_selection < 8)
            {
                enter_detail_view(MENU_MONITORING, sys_state.menu_selection);
                switch (sys_state.menu_selection)
                {
                case 0:
                    lcd_show_monitoring_detail("Voltage", sys_state.inverter.output_voltage, "V");
                    break;
                case 1:
                    lcd_show_monitoring_detail("Current", sys_state.actual_current, "A");
                    break;
                case 2:
                    lcd_show_monitoring_detail("Frequency", sys_state.inverter.output_frequency, "Hz");
                    break;
                case 3:
                    lcd_show_monitoring_detail("Temperature", sys_state.actual_temperature, "C");
                    break;
                case 4:
                    lcd_show_monitoring_detail("Power Factor", sys_state.power_factor, "");
                    break;
                case 5:
                    lcd_show_monitoring_detail("Efficiency", sys_state.efficiency, "%");
                    break;
                case 6:
                    lcd_show_monitoring_detail("Battery SOC", battery_estimator_get_soc(&bat_estimate), "%");
                    break;
                case 7:
                    lcd_show_monitoring_detail("Battery Ah", battery_estimator_get_remaining_ah(&bat_estimate), "Ah");
                    break;
                }
            }
            break;

        case MENU_DIAGNOSTIC:
        {
            int cnt = 0;
            const menu_item_t *items = get_menu_items(MENU_DIAGNOSTIC, &cnt);
            if (!items || sys_state.menu_selection >= (uint8_t)cnt)
                break;
            enter_detail_view(MENU_DIAGNOSTIC, sys_state.menu_selection);
            if (sys_state.menu_selection == 1U)
            {
                error_log_scroll_enter();
            }
            else if (sys_state.menu_selection == 5U)
            {
                lcd_show_memory_usage_diagnostic();
            }
            else
            {
                lcd_draw_diagnostics_screen(sys_state.menu_selection);
            }
            break;
        }

        case MENU_WIFI_CONFIG:
            handle_wifi_menu_action(sys_state.menu_selection);
            break;

        case MENU_WIFI_SETTINGS:
            handle_wifi_settings_action(sys_state.menu_selection);
            break;

        case MENU_OTA:
            handle_ota_menu_action(sys_state.menu_selection);
            break;

        case MENU_FACTORY_RESET:
            if (atomic_load(&sys_lcd.factory_reset.phase) == FACTORY_PHASE_DONE)
            {
                sys_lcd.screen = LCD_SCREEN_MAIN;
                factory_reset_cancel(&sys_lcd.factory_reset);
                break;
            }
            else if (atomic_load(&sys_lcd.factory_reset.phase) == FACTORY_PHASE_IDLE)
            {
                sys_lcd.screen = LCD_SCREEN_FACTORY_RESET;
            }

            switch (sys_state.menu_selection)
            {
            case 0:
                factory_reset_begin(&sys_lcd.factory_reset, FACTORY_ACTION_RESET_ALL);
                break;
            case 1:
                factory_reset_begin(&sys_lcd.factory_reset, FACTORY_ACTION_CLEAR_SETTINGS);
                break;
            case 2:
                factory_reset_begin(&sys_lcd.factory_reset, FACTORY_ACTION_ERASE_LOGS);
                break;
            }
            pin_entry_reset(&sys_lcd.factory_reset.pin_ctx);
            atomic_store(&sys_lcd.factory_reset.phase, FACTORY_RESET_PIN_ENTRY);
            sys_lcd.screen = LCD_SCREEN_FACTORY_RESET;
            break;

        case MENU_SECURITY:
        {

            switch (sys_state.menu_selection)
            {
            case 0: /* Change PIN */
            {
                xSemaphoreTake(change_pin_mutex, portMAX_DELAY);
                change_pin_start_ex(&change_pin_ctx, CHANGE_PIN_MODE_SET_NEW);
                xSemaphoreGive(change_pin_mutex);

                atomic_store(&sys_lcd.security.action, SECURITY_ACTION_CHANGE_PIN);
                atomic_store(&sys_lcd.security.phase, SECURITY_PHASE_PIN_FLOW);

                /* Force-change flag: if PIN is still factory default, flash a
                 * reminder so the user knows why they're being prompted. */
                if (security_pin_change_required())
                {
                    lcd_flash_info("Set your PIN    ", "Default is 0000 ", 1500);
                }
                break;
            }

            case 1: /* View PIN status */
            {
                atomic_store(&sys_lcd.security.action, SECURITY_ACTION_VIEW_STATUS);
                atomic_store(&sys_lcd.security.phase, SECURITY_PHASE_VIEW_STATUS);
                break;
            }

            case 2: /* Reset PIN to factory default (0000) */
            {
                xSemaphoreTake(change_pin_mutex, portMAX_DELAY);
                change_pin_start_ex(&change_pin_ctx, CHANGE_PIN_MODE_RESET_DEFAULT);
                xSemaphoreGive(change_pin_mutex);

                atomic_store(&sys_lcd.security.action, SECURITY_ACTION_RESET_PIN);
                atomic_store(&sys_lcd.security.phase, SECURITY_PHASE_PIN_FLOW);
                break;
            }

            default:
                break;
            }
            break; /* end case MENU_SECURITY */
        }
        default:
            break;
        }
        break;
    case BUTTON_EVENT_LONG_PRESS:
        switch (sys_state.menu_state)
        {
        case MENU_NONE:
            /* Always opens the Main Menu, regardless of inverter state. */
            sys_state.menu_state = MAIN_MENU;
            sys_state.menu_selection = 0;
            show_menu_screen(MAIN_MENU, 0);
            break;
        case MAIN_MENU:
        {
            menu_state_t next = MENU_NONE;
            switch (sys_state.menu_selection)
            {
            case 0:
                next = MENU_SETTINGS;
                break;
            case 1:
                next = MENU_MONITORING;
                sys_lcd.screen = LCD_SCREEN_MONITORING_DETAIL;
                break;
            case 2:
                next = MENU_DIAGNOSTIC;
                sys_lcd.screen = LCD_SCREEN_DIAGNOSTIC;
                break;
            case 3:
                next = MENU_WIFI_CONFIG;
                break;
            case 4:
                next = MENU_OTA;
                break;
            case 5:
                next = MENU_FACTORY_RESET;
                sys_lcd.screen = LCD_SCREEN_FACTORY_RESET;
                break;
            }
            if (next != MENU_NONE)
            {
                push_menu_history(sys_state.menu_state, sys_state.menu_selection);
                sys_state.menu_state = next;
                sys_state.menu_selection = 0;
                if (next == MENU_OTA)
                {
                    show_ota_entry_screen();
                }
                else
                {
                    show_menu_screen(next, 0);
                }
            }
            break;
        }

        case MENU_MONITORING:
            if (sys_state.menu_selection < 8)
            {
                enter_detail_view(MENU_MONITORING, sys_state.menu_selection);
                switch (sys_state.menu_selection)
                {
                case 0:
                    lcd_show_monitoring_detail("Voltage", sys_state.inverter.output_voltage, "V");
                    break;
                case 1:
                    lcd_show_monitoring_detail("Current", sys_state.actual_current, "A");
                    break;
                case 2:
                    lcd_show_monitoring_detail("Frequency", sys_state.inverter.output_frequency, "Hz");
                    break;
                case 3:
                    lcd_show_monitoring_detail("Temperature", sys_state.actual_temperature, "C");
                    break;
                case 4:
                    lcd_show_monitoring_detail("Power Factor", sys_state.power_factor, "");
                    break;
                case 5:
                    lcd_show_monitoring_detail("Efficiency", sys_state.efficiency, "%");
                    break;
                case 6:
                    lcd_show_monitoring_detail("Battery SOC", battery_estimator_get_soc(&bat_estimate), "%");
                    break;
                case 7:
                    lcd_show_monitoring_detail("Battery Ah", battery_estimator_get_remaining_ah(&bat_estimate), "Ah");
                    break;
                }
            }
            break;
        case MENU_DIAGNOSTIC:
        {
            int cnt = 0;
            const menu_item_t *items = get_menu_items(MENU_DIAGNOSTIC, &cnt);
            if (!items || sys_state.menu_selection >= (uint8_t)cnt)
                break;
            enter_detail_view(MENU_DIAGNOSTIC, sys_state.menu_selection);
            if (sys_state.menu_selection == 1U)
            {
                error_log_scroll_enter();
            }
            else if (sys_state.menu_selection == 5U)
            {
                lcd_show_memory_usage_diagnostic();
            }
            else
            {
                lcd_draw_diagnostics_screen(sys_state.menu_selection);
            }
            break;
        }
        case MENU_WIFI_CONFIG:
            handle_wifi_menu_action(sys_state.menu_selection);
            break;
        case MENU_WIFI_SETTINGS:
            handle_wifi_settings_action(sys_state.menu_selection);
            break;
        case MENU_OTA:
            handle_ota_menu_action(sys_state.menu_selection);
            break;
        case MENU_FACTORY_RESET:
            atomic_store(&sys_lcd.factory_reset.phase, FACTORY_PHASE_CONFIRM);
            lcd_show_factory_reset_screen();
            break;
        default:
            break;
        }
        break; /* BUTTON_EVENT_LONG_PRESS */

    case BUTTON_EVENT_DOUBLE_CLICK:

        if (sys_state.value_edit_mode && sys_state.pending_confirmation)
        {
            value_edit_context_t *config = get_current_value_config();
            float *current_value = get_current_value_pointer();
            if (config && current_value)
            {
                update_system_parameter(config, *current_value);
                sys_state.value_changed = true;
                exit_value_edit_mode(true);
                show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
                /* The updated menu value is the success feedback. */
            }
        }
        else if (sys_state.menu_state == MAIN_MENU)
        {
            push_menu_history(sys_state.menu_state, sys_state.menu_selection);
            sys_state.menu_state = MENU_MONITORING;
            sys_state.menu_selection = 0;
            show_menu_screen(MENU_MONITORING, 0);
        }
        break;

    default:
        break;
    } // switch(event_info->event)
    ESP_LOGI("CONFIRM", "End  of program");
    sys_state.last_activity_time = event_info->timestamp_us / 1000;
}

/* ── acceleration tiers ──────────────────────────────────────────────────
 * Returns which increase_value() flags to use based on how long
 * the button has been continuously held.
 */
static void get_accel_step(int64_t hold_duration_ms, bool *fast, bool *big)
{
    if (hold_duration_ms < 800)
    {
        *fast = false;
        *big = false; /* normal speed */
    }
    else if (hold_duration_ms < 2500)
    {
        *fast = true;
        *big = false; /* ramping up   */
    }
    else
    {
        *fast = true;
        *big = true; /* max speed    */
    }
}

// Up button event handler - Advanced value increase
/* ── handle_up_button_event() ──────────────────────────────────────────── */
void handle_up_button_event(button_event_info_t *event_info,
                            void *user_data)
{
    log_button_callback("Up", event_info, sys_state.system_ready);
    if (lcd_is_startup_active())
    {
        return;
    }

    if (flash_message_blocks_input())
    {
        return;
    }

    if (consume_display_wakeup_event(event_info))
    {
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        sys_lcd.screen == LCD_SCREEN_OTA)
    {
        lcd_ota_view_state_t view;
        LCD_LOCK();
        view = sys_lcd.ota.state;
        LCD_UNLOCK();
        if (view == LCD_OTA_VIEW_PENDING_APPLY) {
            (void)app_services_show_pending_delete_confirmation();
            return;
        }
        if (view == LCD_OTA_VIEW_DELETE_CONFIRM) return;
    }

    sys_state.last_activity_time = event_info->timestamp_us / 1000;
    sys_state.flags.last_user_activity = xTaskGetTickCount();

    if (event_info->event == BUTTON_EVENT_PRESS)
    {
        post_button_click_event();
    }
    int64_t current_time = event_info->timestamp_us / 1000;
    if (sys_state.menu_state == MENU_WIFI_SETTINGS &&
        sys_state.menu_selection == (uint8_t)app_menu_wifi_settings_mode_index() &&
        app_services_wifi_mode_edit_active() &&
        event_info->event == BUTTON_EVENT_CLICK)
    {
        (void)app_services_wifi_mode_edit_step(+1);
        show_menu_screen(MENU_WIFI_SETTINGS, sys_state.menu_selection);
        return;
    }

    value_edit_context_t *config = get_current_value_config();

    // handle_up_button_event():
    if (sys_state.menu_state == MENU_FACTORY_RESET &&
        atomic_load(&sys_lcd.factory_reset.phase) == FACTORY_RESET_PIN_ENTRY)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            factory_reset_handle_pin_entry(&sys_lcd.factory_reset, BTN_UP);
        }
        return;
    }

    // When in security mode
    if (sys_state.menu_state == MENU_SECURITY &&
        atomic_load(&sys_lcd.security.phase) == SECURITY_PHASE_PIN_FLOW)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            xSemaphoreTake(change_pin_mutex, portMAX_DELAY);
            change_pin_handle_button(&change_pin_ctx, BTN_UP);
            xSemaphoreGive(change_pin_mutex);
        }
        return; // Up just adjusts the current PIN digit -- never finishes the flow
    }

    if (sys_state.in_detail_view &&
        sys_state.menu_state == MENU_DIAGNOSTIC &&
        sys_state.menu_selection == 1U)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            error_log_scroll_prev();
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_PASSWORD)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            handle_wifi_password_char(true);
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_NETWORK_DETAILS)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            uint8_t page = 0U;
            LCD_LOCK();
            page = sys_lcd.wifi_network_detail.page;
            LCD_UNLOCK();
            lcd_update_wifi_network_detail_page(page == 0U ? 2U : (uint8_t)(page - 1U));
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_SCAN)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            handle_wifi_scan_move(true);
        }
        return;
    }

    if (s_wifi_client_delete_confirmation)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            s_wifi_client_delete_choice = s_wifi_client_delete_choice == 0U ? 1U : 0U;
            show_wifi_client_delete_confirmation();
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_CLIENTS)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            handle_wifi_clients_move(true);
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_STATUS)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            uint8_t page;
            LCD_LOCK();
            page = sys_lcd.wifi_status.page;
            LCD_UNLOCK();
            lcd_update_wifi_status_page((uint8_t)(page + 1U));
        }
        return;
    }

    // View Settings screen -- scroll through g_settings[] with wraparound
    if (sys_state.menu_state == MENU_SYSTEM_INFO)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            sys_state.menu_selection =
                (sys_state.menu_selection + 1) % (uint8_t)app_settings_count();
            lcd_draw_settings_view_screen(sys_state.menu_selection);
        }
        return;
    }

    switch (event_info->event)
    {
    case BUTTON_EVENT_CLICK:
        // Reset flashed info if any
        if (sys_state.value_edit_mode)
        {
            switch (config->edit_type)
            {
            case VALUE_EDIT_NUMERIC:
                ESP_LOGI("VALUE EDIT", "Increasing numeric value");
                increase_value(false, false);
                break;
            case VALUE_EDIT_SELECT:
                if (config->max_selection > 0)
                {
                    config->selection_index =
                        (config->selection_index + 1) % config->max_selection;
                    config->current_value = (float)config->selection_index;
                    sys_state.value_changed = true;
                }
                break;
            case VALUE_EDIT_BOOL:
                config->current_value = (config->current_value != 0.0f) ? 0.0f : 1.0f;
                sys_state.value_changed = true;
                break;
            case VALUE_EDIT_LIST:
                config->list_index =
                    (config->list_index + 1) % config->list_size;
                sys_state.value_changed = true;
                break;
            default:
                break;
            }
            lcd_show_value_edit_screen();
        }
        else if (sys_state.menu_state == MENU_DIAGNOSTIC &&
                 !sys_state.in_detail_view)
        {
            int n = 0;
            const menu_item_t *items = get_menu_items(MENU_DIAGNOSTIC, &n);
            if (!items || n == 0)
                break;
            sys_state.menu_selection =
                (sys_state.menu_selection == 0) ? n - 1
                                                : sys_state.menu_selection - 1;
            sys_state.detail_parent_selection = sys_state.menu_selection;
            sys_state.detail_parent_menu = MENU_DIAGNOSTIC;
            show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
        }
        else if (sys_state.menu_state == MENU_FACTORY_RESET && !sys_state.in_detail_view)
        {
            int n = 0;
            const menu_item_t *items = get_menu_items(MENU_FACTORY_RESET, &n);
            if (!items || n == 0)
                break;
            sys_state.menu_selection =
                (sys_state.menu_selection == 0) ? n - 1
                                                : sys_state.menu_selection - 1;
            sys_state.detail_parent_selection = sys_state.menu_selection;
            sys_state.detail_parent_menu = MENU_FACTORY_RESET;
            show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
        }
        else if (!sys_state.in_detail_view && sys_state.menu_state != MENU_NONE)
        {
            int n = 0;
            const menu_item_t *items = get_menu_items(sys_state.menu_state, &n);
            if (items && n > 0)
            {
                sys_state.menu_selection =
                    (sys_state.menu_selection == 0) ? n - 1
                                                    : sys_state.menu_selection - 1;
                show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
            }
        }
        break;

    case BUTTON_EVENT_DOUBLE_CLICK:
        if (sys_state.value_edit_mode)
        {
            increase_value(false, true);
            lcd_show_value_edit_screen();
        }
        else if (sys_state.in_detail_view &&
                 sys_state.menu_state == MENU_DIAGNOSTIC)
        {
            sys_state.menu_selection = 0;
            sys_state.detail_parent_selection = 0;
            lcd_draw_diagnostics_screen(0);
        }
        else if (sys_state.in_detail_view)
        {
            exit_detail_view();
        }
        else if (sys_state.menu_state != MENU_NONE)
        {
            sys_state.menu_selection = 0;
            show_menu_screen(sys_state.menu_state, 0);
        }
        break;

    case BUTTON_EVENT_LONG_PRESS:
        if (sys_state.value_edit_mode && config != NULL &&
            config->edit_type == VALUE_EDIT_NUMERIC)
        {
            sys_state.hold_start_time = current_time;
            sys_state.repeat_count = 0;
            sys_state.fast_increment_active = false;
            increase_value(false, false);
            lcd_show_value_edit_screen();
        }
        else if (sys_state.value_edit_mode)
        {
            /* Hold adjustment is disabled for selection/boolean editors. */
        }
        else if (sys_state.in_detail_view &&
                 sys_state.menu_state == MENU_DIAGNOSTIC)
        {
            sys_state.menu_selection = 0;
            sys_state.detail_parent_selection = 0;
            lcd_draw_diagnostics_screen(0);
        }
        else if (sys_state.in_detail_view)
        {
            exit_detail_view();
        }
        /* Holding UP outside a numerical editor is intentionally inert. */
        break;

    case BUTTON_EVENT_REPEAT:
        /* Hold-repeat is reserved for numerical value editing only. */
        if (sys_state.value_edit_mode && config != NULL &&
            config->edit_type == VALUE_EDIT_NUMERIC)
        {
            if (sys_state.hold_start_time == 0)
                sys_state.hold_start_time = current_time;

            int64_t held_ms = current_time - sys_state.hold_start_time;
            bool fast, big;
            get_accel_step(held_ms, &fast, &big);

            sys_state.repeat_count++;
            sys_state.fast_increment_active = fast;
            increase_value(fast, big);
            lcd_show_value_edit_screen();
        }
        break;

    case BUTTON_EVENT_RELEASE:
        sys_state.repeat_count = 0;
        sys_state.fast_increment_active = false;
        sys_state.hold_start_time = 0;
        break;

    default:
        break;
    }

    sys_state.last_activity_time = current_time;
    sys_state.last_increment_time = current_time;
}

// Down button event handler - Advanced value decrease
/* ── handle_down_button_event() ─────────────────────────────────────────── */
void handle_down_button_event(button_event_info_t *event_info,
                              void *user_data)
{
    log_button_callback("Down", event_info, sys_state.system_ready);
    if (lcd_is_startup_active())
    {
        return;
    }

    if (flash_message_blocks_input())
    {
        return;
    }

    if (consume_display_wakeup_event(event_info))
    {
        return;
    }

    sys_state.last_activity_time = event_info->timestamp_us / 1000;
    sys_state.flags.last_user_activity = xTaskGetTickCount();

    if (event_info->event == BUTTON_EVENT_PRESS)
    {
        post_button_click_event();
    }
    int64_t current_time = event_info->timestamp_us / 1000;
    if (sys_state.menu_state == MENU_WIFI_SETTINGS &&
        sys_state.menu_selection == (uint8_t)app_menu_wifi_settings_mode_index() &&
        app_services_wifi_mode_edit_active() &&
        event_info->event == BUTTON_EVENT_CLICK)
    {
        (void)app_services_wifi_mode_edit_step(-1);
        show_menu_screen(MENU_WIFI_SETTINGS, sys_state.menu_selection);
        return;
    }

    value_edit_context_t *config = get_current_value_config();

    if (sys_state.menu_state == MENU_FACTORY_RESET &&
        atomic_load(&sys_lcd.factory_reset.phase) == FACTORY_RESET_PIN_ENTRY)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            factory_reset_handle_pin_entry(&sys_lcd.factory_reset, BTN_DOWN);
        }
        return;
    }

    // When the user is in security mode
    if (sys_state.menu_state == MENU_SECURITY &&
        atomic_load(&sys_lcd.security.phase) == SECURITY_PHASE_PIN_FLOW)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            xSemaphoreTake(change_pin_mutex, portMAX_DELAY);
            change_pin_handle_button(&change_pin_ctx, BTN_DOWN);
            xSemaphoreGive(change_pin_mutex);
        }
        return;
    }

    if (sys_state.in_detail_view &&
        sys_state.menu_state == MENU_DIAGNOSTIC &&
        sys_state.menu_selection == 1U)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            error_log_scroll_next();
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_PASSWORD)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            handle_wifi_password_char(false);
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_NETWORK_DETAILS)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            uint8_t page = 0U;
            LCD_LOCK();
            page = sys_lcd.wifi_network_detail.page;
            LCD_UNLOCK();
            lcd_update_wifi_network_detail_page((uint8_t)((page + 1U) % 3U));
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_SCAN)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            handle_wifi_scan_move(false);
        }
        return;
    }

    if (s_wifi_client_delete_confirmation)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            s_wifi_client_delete_choice = s_wifi_client_delete_choice == 0U ? 1U : 0U;
            show_wifi_client_delete_confirmation();
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_CLIENTS)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            handle_wifi_clients_move(false);
        }
        return;
    }

    if (sys_lcd.screen == LCD_SCREEN_WIFI_STATUS)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            uint8_t page;
            LCD_LOCK();
            page = sys_lcd.wifi_status.page;
            LCD_UNLOCK();
            lcd_update_wifi_status_page((uint8_t)(page + 2U));
        }
        return;
    }

    // View Settings screen -- scroll through g_settings[] with wraparound
    if (sys_state.menu_state == MENU_SYSTEM_INFO)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            sys_state.menu_selection =
                (sys_state.menu_selection == 0)
                    ? (uint8_t)app_settings_count() - 1
                    : sys_state.menu_selection - 1;
            lcd_draw_settings_view_screen(sys_state.menu_selection);
        }
        return;
    }

    switch (event_info->event)
    {
    case BUTTON_EVENT_CLICK:
        if (sys_state.value_edit_mode)
        {
            switch (config->edit_type)
            {
            case VALUE_EDIT_NUMERIC:
                decrease_value(false, false);
                break;
            case VALUE_EDIT_SELECT:
                if (config->max_selection > 0)
                {
                    config->selection_index =
                        (config->selection_index > 0)
                            ? config->selection_index - 1
                            : config->max_selection - 1;
                    config->current_value = (float)config->selection_index;
                    sys_state.value_changed = true;
                }
                break;
            case VALUE_EDIT_BOOL:
                config->current_value = (config->current_value != 0.0f) ? 0.0f : 1.0f;
                sys_state.value_changed = true;
                break;
            case VALUE_EDIT_LIST:
                config->list_index =
                    (config->list_index > 0)
                        ? config->list_index - 1
                        : config->list_size - 1;
                sys_state.value_changed = true;
                break;
            default:
                break;
            }
            lcd_show_value_edit_screen();
        }
        else if (sys_state.menu_state == MENU_DIAGNOSTIC &&
                 !sys_state.in_detail_view)
        {
            int n = 0;
            const menu_item_t *items = get_menu_items(MENU_DIAGNOSTIC, &n);
            if (!items || n == 0)
                break;
            sys_state.menu_selection =
                (sys_state.menu_selection + 1) % n;
            sys_state.detail_parent_selection = sys_state.menu_selection;
            sys_state.detail_parent_menu = MENU_DIAGNOSTIC;
            show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
        }
        else if (sys_state.menu_state == MENU_FACTORY_RESET && !sys_state.in_detail_view)
        {
            int n = 0;
            const menu_item_t *items = get_menu_items(MENU_FACTORY_RESET, &n);
            if (!items || n == 0)
                break;
            sys_state.menu_selection =
                (sys_state.menu_selection + 1) % n;
            sys_state.detail_parent_selection = sys_state.menu_selection;
            sys_state.detail_parent_menu = MENU_FACTORY_RESET;
            show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
        }
        else if (!sys_state.in_detail_view && sys_state.menu_state != MENU_NONE)
        {
            int n = 0;
            const menu_item_t *items = get_menu_items(sys_state.menu_state, &n);
            if (items && n > 0)
            {
                sys_state.menu_selection =
                    (sys_state.menu_selection + 1) % n;
                show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
            }
        }
        break;

    case BUTTON_EVENT_DOUBLE_CLICK:
        if (sys_state.value_edit_mode)
        {
            decrease_value(false, true);
            lcd_show_value_edit_screen();
        }
        else if (sys_state.in_detail_view &&
                 sys_state.menu_state == MENU_DIAGNOSTIC)
        {
            int n = 0;
            const menu_item_t *items = get_menu_items(MENU_DIAGNOSTIC, &n);
            if (items && n > 0)
            {
                sys_state.menu_selection = n - 1;
                sys_state.detail_parent_selection = n - 1;
                lcd_draw_diagnostics_screen(sys_state.menu_selection);
            }
        }
        else if (sys_state.in_detail_view)
        {
            exit_detail_view();
        }
        else if (sys_state.menu_state != MENU_NONE)
        {
            int n = 0;
            const menu_item_t *items = get_menu_items(sys_state.menu_state, &n);
            if (items && n > 0)
            {
                sys_state.menu_selection = n - 1;
                show_menu_screen(sys_state.menu_state, n - 1);
            }
        }
        break;

    case BUTTON_EVENT_LONG_PRESS:
        if (sys_state.value_edit_mode && config != NULL &&
            config->edit_type == VALUE_EDIT_NUMERIC)
        {
            sys_state.hold_start_time = current_time;
            sys_state.repeat_count = 0;
            sys_state.fast_increment_active = false;
            decrease_value(false, false);
            lcd_show_value_edit_screen();
        }
        else if (sys_state.value_edit_mode)
        {
            /* Hold adjustment is disabled for selection/boolean editors. */
        }
        else if (sys_state.in_detail_view &&
                 sys_state.menu_state == MENU_DIAGNOSTIC)
        {
            int n = 0;
            const menu_item_t *items = get_menu_items(MENU_DIAGNOSTIC, &n);
            if (items && n > 0)
            {
                sys_state.menu_selection = n - 1;
                sys_state.detail_parent_selection = n - 1;
                lcd_draw_diagnostics_screen(sys_state.menu_selection);
            }
        }
        else if (sys_state.in_detail_view)
        {
            exit_detail_view();
        }
        /* Holding DOWN outside a numerical editor is intentionally inert. */
        break;

    case BUTTON_EVENT_REPEAT:
        /* Hold-repeat is reserved for numerical value editing only. */
        if (sys_state.value_edit_mode && config != NULL &&
            config->edit_type == VALUE_EDIT_NUMERIC)
        {
            if (sys_state.hold_start_time == 0)
                sys_state.hold_start_time = current_time;

            int64_t held_ms = current_time - sys_state.hold_start_time;
            bool fast, big;
            get_accel_step(held_ms, &fast, &big);

            sys_state.repeat_count++;
            sys_state.fast_increment_active = fast;
            decrease_value(fast, big);
            lcd_show_value_edit_screen();
        }
        break;

    case BUTTON_EVENT_RELEASE:
        sys_state.repeat_count = 0;
        sys_state.fast_increment_active = false;
        sys_state.hold_start_time = 0;
        break;

    default:
        break;
    }

    sys_state.last_activity_time = current_time;
    sys_state.last_increment_time = current_time;
}

/* ── handle_back_button_event() ─────────────────────────────────────────── */
void handle_back_button_event(button_event_info_t *event_info,
                              void *user_data)
{
    log_button_callback("Back", event_info, sys_state.system_ready);
    if (lcd_is_startup_active())
    {
        return;
    }

    if (flash_message_blocks_input())
    {
        return;
    }

    if (consume_display_wakeup_event(event_info))
    {
        return;
    }

    sys_state.last_activity_time = event_info->timestamp_us / 1000;
    sys_state.flags.last_user_activity = xTaskGetTickCount();

    if (event_info->event == BUTTON_EVENT_PRESS)
    {
        post_button_click_event();
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        sys_state.menu_state == MENU_WIFI_SETTINGS &&
        app_services_wifi_mode_edit_active())
    {
        app_services_wifi_mode_edit_cancel();
        s_wifi_settings_child_active = false;
        show_menu_screen(MENU_WIFI_SETTINGS, sys_state.menu_selection);
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK && ota_confirmation_is_pending())
    {
        (void)app_services_cancel_update();
        show_menu_screen(MENU_OTA, sys_state.menu_selection);
        return;
    }
    if (event_info->event == BUTTON_EVENT_CLICK &&
        app_services_ota_cancel_confirmation_pending())
    {
        app_services_cancel_cancel_update();
        show_menu_screen(MENU_OTA, sys_state.menu_selection);
        return;
    }

    // User is in Security mode

    if (sys_state.menu_state == MENU_FACTORY_RESET &&
        atomic_load(&sys_lcd.factory_reset.phase) == FACTORY_RESET_PIN_ENTRY)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            return_factory_reset_to_menu();
        }
        return;
    }

    if (sys_state.menu_state == MENU_SECURITY)
    {

        if (atomic_load(&sys_lcd.security.phase) == SECURITY_PHASE_PIN_FLOW)

        {
            if (event_info->event != BUTTON_EVENT_CLICK)
            {
                return;
            }

            xSemaphoreTake(change_pin_mutex, portMAX_DELAY);
            const security_action_t security_action =
                atomic_load(&sys_lcd.security.action);
            bool flow_done = change_pin_handle_button(&change_pin_ctx, BTN_BACK);
            xSemaphoreGive(change_pin_mutex);

            if (flow_done)
            {
                ESP_LOGI("DISPLAY MODE", "DISPLAYING MODE");
                if (security_action == SECURITY_ACTION_OTA_AUTH)
                {
                    return_from_ota_auth(false);
                }
                else
                {
                    atomic_store(&sys_lcd.security.phase, SECURITY_PHASE_IDLE);
                    atomic_store(&sys_lcd.security.action, SECURITY_ACTION_NONE);
                    sys_lcd.screen = LCD_SCREEN_SECURITY;
                }
            }
            return;
        }

        if (
            atomic_load(&sys_lcd.security.phase) == SECURITY_PHASE_VIEW_STATUS)
        {
            atomic_store(&sys_lcd.security.phase, SECURITY_PHASE_IDLE);
            atomic_store(&sys_lcd.security.action, SECURITY_ACTION_NONE);
            return;
        }
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        sys_lcd.screen == LCD_SCREEN_OTA)
    {
        lcd_ota_view_state_t ota_view;
        LCD_LOCK();
        ota_view = sys_lcd.ota.state;
        LCD_UNLOCK();
        if (ota_view == LCD_OTA_VIEW_DELETE_CONFIRM) {
            (void)app_services_confirm_update();
            return;
        }
        if (ota_view == LCD_OTA_VIEW_PENDING_APPLY)
        {
            /* Back means later: leave the verified image staged and preserve
             * the current boot target. A previous PIN grant is not reusable
             * after the user defers the update. */
            s_ota_pending_apply_authorized = false;
            s_ota_pending_apply_authorized_at_ms = 0U;
            (void)app_services_defer_pending_update();
            show_menu_screen(MENU_OTA, 1U);
            return;
        }
        /* Back leaves an active transfer untouched. */
        return_to_ota_menu_after_back();
        return;
    }

    /* Physical Back on the OTA menu behaves exactly like its Exit item. */
    if (event_info->event == BUTTON_EVENT_CLICK &&
        sys_state.menu_state == MENU_OTA &&
        sys_lcd.screen == LCD_SCREEN_MENU)
    {
        exit_ota_menu_via_back();
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK && s_wifi_client_delete_confirmation)
    {
        cancel_wifi_client_delete_confirmation();
        app_services_show_ap_clients();
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK && sys_lcd.screen == LCD_SCREEN_WIFI_CLIENTS)
    {
        s_wifi_settings_child_active = false;
        s_wifi_client_delete_confirmation = false;
        show_menu_screen(sys_state.menu_state == MENU_WIFI_SETTINGS
                             ? MENU_WIFI_SETTINGS
                             : MENU_WIFI_CONFIG,
                         sys_state.menu_selection);
        return;
    }

    /* AP-client informational messages are child-screen results. Back should
     * restore the Wi-Fi menu that opened them, never fall through to home. */
    if (event_info->event == BUTTON_EVENT_CLICK &&
        s_wifi_settings_child_active &&
        sys_state.menu_state == MENU_WIFI_CONFIG &&
        sys_lcd.screen == LCD_SCREEN_FLASH_MSG)
    {
        s_wifi_settings_child_active = false;
        show_menu_screen(MENU_WIFI_CONFIG, sys_state.menu_selection);
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        sys_state.menu_state == MENU_WIFI_SETTINGS &&
        s_wifi_settings_child_active &&
        (sys_lcd.screen == LCD_SCREEN_FLASH_MSG ||
         sys_lcd.screen == LCD_SCREEN_WIFI_CLIENTS))
    {
        s_wifi_settings_child_active = false;
        show_menu_screen(MENU_WIFI_SETTINGS, sys_state.menu_selection);
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        (app_services_wifi_forget_confirmation_pending() ||
         app_services_wifi_disconnect_confirmation_pending()))
    {
        app_services_wifi_cancel_forget_saved();
        app_services_wifi_cancel_disconnect();
        show_menu_screen(MENU_WIFI_SETTINGS, sys_state.menu_selection);
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        (sys_lcd.screen == LCD_SCREEN_WIFI_PASSWORD ||
         sys_lcd.screen == LCD_SCREEN_WIFI_NETWORK_DETAILS))
    {
        LCD_LOCK();
        sys_lcd.screen = LCD_SCREEN_WIFI_SCAN;
        LCD_UNLOCK();
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        sys_lcd.screen == LCD_SCREEN_WIFI_SCAN)
    {
        if (app_services_wifi_scan_is_active())
        {
            (void)app_services_wifi_scan_cancel();
        }
        show_menu_screen(MENU_WIFI_CONFIG, 1U);
        return;
    }

    if (event_info->event == BUTTON_EVENT_CLICK &&
        (sys_lcd.screen == LCD_SCREEN_WIFI_STATUS ||
         sys_lcd.screen == LCD_SCREEN_WIFI_CONNECTING))
    {
        show_menu_screen(MENU_WIFI_CONFIG, sys_state.menu_selection);
        return;
    }

    // View Settings screen -- Back exits straight to Main Menu
    if (sys_state.menu_state == MENU_SYSTEM_INFO)
    {
        if (event_info->event == BUTTON_EVENT_CLICK)
        {
            sys_state.menu_state = MAIN_MENU;
            sys_state.menu_selection = 0;
            sys_state.last_activity_time = esp_timer_get_time() / 1000;
            show_menu_screen(MAIN_MENU, sys_state.menu_selection);
        }
        return;
    }

    switch (event_info->event)
    {
    case BUTTON_EVENT_CLICK:
        /* P1 cancel factory reset */
        if (sys_state.menu_state == MENU_FACTORY_RESET)
        {
            ESP_LOGI("FACTORY_RESET", "We are at factory reset screen");
            factory_reset_phase_t phase = atomic_load(&sys_lcd.factory_reset.phase);

            if (phase == FACTORY_PHASE_PROGRESS)
            {
                return;
            }

            if (phase == FACTORY_PHASE_CONFIRM || phase == FACTORY_PHASE_IDLE)
            {
                exit_factory_reset_to_previous_menu();
                return;
            }
        }

        else if (atomic_load(&sys_lcd.factory_reset.action) == FACTORY_ACTION_NONE && sys_state.menu_state == MAIN_MENU)
        {
            sys_lcd.screen = LCD_SCREEN_MAIN;
        }

        /* Cancel only the current option. Back from an option returns to the
         * settings list, not to the home page, and the edit session is fully
         * forgotten before the list is redrawn. */
        if (sys_state.value_edit_mode)
        {
            menu_state_t parent_menu = sys_state.menu_state;
            int parent_selection = sys_state.menu_selection;
            exit_value_edit_mode(false);
            sys_state.last_activity_time = esp_timer_get_time() / 1000;
            show_menu_screen(parent_menu, parent_selection);
            lcd_flash_info_to("Edit Cancelled  ", "                ",
                              600, LCD_SCREEN_MENU);
            return;
        }
        /* P3 exit detail view */
        if (sys_state.in_detail_view)
        {
            sys_state.in_detail_view = false;
            sys_state.inverter.inverter_state = sys_state.pre_detail_inverter_state;
            sys_state.last_activity_time = esp_timer_get_time() / 1000;
            show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
            return;
        }
        /* P4 exit confirm */
        if (sys_state.in_confirmation_screen)
        {
            sys_state.in_confirmation_screen = false;
            sys_state.last_activity_time = esp_timer_get_time() / 1000;
            show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
            return;
        }
        /* P5 exit info screen */
        if (sys_state.in_info_screen)
        {
            sys_state.in_info_screen = false;
            sys_state.last_activity_time = esp_timer_get_time() / 1000;
            go_to_main_screen();
            return;
        }

        /* OTA stages not covered above: a pending Wi-Fi prompt is dismissed
         * back to the OTA menu; otherwise Back exits like the Exit item. */
        if (sys_state.menu_state == MENU_OTA)
        {
            if (app_services_wifi_prerequisite_pending())
            {
                app_services_cancel_wifi_prerequisite();
                show_menu_screen(MENU_OTA, sys_state.menu_selection);
            }
            else
            {
                exit_ota_menu_via_back();
            }
            return;
        }

        /* P6 pop history */
        menu_state_t prev;
        int prev_sel;
        if (pop_menu_history(&prev, &prev_sel))
        {
            sys_state.menu_state = prev;
            sys_state.menu_selection = prev_sel;
            sys_state.last_activity_time = esp_timer_get_time() / 1000;
            if (prev == MENU_NONE)
                go_to_main_screen();
            else
                show_menu_screen(prev, prev_sel);
            return;
        }
        /* P7 fallback */
        switch (sys_state.menu_state)
        {
        case MENU_FACTORY_RESET:
        case MENU_SETTINGS:
        case MENU_MONITORING:
        case MENU_DIAGNOSTIC:
        case MENU_WIFI_CONFIG:
        case MENU_WIFI_SETTINGS:
            sys_state.inverter.inverter_state = sys_state.inverter.previous_inverter_state;
            sys_state.menu_state = MENU_NONE;
            sys_state.menu_selection = 0;
            sys_state.value_edit_mode = false;
            go_to_main_screen();
            break;
        case MENU_OTA:
            /* Firmware update is a child of Main Menu. If history was lost by
             * an OTA status transition, recover to that parent rather than
             * treating Back as a power/home operation. */
            sys_state.menu_state = MAIN_MENU;
            sys_state.menu_selection = 4U;
            sys_state.value_edit_mode = false;
            show_menu_screen(MAIN_MENU, sys_state.menu_selection);
            break;
        case MAIN_MENU:
            sys_state.menu_state = MENU_NONE;
            sys_state.menu_selection = 0;
            clear_menu_history();
            go_to_main_screen();
            break;
        case MENU_NONE:
            break;
        default:
            sys_state.menu_state = MAIN_MENU;
            sys_state.menu_selection = 0;
            clear_menu_history();
            show_menu_screen(MAIN_MENU, 0);
            break;
        }
        sys_state.last_activity_time = esp_timer_get_time() / 1000;
        break;

    default:
        break;
    }
}
