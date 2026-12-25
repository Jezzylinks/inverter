/*==============================================================================
  lcd_writer.c
  Implements the public API declared in lcd_writer.h.
  All functions write to sys_state.lcd_render under sys_state_mutex,
  then return immediately.  Zero hardware access here.
==============================================================================*/
#include "lcd/lcd_writer.h"
#include "system/inverter_error_codes.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "esp_log.h"
#include "system/system_state.h"
#include "lcd/lcd_flash_queue.h"
#include "lcd/lcd.h"
#include "lcd/lcd_startup_config.h"

/* The LCD render instance and mutex are declared by lcd_writer.h. */
extern system_state_t sys_state; /* the single system-state instance */
extern TaskHandle_t lcd_task_handle;

static void lcd_request_refresh(void)
{
    if (lcd_task_handle != NULL) {
        xTaskNotifyGive(lcd_task_handle);
    }
}

static bool s_startup_released = false;
static uint32_t s_startup_started_ms = 0U;

/**
 * Get current time in milliseconds (using FreeRTOS ticks)
 */
static uint32_t _lcd_get_time_ms(void)
{
    TickType_t ticks = xTaskGetTickCount();

    return (uint32_t)(ticks * portTICK_PERIOD_MS);
}

/* Copy externally supplied text into LCD state without allowing control
 * bytes or malformed manifest text to become HD44780 commands/glyph codes.
 * The LCD driver receives only printable single-byte ASCII for OTA metadata. */
static void copy_lcd_safe_text(char *dst, size_t dst_len, const char *src)
{
    if (dst == NULL || dst_len == 0U) return;
    size_t i = 0U;
    if (src != NULL) {
        while (i + 1U < dst_len && src[i] != '\0') {
            const unsigned char ch = (unsigned char)src[i];
            dst[i] = (ch >= 32U && ch <= 126U) ? (char)ch : '?';
            ++i;
        }
    }
    dst[i] = '\0';
}

/* Safely copy a string into the active LCD row width. */
static void set_line(char *dst, const char *src)
{
    snprintf(dst, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS,
             src ? src : "");
}

/*----------------------------------------------------------------------------*/esp_err_t lcd_writer_init(void)
{
    if (sys_state_mutex == NULL) {
        /* The button/menu path uses LCD_LOCK(), so recover defensively if an
         * integration path reached LCD initialization without creating the
         * application mutex first. */
        sys_state_mutex = xSemaphoreCreateMutex();
        if (sys_state_mutex == NULL) {
            ESP_LOGE("LCD_WRITER", "System-state mutex creation failed");
            return ESP_ERR_NO_MEM;
        }
        ESP_LOGW("LCD_WRITER", "System-state mutex was missing; created during LCD init");
    }
    s_startup_released = false;
    /* The user-visible minimum-duration timer is intentionally NOT started
     * here. lcd_writer_init() runs at the very start of app_main(), before
     * NVS/security/hardware init, before the LCD is physically powered
     * (lcd_power_init()/LCD_power(true)), and before lcd_task exists to draw
     * anything. Anchoring the "minimum visible" clock to this point meant
     * several seconds of real, invisible boot work were silently consumed
     * out of the visible-duration budget before the user could see anything
     * on the panel, so by the time content actually appeared the gate had
     * often already elapsed -- the boot screen could look like it flashed
     * by. Call lcd_startup_timer_begin() once the LCD is actually powered
     * and about to start rendering instead; see main.c. */
    LCD_LOCK();
    memset(&sys_lcd, 0, sizeof(sys_lcd));
    /* main.c explicitly activates the boot-brand screen after lcd_task is
     * created; keep the writer neutral until that startup call. */
    sys_lcd.screen = LCD_SCREEN_COUNT;
    sys_lcd.main.sub_page_interval_ms = 3000;
    LCD_UNLOCK();
    return ESP_OK;
}

/* ── Boot ────────────────────────────────────────────────────────────────── */
void lcd_show_boot_brand(void)
{
    LCD_LOCK();
    sys_lcd.screen = LCD_SCREEN_BOOT_BRAND;
    LCD_UNLOCK();
}

void lcd_show_boot_init(uint8_t pct)
{
    LCD_LOCK();
    sys_lcd.screen = LCD_SCREEN_BOOT_INIT;
    sys_lcd.boot_init.progress_pct = pct;
    LCD_UNLOCK();
}

void lcd_boot_complete(void)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_MAIN;
    LCD_UNLOCK();
}

/* ── Normal operating ────────────────────────────────────────────────────── */
void lcd_update_main_data(float bat_v, float out_v, float out_a,
                          float out_hz, float bat_temp,
                          uint8_t load_pct, uint8_t bat_pct,
                          bool inv_active, bool ac_connected,
                          bool bat_charging)
{
    LCD_LOCK();
    lcd_main_data_t *m = &sys_lcd.main;
    m->battery_voltage = bat_v;
    m->output_voltage = out_v;
    m->output_current = out_a;
    m->output_frequency = out_hz;
    m->battery_temperature = bat_temp;
    m->load_pct = load_pct;
    m->battery_pct = bat_pct;
    m->inverter_active = inv_active;
    m->ac_connected = ac_connected;
    m->battery_charging = bat_charging;
    LCD_UNLOCK();
}

void lcd_show_main(void)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_MAIN;
    LCD_UNLOCK();
}

void lcd_main_next_page(void)
{
    LCD_LOCK();
    if (sys_lcd.screen == LCD_SCREEN_MAIN) {
        sys_lcd.main.sub_page =
            (main_sub_page_t)((sys_lcd.main.sub_page + 1U) % MAIN_SUB_COUNT);
        sys_lcd.main.sub_page_last_change_ms = _lcd_get_time_ms();
    }
    LCD_UNLOCK();
}

void lcd_main_reset_page(void)
{
    LCD_LOCK();
    sys_lcd.main.sub_page = MAIN_SUB_OUTPUT;
    sys_lcd.main.sub_page_last_change_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
}

void lcd_update_wifi_status(bool connected, int8_t rssi)
{
    LCD_LOCK();
    sys_lcd.main.wifi_connected = connected;
    sys_lcd.main.wifi_rssi = rssi;
    LCD_UNLOCK();
}

void lcd_update_wifi_enabled(bool enabled)
{
    LCD_LOCK();
    sys_lcd.main.wifi_enabled = enabled;
    if (!enabled) {
        sys_lcd.main.wifi_connected = false;
        sys_lcd.main.wifi_rssi = -127;
    }
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_update_main_power(float pv_kw, float grid_kw, float load_kw,
                           float ac_voltage, uint16_t battery_remaining_minutes,
                           uint8_t voltage_system, uint8_t operating_mode)
{
    LCD_LOCK();
    sys_lcd.main.pv_power_kw = pv_kw;
    sys_lcd.main.grid_power_kw = grid_kw;
    sys_lcd.main.load_power_kw = load_kw;
    sys_lcd.main.ac_voltage = ac_voltage;
    sys_lcd.main.battery_remaining_minutes = battery_remaining_minutes;
    sys_lcd.main.voltage_system = voltage_system;
    sys_lcd.main.operating_mode = operating_mode;
    LCD_UNLOCK();
}

/* ── Menu ────────────────────────────────────────────────────────────────── */
void lcd_show_menu_rows(const char *const rows[], uint8_t row_count)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_MENU;
    if (row_count > LCD_ROWS)
        row_count = LCD_ROWS;
    sys_lcd.menu.row_count = row_count;
    for (uint8_t row = 0; row < LCD_ROWS; ++row)
        set_line(sys_lcd.menu.rows[row],
                 (rows != NULL && row < row_count) ? rows[row] : "");
    LCD_UNLOCK();
}

void lcd_show_menu(const char *row0, const char *row1)
{
    const char *rows[] = {row0, row1};
    lcd_show_menu_rows(rows, 2);
}

/* ── Value edit ──────────────────────────────────────────────────────────── */
void lcd_show_value_edit(const char *label, const char *value_str,
                         bool pending_confirm)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_VALUE_EDIT;
    set_line(sys_lcd.value_edit.label, label);
    set_line(sys_lcd.value_edit.value_str, value_str);
    sys_lcd.value_edit.pending_confirm = pending_confirm;
    LCD_UNLOCK();
}

/* ── Detail screens ──────────────────────────────────────────────────────── */
void lcd_show_monitor_detail(const char *label, const char *value_str)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_MONITORING_DETAIL;
    set_line(sys_lcd.monitor_detail.label, label);
    set_line(sys_lcd.monitor_detail.value_str, value_str);
    set_line(sys_lcd.monitor_detail.row2, "");
    set_line(sys_lcd.monitor_detail.row3, "");
    LCD_UNLOCK();
}

void lcd_show_diagnostic_detail(const char *label, const char *value_str)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_DIAGNOSTIC;
    set_line(sys_lcd.diagnostic.label, label);
    set_line(sys_lcd.diagnostic.value_str, value_str);
    set_line(sys_lcd.diagnostic.row2, "");
    set_line(sys_lcd.diagnostic.row3, "");
    LCD_UNLOCK();
}

void lcd_show_diagnostic_detail_rows(const char *row0, const char *row1,
                                     const char *row2, const char *row3)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_DIAGNOSTIC;
    set_line(sys_lcd.diagnostic.label, row0);
    set_line(sys_lcd.diagnostic.value_str, row1);
    set_line(sys_lcd.diagnostic.row2, row2);
    set_line(sys_lcd.diagnostic.row3, row3);
    LCD_UNLOCK();
}

void lcd_show_settings_view_detail(const char *label, const char *value_str)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_SETTINGS_VIEW;
    set_line(sys_lcd.settings_view.label, label);
    set_line(sys_lcd.settings_view.value_str, value_str);
    set_line(sys_lcd.settings_view.row2, "");
    set_line(sys_lcd.settings_view.row3, "");
    LCD_UNLOCK();
}

/* ── Inverter sequences ──────────────────────────────────────────────────── */
void lcd_show_startup_progress(uint8_t pct)
{
    LCD_LOCK();
    sys_lcd.screen = LCD_SCREEN_STARTUP_SEQ;
    sys_lcd.startup.progress_pct = pct;
    LCD_UNLOCK();
}

void lcd_show_startup_status(lcd_startup_stage_t stage, bool post_complete,
                             bool post_passed, bool lcd_ok, bool adc_ok,
                             bool fan_ok)
{
    LCD_LOCK();
    lcd_startup_status_data_t *status = &sys_lcd.startup_status;
    const uint32_t now = _lcd_get_time_ms();
    if (status->stage != stage) {
        status->stage_started_ms = now;
    } else if (status->stage_started_ms == 0U) {
        status->stage_started_ms = now;
    }
    status->stage = stage;
    status->post_complete = post_complete;
    status->post_passed = post_passed;
    status->lcd_ok = lcd_ok;
    status->adc_ok = adc_ok;
    status->fan_ok = fan_ok;
    sys_lcd.screen = LCD_SCREEN_STARTUP_STATUS;
    LCD_UNLOCK();
}

void lcd_show_shutdown_progress(uint8_t pct, bool load_warn, float load_a)
{
    LCD_LOCK();
    sys_lcd.screen = LCD_SCREEN_SHUTDOWN_SEQ;
    sys_lcd.shutdown.progress_pct = pct;
    sys_lcd.shutdown.load_warning = load_warn;
    sys_lcd.shutdown.load_current = load_a;
    LCD_UNLOCK();
}

/* ── Faults ──────────────────────────────────────────────────────────────── */
void lcd_show_fault(const char *line0, const char *line1)
{
    LCD_LOCK();
    sys_lcd.screen = LCD_SCREEN_FAULT;
    set_line(sys_lcd.fault.line0, line0);
    set_line(sys_lcd.fault.line1, line1);
    set_line(sys_lcd.fault.line2, "");
    set_line(sys_lcd.fault.line3, "");
    sys_lcd.fault.blink = true;
    sys_lcd.fault.system_error = false;
    LCD_UNLOCK();
}

void lcd_show_inverter_fault(uint16_t code,
                             const char *reason,
                             float measured,
                             const char *limit_text)
{
    char line0[LCD_LINE_SIZE];
    char line1[LCD_LINE_SIZE];
    char line2[LCD_LINE_SIZE];
    char line3[LCD_LINE_SIZE];

    snprintf(line0, sizeof(line0), "FAULT E%03X", (unsigned)code & 0x0FFFU);
    snprintf(line1, sizeof(line1), "%s", reason != NULL ? reason : inverter_error_name(code));

    if (limit_text != NULL && limit_text[0] != '\0')
        snprintf(line2, sizeof(line2), "%s", limit_text);
    else if (isfinite(measured))
        snprintf(line2, sizeof(line2), "Measured: %.2f", measured);
    else
        snprintf(line2, sizeof(line2), "%s", inverter_error_action(code));

    snprintf(line3, sizeof(line3), "%s", inverter_error_clear_instruction(code));

    LCD_LOCK();
    sys_lcd.screen = LCD_SCREEN_FAULT;
    set_line(sys_lcd.fault.line0, line0);
    set_line(sys_lcd.fault.line1, line1);
    set_line(sys_lcd.fault.line2, line2);
    set_line(sys_lcd.fault.line3, line3);
    sys_lcd.fault.blink = false;
    sys_lcd.fault.system_error = false;
    sys_lcd.fault.transient = false;
    sys_lcd.fault.entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_show_system_error(uint16_t code)
{
    char code_line[LCD_LINE_SIZE];
    if (lcd_geometry_is_20x4()) {
        snprintf(code_line, sizeof(code_line), "Error code: 0x%03X",
                 (unsigned)code & 0x0FFFU);
    } else {
        snprintf(code_line, sizeof(code_line), "ERR 0x%03X",
                 (unsigned)code & 0x0FFFU);
    }
    LCD_LOCK();
    sys_lcd.screen = LCD_SCREEN_FAULT;
    set_line(sys_lcd.fault.line0, "SYSTEM ERROR");
    set_line(sys_lcd.fault.line1, code_line);
    set_line(sys_lcd.fault.line2, "");
    set_line(sys_lcd.fault.line3, "");
    sys_lcd.fault.blink = false;
    sys_lcd.fault.system_error = true;
    sys_lcd.fault.transient = false;
    sys_lcd.fault.entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_show_inverter_start_error(inverter_start_error_code_t code,
                                   const char *reason)
{
    char code_line[LCD_LINE_SIZE];
    snprintf(code_line, sizeof(code_line), "CODE:E%03X",
             (unsigned)code & 0x0FFFU);
    if (lcd_geometry_is_20x4()) {
        lcd_show_inverter_fault(code,
                                reason != NULL ? reason : "Inverter start failed",
                                NAN,
                                NULL);
        LCD_LOCK();
        sys_lcd.fault.transient = true;
        sys_lcd.fault.entered_ms = _lcd_get_time_ms();
        LCD_UNLOCK();
    } else {
        lcd_show_fault("SYSTEM ERROR", code_line);
        LCD_LOCK();
        sys_lcd.fault.transient = true;
        sys_lcd.fault.entered_ms = _lcd_get_time_ms();
        LCD_UNLOCK();
    }
}

void lcd_clear_fault(void)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_MAIN;
    memset(&sys_lcd.fault, 0, sizeof(sys_lcd.fault));
    LCD_UNLOCK();
}

/* ── Factory reset ───────────────────────────────────────────────────────── */
void lcd_show_factory_confirm(void)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_FACTORY_RESET;
    sys_lcd.factory_reset.phase = FACTORY_PHASE_CONFIRM;
    sys_lcd.factory_reset.progress_pct = 0;
    LCD_UNLOCK();
}

void lcd_show_factory_progress()
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_FACTORY_RESET;
    sys_lcd.factory_reset.phase = FACTORY_PHASE_PROGRESS;
    LCD_UNLOCK();
}

void lcd_show_factory_done(void)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_FACTORY_RESET;
    sys_lcd.factory_reset.phase = FACTORY_PHASE_DONE;
    LCD_UNLOCK();
}

/* ── Wi-Fi ───────────────────────────────────────────────────────────────── */
void lcd_show_wifi_scan_start(void)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_WIFI_SCAN;
    memset(&sys_lcd.wifi_scan, 0, sizeof(sys_lcd.wifi_scan));
    sys_lcd.wifi_scan.stage = LCD_WIFI_SCAN_SCANNING;
    sys_lcd.wifi_scan.entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_show_wifi_scan_failed(void)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_WIFI_SCAN;
    memset(&sys_lcd.wifi_scan, 0, sizeof(sys_lcd.wifi_scan));
    sys_lcd.wifi_scan.stage = LCD_WIFI_SCAN_FAILED;
    sys_lcd.wifi_scan.entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_update_wifi_scan_results(uint8_t count,
                                  const char ssids[][LCD_WIFI_SSID_MAX_LEN + 1U],
                                  const int8_t rssi[],
                                  const uint8_t channel[],
                                  const uint8_t authmode[],
                                  uint8_t spinner_frame)
{
    LCD_LOCK();
    lcd_wifi_scan_data_t *w = &sys_lcd.wifi_scan;
    const uint8_t n = count < LCD_WIFI_MAX_AP ? count : LCD_WIFI_MAX_AP;
    char highlighted[LCD_WIFI_SSID_MAX_LEN + 1U] = {0};
    if (w->selected_index < w->count) {
        memcpy(highlighted, w->ssid[w->selected_index], sizeof(highlighted));
    }
    w->count = n;
    w->spinner_frame = spinner_frame;
    w->stage = LCD_WIFI_SCAN_SCANNING;
    if (w->selected_index >= n) {
        w->selected_index = n > 0U ? n - 1U : 0U;
    }
    for (uint8_t i = 0U; i < n; ++i) {
        strncpy(w->ssid[i], ssids[i], LCD_WIFI_SSID_MAX_LEN);
        w->ssid[i][LCD_WIFI_SSID_MAX_LEN] = '\0';
        w->rssi[i] = rssi[i];
        w->channel[i] = channel ? channel[i] : 0U;
        w->authmode[i] = authmode ? authmode[i] : 0U;
    }
    /* Results are re-sorted by signal on every pass; keep the cursor on the
     * same network rather than the same row. */
    for (uint8_t i = 0U; highlighted[0] != '\0' && i < n; ++i) {
        if (strcmp(w->ssid[i], highlighted) == 0) {
            w->selected_index = i;
            break;
        }
    }
    if (n == 0U) {
        w->top_index = 0U;
    } else {
        const uint8_t visible = lcd_geometry_is_20x4() ? 3U : 2U;
        if (w->selected_index < w->top_index) {
            w->top_index = w->selected_index;
        } else if (w->selected_index >= w->top_index + visible) {
            w->top_index = w->selected_index - visible + 1U;
        }
    }
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_finish_wifi_scan(void)
{
    LCD_LOCK();
    if (sys_lcd.wifi_scan.stage == LCD_WIFI_SCAN_SCANNING) {
        sys_lcd.wifi_scan.stage = LCD_WIFI_SCAN_COMPLETE;
    }
    LCD_UNLOCK();
    /* No forced redraw: a queued pick may replace this screen at once, and
     * the LCD task's periodic refresh covers the other cases. */
}

void lcd_update_wifi_scan_spinner(uint8_t spinner_frame)
{
    LCD_LOCK();
    if (sys_lcd.screen == LCD_SCREEN_WIFI_SCAN &&
        sys_lcd.wifi_scan.stage == LCD_WIFI_SCAN_SCANNING) {
        sys_lcd.wifi_scan.spinner_frame = spinner_frame;
    }
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_show_wifi_scan(uint8_t count,
                        const char ssids[][LCD_WIFI_SSID_MAX_LEN + 1U],
                        const int8_t rssi[], const uint8_t channel[],
                        const uint8_t authmode[], uint8_t selected, uint8_t top)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_WIFI_SCAN;
    lcd_wifi_scan_data_t *w = &sys_lcd.wifi_scan;
    uint8_t n = count < LCD_WIFI_MAX_AP ? count : LCD_WIFI_MAX_AP;
    w->count = n;
    /* A completed or cancelled scan always starts at its first result. */
    w->selected_index = n > 0U && selected < n ? selected : 0U;
    w->top_index = n > 0U && top < n ? top : 0U;
    w->spinner_frame = 0U;
    w->stage = LCD_WIFI_SCAN_COMPLETE;
    w->entered_ms = _lcd_get_time_ms();
    for (uint8_t i = 0; i < n; i++)
    {
        strncpy(w->ssid[i], ssids[i], LCD_WIFI_SSID_MAX_LEN);
        w->ssid[i][LCD_WIFI_SSID_MAX_LEN] = '\0';
        w->rssi[i] = rssi[i];
        w->channel[i] = channel ? channel[i] : 0U;
        w->authmode[i] = authmode ? authmode[i] : 0U;
    }
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_update_wifi_selection(uint8_t selected, uint8_t top)
{
    LCD_LOCK();
    if (selected < sys_lcd.wifi_scan.count) {
        sys_lcd.wifi_scan.selected_index = selected;
    }
    sys_lcd.wifi_scan.top_index = top;
    sys_lcd.wifi_scan.entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
}

void lcd_show_wifi_network_details(const char *ssid, int8_t rssi,
                                   uint8_t channel, uint8_t authmode)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_WIFI_NETWORK_DETAILS;
    memset(&sys_lcd.wifi_network_detail, 0, sizeof(sys_lcd.wifi_network_detail));
    snprintf(sys_lcd.wifi_network_detail.ssid,
             sizeof(sys_lcd.wifi_network_detail.ssid), "%s", ssid ? ssid : "");
    sys_lcd.wifi_network_detail.rssi = rssi;
    sys_lcd.wifi_network_detail.channel = channel;
    sys_lcd.wifi_network_detail.authmode = authmode;
    sys_lcd.wifi_network_detail.entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_update_wifi_network_detail_page(uint8_t page)
{
    LCD_LOCK();
    if (sys_lcd.screen == LCD_SCREEN_WIFI_NETWORK_DETAILS) {
        sys_lcd.wifi_network_detail.page = page % 3U;
        sys_lcd.wifi_network_detail.entered_ms = _lcd_get_time_ms();
    }
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_show_wifi_password(const char *ssid, int8_t rssi,
                            uint8_t authmode)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_WIFI_PASSWORD;
    memset(&sys_lcd.wifi_password, 0, sizeof(sys_lcd.wifi_password));
    strncpy(sys_lcd.wifi_password.ssid, ssid ? ssid : "",
            LCD_WIFI_SSID_MAX_LEN);
    sys_lcd.wifi_password.ssid[LCD_WIFI_SSID_MAX_LEN] = '\0';
    sys_lcd.wifi_password.rssi = rssi;
    sys_lcd.wifi_password.authmode = authmode;
    sys_lcd.wifi_password.current_char = 'a';
    sys_lcd.wifi_password.entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
}

void lcd_update_wifi_password(char current_char, const char *password,
                              uint8_t length)
{
    LCD_LOCK();
    sys_lcd.wifi_password.current_char = current_char;
    sys_lcd.wifi_password.length = length < LCD_WIFI_PASSWORD_MAX_LEN
                                        ? length : LCD_WIFI_PASSWORD_MAX_LEN;
    if (password) {
        strncpy(sys_lcd.wifi_password.password, password,
                LCD_WIFI_PASSWORD_MAX_LEN);
        sys_lcd.wifi_password.password[LCD_WIFI_PASSWORD_MAX_LEN] = '\0';
    }
    sys_lcd.wifi_password.entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
}

void lcd_show_wifi_status(const char *state, const char *ssid, const char *ip,
                          const char *gateway, int8_t rssi, bool connected,
                          bool got_ip, bool internet_available)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_WIFI_STATUS;
    lcd_wifi_status_data_t *w = &sys_lcd.wifi_status;
    memset(w, 0, sizeof(*w));
    snprintf(w->state, sizeof(w->state), "%s", state ? state : "Unknown");
    snprintf(w->ssid, sizeof(w->ssid), "%s", ssid ? ssid : "Not configured");
    snprintf(w->ip, sizeof(w->ip), "%s", ip ? ip : "0.0.0.0");
    snprintf(w->gateway, sizeof(w->gateway), "%s", gateway ? gateway : "0.0.0.0");
    w->rssi = rssi;
    w->connected = connected;
    w->got_ip = got_ip;
    w->internet_available = internet_available;
    w->entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
}

void lcd_update_wifi_status_hostname(const char *hostname)
{
    LCD_LOCK();
    snprintf(sys_lcd.wifi_status.hostname,
             sizeof(sys_lcd.wifi_status.hostname), "%s",
             hostname ? hostname : "");
    LCD_UNLOCK();
}

void lcd_update_wifi_status_page(uint8_t page)
{
    LCD_LOCK();
    const uint8_t page_count = lcd_geometry_is_20x4() ? 3U : 6U;
    sys_lcd.wifi_status.page = page % page_count;
    sys_lcd.wifi_status.entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
}

void lcd_show_wifi_connecting(const char *ssid, int8_t rssi)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_WIFI_CONNECTING;
    strncpy(sys_lcd.wifi_connect.ssid, ssid ? ssid : "",
            LCD_WIFI_SSID_MAX_LEN);
    sys_lcd.wifi_connect.ssid[LCD_WIFI_SSID_MAX_LEN] = '\0';
    sys_lcd.wifi_connect.detail[0] = '\0';
    sys_lcd.wifi_connect.rssi = rssi;
    sys_lcd.wifi_connect.connected = false;
    sys_lcd.wifi_connect.failed = false;
    sys_lcd.wifi_connect.timed_out = false;
    sys_lcd.wifi_connect.entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_show_wifi_result(bool connected, bool failed, bool timed_out,
                          const char *ssid, int8_t rssi, const char *detail)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_WIFI_CONNECTING;
    strncpy(sys_lcd.wifi_connect.ssid, ssid ? ssid : "",
            LCD_WIFI_SSID_MAX_LEN);
    sys_lcd.wifi_connect.ssid[LCD_WIFI_SSID_MAX_LEN] = '\0';
    snprintf(sys_lcd.wifi_connect.detail, sizeof(sys_lcd.wifi_connect.detail),
             "%s", detail ? detail : "");
    sys_lcd.wifi_connect.rssi = rssi;
    sys_lcd.wifi_connect.connected = connected;
    sys_lcd.wifi_connect.failed = failed;
    sys_lcd.wifi_connect.timed_out = timed_out;
    sys_lcd.wifi_connect.entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_show_wifi_clients(uint8_t count,
                           const char macs[][18],
                           uint8_t selected)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_WIFI_CLIENTS;
    lcd_wifi_clients_data_t *clients = &sys_lcd.wifi_clients;
    memset(clients, 0, sizeof(*clients));
    clients->count = count > LCD_WIFI_MAX_CLIENTS ? LCD_WIFI_MAX_CLIENTS : count;
    clients->selected = selected < clients->count ? selected : 0U;
    clients->entered_ms = _lcd_get_time_ms();
    for (uint8_t i = 0U; i < clients->count; ++i) {
        snprintf(clients->mac[i], sizeof(clients->mac[i]), "%s", macs[i]);
    }
    LCD_UNLOCK();
    lcd_request_refresh();
}

void lcd_update_wifi_client_selection(uint8_t selected)
{
    LCD_LOCK();
    if (selected < sys_lcd.wifi_clients.count) {
        sys_lcd.wifi_clients.selected = selected;
        sys_lcd.wifi_clients.entered_ms = _lcd_get_time_ms();
    }
    LCD_UNLOCK();
    lcd_request_refresh();
}

/* ── Confirmation prompt ─────────────────────────────────────────────────── */
void lcd_show_confirm(const char *line0, const char *line1)
{
    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_CONFIRMATION;
    set_line(sys_lcd.confirm.row0, line0);
    set_line(sys_lcd.confirm.row1, line1);
    LCD_UNLOCK();
}

/* ── Flash message ───────────────────────────────────────────────────────── */
void lcd_flash_message(const char *line0, const char *line1,
                       uint32_t duration_ms)
{
    lcd_flash_enqueue_to(line0, line1, duration_ms, FLASH_PRIORITY_NORMAL,
                         LCD_FLASH_RETURN_AUTO);
}

void lcd_flash_saved(const char *label, const char *value_str)
{
    const char *safe_label = (label != NULL && label[0] != '\0')
                                 ? label : "Setting";
    const char *safe_value = (value_str != NULL && value_str[0] != '\0')
                                 ? value_str : "Saved successfully";
#if LCD_GEOMETRY_20X4
    const char *rows[3] = {
        safe_label,
        "New Value Saved",
        safe_value
    };
    lcd_flash_enqueue_rows_to(rows, 3U, 1600U, FLASH_PRI_INFO,
                              LCD_FLASH_RETURN_AUTO);
#else
    const char *rows[2] = {
        "New Value Saved",
        safe_value
    };
    lcd_flash_enqueue_rows_to(rows, 2U, 1600U, FLASH_PRI_INFO,
                              LCD_FLASH_RETURN_AUTO);
#endif
}

void lcd_flash_cancelled(void)
{
    lcd_flash_message("Edit Cancelled  ", "                ", 1000);
}

/* ── Standby ─────────────────────────────────────────────────────────────── */
void lcd_show_standby(float bat_v, uint8_t bat_pct, bool ac_connected)
{
    LCD_LOCK();
    if (sys_lcd.screen != LCD_SCREEN_STANDBY)
        sys_lcd.standby.page = LCD_STANDBY_PAGE_STATUS;
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_STANDBY;
    sys_lcd.standby.battery_voltage = bat_v;
    sys_lcd.standby.low_voltage_threshold =
        sys_state.battery_profile.low_voltage_warning_v;
    sys_lcd.standby.battery_pct = bat_pct;
    sys_lcd.standby.ac_connected = ac_connected;
    sys_lcd.standby.wifi_connected = sys_lcd.main.wifi_connected;
    sys_lcd.standby.wifi_rssi = sys_lcd.main.wifi_rssi;
    LCD_UNLOCK();
}

void lcd_standby_next_page(void)
{
    LCD_LOCK();
    if (sys_lcd.screen == LCD_SCREEN_STANDBY)
    {
        sys_lcd.standby.page =
            (uint8_t)((sys_lcd.standby.page + 1U) % LCD_STANDBY_PAGE_COUNT);
    }
    LCD_UNLOCK();
}

void lcd_show_loading(const char *title,
                      uint32_t duration_ms,
                      lcd_screen_id_t next_screen)
{
    xSemaphoreTake(sys_state_mutex, portMAX_DELAY);

    memset(&sys_lcd.loading, 0, sizeof(sys_lcd.loading));

    snprintf(sys_lcd.loading.title,
             sizeof(sys_lcd.loading.title),
             "%-16.16s",
             title);

    sys_lcd.loading.start_ms = _lcd_get_time_ms();
    sys_lcd.loading.duration_ms = duration_ms;
    sys_lcd.loading.next_screen = next_screen;
    sys_lcd.loading.active = true;

    sys_lcd.screen = LCD_SCREEN_LOADING;

    xSemaphoreGive(sys_state_mutex);
}

void lcd_update_loading_progress(uint8_t progress_pct,
                                 uint8_t spinner_frame,
                                 const char *status)
{
    if (progress_pct > 100U)
    {
        progress_pct = 100U;
    }
    LCD_LOCK();
    if (sys_lcd.screen == LCD_SCREEN_LOADING)
    {
        sys_lcd.loading.progress_pct = progress_pct;
        sys_lcd.loading.spinner_frame = spinner_frame;
        set_line(sys_lcd.loading.status, status ? status : "WAIT");
        sys_lcd.loading.live_progress = true;
    }
    LCD_UNLOCK();
}

bool lcd_is_startup_active(void)
{
    bool active;
    LCD_LOCK();
    active = !s_startup_released ||
             sys_lcd.screen == LCD_SCREEN_BOOT_BRAND ||
             sys_lcd.screen == LCD_SCREEN_BOOT_INIT ||
             sys_lcd.screen == LCD_SCREEN_LOADING ||
             sys_lcd.screen == LCD_SCREEN_STARTUP_SEQ ||
             sys_lcd.screen == LCD_SCREEN_STARTUP_STATUS;
    LCD_UNLOCK();
    return active;
}

void lcd_startup_timer_begin(void)
{
    s_startup_started_ms = _lcd_get_time_ms();
}

bool lcd_startup_minimum_elapsed(void)
{
    return (_lcd_get_time_ms() - s_startup_started_ms) >=
           LCD_STARTUP_MIN_VISIBLE_DURATION_MS;
}

void lcd_startup_release(void)
{
    s_startup_released = true;
}

void lcd_show_ota_status(lcd_ota_view_state_t state, uint8_t progress_pct,
                         const char *current_version,
                         const char *available_version,
                         const char *detail, bool retry_available)
{
    char safe_current[LCD_LINE_SIZE] = {0};
    char safe_available[LCD_LINE_SIZE] = {0};
    char safe_detail[LCD_LINE_SIZE] = {0};
    copy_lcd_safe_text(safe_current, sizeof(safe_current), current_version);
    copy_lcd_safe_text(safe_available, sizeof(safe_available), available_version);
    copy_lcd_safe_text(safe_detail, sizeof(safe_detail), detail);

    LCD_LOCK();
    if (s_startup_released)
        sys_lcd.screen = LCD_SCREEN_OTA;
    lcd_ota_data_t *ota = &sys_lcd.ota;
    const uint8_t clamped = progress_pct > 100U ? 100U : progress_pct;
    if (ota->state == state && ota->progress_pct == clamped &&
        ota->retry_available == retry_available &&
        strncmp(ota->current_version, safe_current,
                sizeof(ota->current_version)) == 0 &&
        strncmp(ota->available_version, safe_available,
                sizeof(ota->available_version)) == 0 &&
        strncmp(ota->detail, safe_detail, sizeof(ota->detail)) == 0) {
        LCD_UNLOCK();
        return;
    }
    ota->state = state;
    ota->progress_pct = clamped;
    memcpy(ota->current_version, safe_current, sizeof(ota->current_version));
    memcpy(ota->available_version, safe_available, sizeof(ota->available_version));
    memcpy(ota->detail, safe_detail, sizeof(ota->detail));
    ota->retry_available = retry_available;
    ota->entered_ms = _lcd_get_time_ms();
    LCD_UNLOCK();
    lcd_request_refresh();
}
