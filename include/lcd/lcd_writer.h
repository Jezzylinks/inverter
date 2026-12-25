#pragma once
#ifndef LCD_WRITER_H
#define LCD_WRITER_H

/*==============================================================================
  lcd_writer.h
  Public API for every task that needs to change what is on the LCD.
  These are the ONLY functions any task outside lcd_task.c should call.
  None of them touch lcd hardware — they only write to lcd_render_state_t
  and set sys_state_mutex where needed.
==============================================================================*/
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "lcd/lcd_state.h"
#include "system/inverter_errors.h"
#include <stdint.h>
#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The render-state instance and its protecting mutex are owned by app_runtime.c. */
extern lcd_render_state_t sys_lcd;
extern SemaphoreHandle_t sys_state_mutex;

/* Helper: take mutex, guaranteed short hold.  The NULL check prevents a
 * corrupted or incomplete startup path from reaching FreeRTOS's fatal
 * xQueueSemaphoreTake assertion in the menu renderer. */
#define LCD_LOCK() do { \
    if (sys_state_mutex != NULL) { \
        (void)xSemaphoreTake(sys_state_mutex, portMAX_DELAY); \
    } \
} while (0)
#define LCD_UNLOCK() do { \
    if (sys_state_mutex != NULL) { \
        (void)xSemaphoreGive(sys_state_mutex); \
    } \
} while (0)

/* Call once at startup before any task runs */
esp_err_t lcd_writer_init(void);

/* True while the boot, loading, or inverter startup sequence owns the LCD. */
bool lcd_is_startup_active(void);

/* Anchors the user-visible minimum-startup-duration clock. Call this once,
 * right after the physical LCD is powered and initialized (LCD_power(true)
 * + lcd_controller_init()) and just before lcd_task starts rendering --
 * not at lcd_writer_init(), which runs long before the panel can display
 * anything. */
void lcd_startup_timer_begin(void);
bool lcd_startup_minimum_elapsed(void);

/* Release boot-only event filtering after the power-on self-test completes. */
void lcd_startup_release(void);

/* ── Boot ────────────────────────────────────────────────────────────────── */
void lcd_show_boot_brand(void);
void lcd_show_boot_init(uint8_t progress_pct);
void lcd_boot_complete(void); /* switches to LCD_SCREEN_MAIN    */
void lcd_show_loading(const char *title,
                      uint32_t duration_ms,
                      lcd_screen_id_t next_screen);
void lcd_update_loading_progress(uint8_t progress_pct,
                                 uint8_t spinner_frame,
                                 const char *status);

/* ── OTA status ───────────────────────────────────────────────────────────── */
void lcd_show_ota_status(lcd_ota_view_state_t state, uint8_t progress_pct,
                         const char *current_version,
                         const char *available_version,
                         const char *detail, bool retry_available);

/* ── Normal operating screen ─────────────────────────────────────────────── */
/* Call from adc_task every cycle — lcd_task reads and decides sub-page      */
void lcd_update_main_data(float bat_v, float out_v, float out_a,
                          float out_hz, float bat_temp,
                          uint8_t load_pct, uint8_t bat_pct,
                          bool inv_active, bool ac_connected,
                          bool bat_charging);

void lcd_show_main(void); /* switch to main screen          */
void lcd_main_next_page(void);
void lcd_main_reset_page(void); /* point the home screen at its first page */
void lcd_update_wifi_status(bool connected, int8_t rssi);
void lcd_update_wifi_enabled(bool enabled);
void lcd_update_main_power(float pv_kw, float grid_kw, float load_kw,
                           float ac_voltage, uint16_t battery_remaining_minutes,
                           uint8_t voltage_system, uint8_t operating_mode);

/* ── Menu ────────────────────────────────────────────────────────────────── */
/* Legacy two-line menu writer; retained for 16×2 and existing callers. */
void lcd_show_menu(const char *row0, const char *row1);

/* Geometry-aware menu writer. row_count is capped at LCD_ROWS. */
void lcd_show_menu_rows(const char *const rows[], uint8_t row_count);

/* ── Value editing ───────────────────────────────────────────────────────── */
void lcd_show_value_edit(const char *label, const char *value_str,
                         bool pending_confirm);

/* ── Monitoring / diagnostic detail ─────────────────────────────────────── */
void lcd_show_monitor_detail(const char *label, const char *value_str);
void lcd_show_diagnostic_detail(const char *label, const char *value_str);
void lcd_show_diagnostic_detail_rows(const char *row0, const char *row1,
                                     const char *row2, const char *row3);
void lcd_show_settings_view_detail(const char *label, const char *value_str);

/* ── Inverter sequences ──────────────────────────────────────────────────── */
void lcd_show_startup_progress(uint8_t pct);
void lcd_show_startup_status(lcd_startup_stage_t stage, bool post_complete,
                             bool post_passed, bool lcd_ok, bool adc_ok,
                             bool fan_ok);
void lcd_show_shutdown_progress(uint8_t pct, bool load_warn, float load_a);

/* ── Faults ──────────────────────────────────────────────────────────────── */
void lcd_show_fault(const char *line0, const char *line1);
void lcd_show_inverter_fault(uint16_t code, const char *reason,
                             float measured, const char *limit_text);
void lcd_show_inverter_start_error(inverter_start_error_code_t code,
                                   const char *reason);
void lcd_show_system_error(uint16_t code);
void lcd_clear_fault(void); /* returns to LCD_SCREEN_MAIN     */

/* ── Factory reset ───────────────────────────────────────────────────────── */
void lcd_show_factory_confirm(void);
void lcd_show_factory_progress();
void lcd_show_factory_done(void);

/* ── Wi-Fi ───────────────────────────────────────────────────────────────── */
void lcd_show_wifi_scan_start(void);
void lcd_show_wifi_scan_failed(void);
void lcd_update_wifi_scan_results(uint8_t count,
                                  const char ssids[][LCD_WIFI_SSID_MAX_LEN + 1U],
                                  const int8_t rssi[],
                                  const uint8_t channel[],
                                  const uint8_t authmode[],
                                  uint8_t spinner_frame);
void lcd_update_wifi_scan_spinner(uint8_t spinner_frame);
void lcd_finish_wifi_scan(void); /* stops the spinner, keeps the list */
void lcd_show_wifi_scan(uint8_t count,
                        const char ssids[][LCD_WIFI_SSID_MAX_LEN + 1U],
                        const int8_t rssi[], const uint8_t channel[],
                        const uint8_t authmode[], uint8_t selected, uint8_t top);
void lcd_update_wifi_selection(uint8_t selected, uint8_t top);
void lcd_show_wifi_network_details(const char *ssid, int8_t rssi,
                                   uint8_t channel, uint8_t authmode);
void lcd_update_wifi_network_detail_page(uint8_t page);
void lcd_show_wifi_password(const char *ssid, int8_t rssi,
                             uint8_t authmode);
void lcd_update_wifi_password(char current_char, const char *password,
                              uint8_t length);
void lcd_show_wifi_status(const char *state, const char *ssid, const char *ip,
                          const char *gateway, int8_t rssi, bool connected,
                          bool got_ip, bool internet_available);
void lcd_update_wifi_status_page(uint8_t page);
void lcd_update_wifi_status_hostname(const char *hostname);
void lcd_show_wifi_connecting(const char *ssid, int8_t rssi);
void lcd_show_wifi_result(bool connected, bool failed, bool timed_out,
                          const char *ssid, int8_t rssi, const char *detail);
void lcd_show_wifi_clients(uint8_t count,
                           const char macs[][18],
                           uint8_t selected);
void lcd_update_wifi_client_selection(uint8_t selected);

/* ── Generic confirmation prompt ─────────────────────────────────────────── */
void lcd_show_confirm(const char *line0, const char *line1);

/* ── Timed flash message (auto-returns to previous screen) ───────────────── */
/* duration_ms: how long to show the message before restoring current screen */
void lcd_flash_message(const char *line0, const char *line1,
                       uint32_t duration_ms);

/* Convenience wrappers used in many places */
void lcd_flash_saved(const char *label, const char *value_str);
void lcd_flash_cancelled(void);

/* ── Standby ─────────────────────────────────────────────────────────────── */
void lcd_show_standby(float bat_v, uint8_t bat_pct, bool ac_connected);
void lcd_standby_next_page(void);

#ifdef __cplusplus
}
#endif

#endif /* LCD_WRITER_H */
