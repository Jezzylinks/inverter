/*==============================================================================
  lcd_task_complete.c
  lcd_task with ALL advanced features integrated:
    1. Task WDT + heartbeat           (lcd_watchdog.h)
    2. Priority flash message queue   (lcd_flash_queue.h)
    3. Screen corruption detection    (lcd_integrity.h)
    4. Security screen + PIN flow     (security.h / change_pin_flow.h)
==============================================================================*/
#include "lcd/lcd_state.h"
#include "lcd/lcd_watchdog.h"
#include "app/app_runtime.h"
#include "lcd/lcd_integrity.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_netif.h"
#include "lcd/lcd.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "lcd/lcd_flash_queue.h"
#include "lcd/lcd_writer.h"
#include "lcd/lcd_startup_config.h"
#include <stdatomic.h>
#include <stdint.h>
#include "system/system_state.h"
#include "security/security.h"
#include "security/change_pin_flow.h"
#include "security/pin_entry.h"
#include "utility/led.h"
#include "events/event_dispatcher.h"
#include "hardware/hardware_config.h"
#include "wifi/wifi_monitor.h"
#include "server/network_services.h"

#define BOOT_TOTAL_STEPS 3
#define APP_TAG "LCD_TASK"
static uint32_t _lcd_get_time_ms(void);

/* Defined in main.c */
extern SemaphoreHandle_t sys_state_mutex;
extern lcd_render_state_t sys_lcd;
extern active_flash_t s_active_flash;
extern diagnostic_data_t diag_data;
extern change_pin_ctx_t change_pin_ctx; /* no static -- external linkage */
extern SemaphoreHandle_t change_pin_mutex;
extern system_state_t sys_state;
extern led_pattern_t pattern;
extern void lcd_draw_diagnostics_screen(uint8_t index);

/* Live heap diagnostics. MALLOC_CAP_8BIT is the useful general-purpose heap
 * for the allocations used by this firmware, rather than a stale boot value. */
void lcd_show_memory_usage_diagnostic(void)
{
    const size_t free_bytes = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    const size_t largest_bytes = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    char value[LCD_LINE_SIZE];

    /* Keep the memory figures bounded so the text fits both LCD layouts
     * and does not trigger -Wformat-truncation under the CI compiler. */
    const size_t free_kb_raw = free_bytes / 1024U;
    const size_t largest_kb_raw = largest_bytes / 1024U;
    const unsigned free_kb = free_kb_raw > 9999U
                                 ? 9999U : (unsigned)free_kb_raw;
    const unsigned largest_kb = largest_kb_raw > 9999U
                                    ? 9999U : (unsigned)largest_kb_raw;

    snprintf(value, sizeof(value), "F:%uK M:%uK",
             free_kb, largest_kb);
    lcd_show_diagnostic_detail("Memory Usage", value);
}

/* lcd.h hardware config */
/* Pass zero so lcd_init() scans the PCF8574T address range (0x20-0x27). */
#define LCD_ADDR 0U
#define SDA_PIN GPIO_I2C_SDA
#define SCL_PIN GPIO_I2C_SCL
#define LCD_BLINK_INTERVAL_MS 500
#define LCD_FLASH_QUEUE_DEPTH 4
#define SYSTEM_STARTUP_DISPLAY_DURATION_MS 1500U
#define LCD_RECOVER_RETRY_MS 1000U /* min gap between failed-write resyncs */
#define LCD_RECOVER_FULL_INIT_AFTER 3U /* fall back to full init after repeated resync failures */
#define LCD_FORCE_REDRAW_MS 10000U /* periodic full row rewrite, no clear  */

static uint8_t loading_progress(uint32_t elapsed, uint32_t duration);

static const char *TAG = "LCD_TASK";

#define now_ms() (xTaskGetTickCount() * portTICK_PERIOD_MS)

/*==============================================================================
  Draw helpers — ONLY functions that call lcd_* hardware directly.
==============================================================================*/
static char s_last_row0[LCD_LINE_SIZE];
static char s_last_row1[LCD_LINE_SIZE];
static char s_last_row2[LCD_LINE_SIZE];
static char s_last_row3[LCD_LINE_SIZE];

static void reset_row_cache(void)
{
    memset(s_last_row0, 0, sizeof(s_last_row0));
    memset(s_last_row1, 0, sizeof(s_last_row1));
    memset(s_last_row2, 0, sizeof(s_last_row2));
    memset(s_last_row3, 0, sizeof(s_last_row3));
}

static void draw_commit_rows(const char *const rows[])
{
    char *cached[] = {
        s_last_row0,
        s_last_row1,
        s_last_row2,
        s_last_row3,
    };

    uint8_t active_rows = lcd_geometry_rows();
    uint8_t active_cols = lcd_geometry_cols();
    /* Geometry is runtime-configurable (16x2 or 20x4). Refuse an invalid
     * geometry rather than indexing the four-row cache or line buffers out
     * of bounds, which could corrupt the renderer and appear as LCD garbage. */
    if (active_rows == 0U ||
        active_rows > (sizeof(cached) / sizeof(cached[0])) ||
        active_cols == 0U || active_cols >= LCD_LINE_SIZE) {
        ESP_LOGE(TAG, "Invalid LCD geometry: %u columns x %u rows",
                 (unsigned)active_cols, (unsigned)active_rows);
        return;
    }
    for (uint8_t row = 0; row < active_rows; row++)
    {
        char line[LCD_LINE_SIZE];
        snprintf(line, sizeof(line), "%-*.*s", active_cols, active_cols,
                 rows[row] ? rows[row] : "");
        if (strcmp(line, cached[row]) != 0)
        {
            lcd_set_cursor(row, 0);
            lcd_print(line);
            strcpy(cached[row], line);
        }
    }

    /* Integrity read-back currently covers the first two DDRAM rows. */
    lcd_integrity_snapshot(s_last_row0, s_last_row1);
}

static void draw_commit(const char *r0, const char *r1)
{
    const char *rows[] = {
        r0,
        r1,
        "",
        "",
    };
    draw_commit_rows(rows);
}

static void __attribute__((unused)) draw_row(uint8_t row, const char *text)
{
    if (row >= lcd_geometry_rows())
        return;
    const char *rows[] = {
        s_last_row0,
        s_last_row1,
        s_last_row2,
        s_last_row3,
    };
    lcd_set_cursor(row, 0);
    char line[LCD_LINE_SIZE];
    uint8_t active_cols = lcd_geometry_cols();
    snprintf(line, sizeof(line), "%-*.*s", active_cols, active_cols,
             text ? text : "");
    lcd_print(line);
    strcpy((char *)rows[row], line);
    lcd_integrity_snapshot(s_last_row0, s_last_row1);
}

static void display_voltage_parts(float value, uint8_t *whole, uint8_t *tenths)
{
    if (!isfinite(value) || value < 0.0f)
        value = 0.0f;
    if (value > 99.9f)
        value = 99.9f;
    uint16_t scaled = (uint16_t)(value * 10.0f + 0.5f);
    *whole = (uint8_t)(scaled / 10U);
    *tenths = (uint8_t)(scaled % 10U);
}

static const char *rssi_bars(int8_t rssi)
{
    if (rssi >= -50)
        return "||||";
    if (rssi >= -65)
        return "|||";
    if (rssi >= -75)
        return "||";
    if (rssi >= -85)
        return "|";
    return " ";
}

static void format_wifi_scan_row(char *out, size_t out_len, char marker,
                                 const char *ssid, int8_t rssi)
{
    if (out == NULL || out_len == 0U)
        return;

    char signal[9] = {0};
    if (rssi <= -127)
    {
        snprintf(signal, sizeof(signal), "--");
    }
    else if (lcd_geometry_is_20x4())
    {
        snprintf(signal, sizeof(signal), "%ddBm", (int)rssi);
    }
    else
    {
        /* The 16x2 layout intentionally reserves the rightmost columns for
         * the numeric RSSI while keeping the SSID readable. */
        snprintf(signal, sizeof(signal), "%d", (int)rssi);
    }

    const size_t cols = lcd_geometry_cols();
    const size_t signal_width = strlen(signal);
    const size_t ssid_width = cols > signal_width + 2U
                                  ? cols - signal_width - 2U
                                  : 1U;
    snprintf(out, out_len, "%c%-*.*s %*s", marker,
             (int)ssid_width, (int)ssid_width,
             ssid ? ssid : "", (int)signal_width, signal);
}

/*==============================================================================
  Per-screen draw functions
==============================================================================*/

void lcd_display_startup_screen(uint8_t progress)
{
    (void)progress;
    if (lcd_geometry_is_20x4())
        draw_commit_rows((const char *[]){"System Starting", "", "Please Wait...", ""});
    else
        draw_commit("Starting...", "Please Wait");
}

static void format_progress_line(char *out, uint8_t pct)
{
    if (pct > 100)
        pct = 100;
    char pct_str[5];
    snprintf(pct_str, sizeof(pct_str), "%3u%%", pct);
    int bar_slots = lcd_geometry_cols() - 2 - 4;
    uint8_t filled = (pct * bar_slots) / 100;
    out[0] = '[';
    for (int i = 0; i < bar_slots; i++)
        out[i + 1] = (i < filled) ? (char)CHAR_PROGRESS_BLOCK : ' ';
    out[bar_slots + 1] = ']';
    out[bar_slots + 2] = ' ';
    memcpy(&out[bar_slots + 3], pct_str, 4);
    out[lcd_geometry_cols()] = '\0';
}

static const char *home_mode_label(uint8_t mode)
{
    switch (mode)
    {
    case 0:
        return "SOLAR PRIORITY";
    case 1:
        return "AC PRIORITY";
    default:
        return "AUTO PRIORITY";
    }
}

static void format_home_wifi(char *out, size_t out_len,
                             bool connected, int8_t rssi)
{
    if (connected)
        snprintf(out, out_len, "W%s", rssi_bars(rssi));
    else
        snprintf(out, out_len, "W-");
}

static void format_battery_time(char *out, size_t out_len,
                                uint16_t remaining_minutes)
{
    if (remaining_minutes == 0U)
    {
        /* Runtime is load-dependent. Make the reason visible instead of
         * presenting an apparently missing value while the inverter is idle. */
        snprintf(out, out_len, "IDLE");
        return;
    }
    const unsigned hours = remaining_minutes / 60U;
    const unsigned minutes = remaining_minutes % 60U;
    snprintf(out, out_len, "%02u:%02u", hours > 99U ? 99U : hours, minutes);
}

static void draw_main(lcd_main_data_t *m)
{
    char wifi[8];
    format_home_wifi(wifi, sizeof(wifi), m->wifi_enabled, m->wifi_rssi);

    if (lcd_geometry_is_20x4())
    {
        char rows[4][LCD_LINE_SIZE];
        const char *mode = home_mode_label(m->operating_mode);
        const uint8_t voltage = m->voltage_system ? m->voltage_system : 12U;
        const unsigned ac_voltage = (m->ac_voltage < 0.0f)
                                        ? 0U
                                        : (m->ac_voltage > 999.0f
                                               ? 999U
                                               : (unsigned)m->ac_voltage);
        const char *state = m->inverter_active ? "ON" : "OFF";

        /* Stable dashboard: values are updated in place; no timed rotation. */
        if (m->sub_page == MAIN_SUB_BATTERY)
        {
            char remaining[12];
            format_battery_time(remaining, sizeof(remaining),
                                m->battery_remaining_minutes);
            snprintf(rows[0], LCD_LINE_SIZE, "BAT:%4.1fV %3u%% %.5s",
                     m->battery_voltage, (unsigned)m->battery_pct, wifi);
            snprintf(rows[1], LCD_LINE_SIZE, "TIME REMAINING %.5s", remaining);
            snprintf(rows[2], LCD_LINE_SIZE, "AC:%3uV SYS:%s",
                     ac_voltage, state);
            snprintf(rows[3], LCD_LINE_SIZE, "%-14.14s %2uV",
                     mode, (unsigned)voltage);
        }
        else if (m->sub_page == MAIN_SUB_SYSTEM)
        {
            snprintf(rows[0], LCD_LINE_SIZE, "AC%3uV S%s %.5s",
                     ac_voltage, state, wifi);
            snprintf(rows[1], LCD_LINE_SIZE, "BAT:%4.1fV %3u%%",
                     m->battery_voltage, (unsigned)m->battery_pct);
            snprintf(rows[2], LCD_LINE_SIZE, "TIME REMAINING");
            char remaining[12];
            format_battery_time(remaining, sizeof(remaining),
                                m->battery_remaining_minutes);
            snprintf(rows[3], LCD_LINE_SIZE, "%-14.14s %.5s", mode, remaining);
        }
        else
        {
            snprintf(rows[0], LCD_LINE_SIZE, "PV %4.2fkW BAT %3u%%",
                     m->pv_power_kw, (unsigned)m->battery_pct);
            snprintf(rows[1], LCD_LINE_SIZE, "BAT %4.1fV LOAD %4.2f",
                     m->battery_voltage, m->load_power_kw);
            snprintf(rows[2], LCD_LINE_SIZE, "AC %3uV %2.0fHz %-3.3s",
                     ac_voltage, m->output_frequency, state);
            snprintf(rows[3], LCD_LINE_SIZE, "WIFI %-4.4s %4ddBm",
                     m->wifi_enabled ? "ON" : "OFF", (int)m->wifi_rssi);
        }
        const char *row_ptrs[] = {rows[0], rows[1], rows[2], rows[3]};
        draw_commit_rows(row_ptrs);
    }
    else
    {
        /* Preserve the established compact 16×2 presentation. The shared
         * settings, menu selection, persistence, and Enter-only page control
         * remain identical to the 20×4 build; only the rendering is compact. */
        char r0[LCD_LINE_SIZE], r1[LCD_LINE_SIZE];
        switch (m->sub_page)
        {
        case MAIN_SUB_OUTPUT:
            snprintf(r0, LCD_LINE_SIZE, "OUT:%3.0fV %2.0fHz   ",
                     m->output_voltage, m->output_frequency);
            snprintf(r1, LCD_LINE_SIZE, "CUR:%4.1fA %4.0fW ",
                     m->output_current, m->output_voltage * m->output_current);
            break;
        case MAIN_SUB_BATTERY:
        {
            char remaining[12];
            format_battery_time(remaining, sizeof(remaining),
                                m->battery_remaining_minutes);
            snprintf(r0, LCD_LINE_SIZE, "BAT:%4.1fV %3d%%  ",
                     m->battery_voltage, m->battery_pct);
            snprintf(r1, LCD_LINE_SIZE, "REM:%5.5s TMP:%2.0f",
                     remaining, m->battery_temperature);
            break;
        }
        case MAIN_SUB_SYSTEM:
            snprintf(r0, LCD_LINE_SIZE, "INV:%-3s T:%3.0fC",
                     m->inverter_active ? "ON" : "OFF",
                     m->battery_temperature);
            snprintf(r1, LCD_LINE_SIZE, "AC:%3.0fV %2.0fHz",
                     m->ac_voltage, m->output_frequency);
            break;
        case MAIN_SUB_NETWORK:
            snprintf(r0, LCD_LINE_SIZE, "WIFI %-6.6s %-.4s",
                     m->wifi_enabled ? "ON" : "OFF",
                     m->wifi_connected ? wifi + 1 : "-");
            if (m->wifi_enabled && m->wifi_connected && m->wifi_rssi > -127)
            {
                snprintf(r1, LCD_LINE_SIZE, "RSSI %4ddBm", (int)m->wifi_rssi);
            }
            else
            {
                snprintf(r1, LCD_LINE_SIZE, "RSSI       --");
            }
            break;
        default:
            snprintf(r0, LCD_LINE_SIZE, "INV:%s AC:%s  ",
                     m->inverter_active ? "ON " : "OFF",
                     m->ac_connected ? "YES" : "NO ");
            snprintf(r1, LCD_LINE_SIZE, "LOAD: %3d%% %-.5s",
                     m->load_pct, wifi);
            break;
        }
        draw_commit(r0, r1);
    }
}

static void draw_menu(const lcd_menu_data_t *d)
{
    if (lcd_geometry_is_20x4())
    {
        const char *rows[LCD_ROWS];
        for (uint8_t row = 0; row < LCD_ROWS; ++row)
            rows[row] = d->rows[row];
        draw_commit_rows(rows);
    }
    else
    {
        draw_commit(d->rows[0], d->rows[1]);
    }
}
static void draw_detail(const lcd_detail_data_t *d)
{
    if (lcd_geometry_is_20x4())
    {
        const char *rows[] = {d->label, d->value_str, d->row2, d->row3};
        draw_commit_rows(rows);
    }
    else
    {
        /* On 16x2, use the first definition line when present; normal
         * detail views continue to show their original value row. */
        draw_commit(d->label, d->row2[0] != '\0' ? d->row2 : d->value_str);
    }
}
static void draw_confirm(const lcd_two_line_t *d)
{
    if (lcd_geometry_is_20x4())
    {
        const char *rows[] = {d->row0, d->row1, "", ""};
        draw_commit_rows(rows);
    }
    else
    {
        draw_commit(d->row0, d->row1);
    }
}

static void draw_value_edit(const lcd_value_edit_data_t *d)
{
    static bool blink_state = false;
    static int64_t last_blink_time_ms = 0;
    if (lcd_geometry_is_20x4())
    {
        const char *rows[] = {d->label, d->value_str, "", ""};
        draw_commit_rows(rows);
    }
    else
    {
        draw_commit(d->label, d->value_str);
    }

    int64_t now = esp_timer_get_time() / 1000;
    if (now - last_blink_time_ms > LCD_BLINK_INTERVAL_MS)
    {
        blink_state = !blink_state;
        last_blink_time_ms = now;
    }
    int len = strlen(d->value_str);
    while (len > 0 && d->value_str[len - 1] == ' ')
        len--;

    /* ON/OFF is a complete boolean value. Do not append the blinking edit
     * cursor after it; on the character LCD that looks like a stray marker. */
    const bool is_boolean_value =
        (len == 2 && d->value_str[0] == 'O' &&
         (d->value_str[1] == 'N' || d->value_str[1] == 'F'));
    if (!is_boolean_value && len < lcd_geometry_cols())
    {
        lcd_set_cursor(1, len);
        lcd_print_string(blink_state ? "_" : " ");
    }
}

static const char *startup_stage_label(uint8_t pct);

static void draw_startup(const lcd_startup_data_t *d)
{
    char bar[LCD_LINE_SIZE];
    format_progress_line(bar, d->progress_pct);
    if (lcd_geometry_is_20x4())
    {
        const char *rows[] = {"OUTPUT STARTING", "", bar, ""};
        draw_commit_rows(rows);
    }
    else
    {
        draw_commit("OUTPUT STARTING", bar);
    }
}

static void draw_shutdown(const lcd_shutdown_data_t *d)
{
    if (lcd_geometry_is_20x4())
    {
        char rows[4][LCD_LINE_SIZE];
        uint8_t load_a = 0, load_t = 0;
        display_voltage_parts(d->load_current, &load_a, &load_t);
        snprintf(rows[0], LCD_LINE_SIZE, "SYSTEM SHUTDOWN");
        snprintf(rows[1], LCD_LINE_SIZE, "%s", d->load_warning ? "LOAD WARNING" : "RAMPING DOWN");
        snprintf(rows[2], LCD_LINE_SIZE, "POWER LEVEL %3u%%", (unsigned)d->progress_pct);
        if (d->load_warning)
            snprintf(rows[3], LCD_LINE_SIZE, "LOAD %2u.%uA HOLD", (unsigned)load_a, (unsigned)load_t);
        else
            snprintf(rows[3], LCD_LINE_SIZE, "SAFE TO POWER OFF");
        const char *row_ptrs[] = {rows[0], rows[1], rows[2], rows[3]};
        draw_commit_rows(row_ptrs);
    }
    else
    {
        char r1[LCD_LINE_SIZE];
        if (d->load_warning)
        {
            snprintf(r1, LCD_LINE_SIZE, "Load:%-6.1fA    ", d->load_current);
            draw_commit("** WARNING! **  ", r1);
        }
        else
        {
            snprintf(r1, LCD_LINE_SIZE, "Power: %3d%%     ", d->progress_pct);
            draw_commit("RAMP DOWN       ", r1);
        }
    }
}

static void draw_fault(const lcd_fault_data_t *d)
{
    static bool blink = false;
    static uint32_t last_blink = 0;
    if (now_ms() - last_blink > 500)
    {
        blink = !blink;
        last_blink = now_ms();
    }
    if (!d->blink || blink)
    {
        if (lcd_geometry_is_20x4())
        {
            if (d->system_error)
            {
                const char *rows[] = {d->line0, d->line1, "", ""};
                draw_commit_rows(rows);
            }
            else
            {
                const char *rows[] = {d->line0, d->line1, d->line2, d->line3};
                draw_commit_rows(rows);
            }
        }
        else
        {
            draw_commit(d->line0, d->line1);
        }
    }
    else
    {
        if (lcd_geometry_is_20x4())
        {
            const char *rows[] = {"                    ", "                    ",
                                  "                    ", "                    "};
            draw_commit_rows(rows);
        }
        else
        {
            draw_commit("                ", "                ");
        }
    }
}

static void draw_standby(const lcd_standby_data_t *d)
{
    uint8_t page = d->page < LCD_STANDBY_PAGE_COUNT
                       ? d->page
                       : LCD_STANDBY_PAGE_STATUS;

    char wifi[8];
    format_home_wifi(wifi, sizeof(wifi), d->wifi_connected, d->wifi_rssi);

    if (lcd_geometry_is_20x4())
    {
        char rows[4][LCD_LINE_SIZE];
        uint8_t bat_v = 0, bat_t = 0;
        display_voltage_parts(d->battery_voltage, &bat_v, &bat_t);

        if (page == LCD_STANDBY_PAGE_BATTERY)
        {
            snprintf(rows[0], LCD_LINE_SIZE, "BATTERY %3u%% %.5s",
                     (unsigned)d->battery_pct, wifi);
            snprintf(rows[1], LCD_LINE_SIZE, "VOLTAGE %2u.%uV", bat_v, bat_t);
            snprintf(rows[2], LCD_LINE_SIZE, "SOC     %3u%% %s",
                     d->battery_pct,
                     d->battery_voltage < d->low_voltage_threshold ? "LOW" : "OK");
            rows[3][0] = '\0';
        }
        else
        {
            snprintf(rows[0], LCD_LINE_SIZE, "STBY %.5s AC:%s", wifi,
                     d->ac_connected ? "ON" : "OFF");
            snprintf(rows[1], LCD_LINE_SIZE, "BAT %2u.%uV %3u%%",
                     (unsigned)bat_v, (unsigned)bat_t,
                     (unsigned)d->battery_pct);
            snprintf(rows[2], LCD_LINE_SIZE, "%s",
                     d->battery_voltage < d->low_voltage_threshold
                         ? "LOW BATTERY WARNING"
                         : "BATTERY MONITOR OK");
            rows[3][0] = '\0';
        }
        const char *row_ptrs[] = {rows[0], rows[1], rows[2], rows[3]};
        draw_commit_rows(row_ptrs);
    }
    else
    {
        char r0[LCD_LINE_SIZE], r1[LCD_LINE_SIZE];
        if (page == LCD_STANDBY_PAGE_BATTERY)
        {
            snprintf(r0, LCD_LINE_SIZE, "BAT%3u%% %.5s", d->battery_pct, wifi);
            r1[0] = '\0';
        }
        else if (d->battery_voltage < d->low_voltage_threshold)
        {
            snprintf(r0, LCD_LINE_SIZE, "STBY %.5s A%s", wifi,
                     d->ac_connected ? "ON" : "OFF");
            snprintf(r1, LCD_LINE_SIZE, "LOW BAT:%4.1fV", d->battery_voltage);
        }
        else
        {
            snprintf(r0, LCD_LINE_SIZE, "STBY %.5s A%s", wifi,
                     d->ac_connected ? "ON" : "OFF");
            snprintf(r1, LCD_LINE_SIZE, "BATTERY %3u%%", d->battery_pct);
        }
        draw_commit(r0, r1);
    }
}

static uint8_t loading_progress(uint32_t elapsed, uint32_t duration)
{
    if (elapsed >= duration)
        return 100;
    float t = (float)elapsed / duration;
    if (t < 0.80f)
        return (uint8_t)(t * 100.0f);
    float remain = (t - 0.80f) / 0.20f;
    return 80 + (uint8_t)(remain * 20.0f);
}

static void format_loading_bar(char *row, size_t row_len, uint8_t pct)
{
    const uint8_t slots = lcd_geometry_is_20x4() ? 14U : 10U;
    const uint8_t blocks = (uint8_t)((pct * slots) / 100U);
    memset(row, ' ', row_len);
    row[0] = '[';
    for (uint8_t i = 0; i < slots; i++)
        row[i + 1] = (i < blocks) ? (char)CHAR_PROGRESS_BLOCK : ' ';
    row[slots + 1] = ']';
    row[lcd_geometry_cols()] = '\0';
}

static void format_ota_progress_bar(char *row, size_t row_len, uint8_t pct)
{
    if (!row || row_len == 0U)
    {
        return;
    }
    const uint8_t cols = lcd_geometry_cols();
    const uint8_t slots = cols > 2U ? (uint8_t)(cols - 2U) : 0U;
    const uint8_t blocks = (uint8_t)((pct > 100U ? 100U : pct) * slots / 100U);
    memset(row, ' ', row_len);
    if (cols >= 2U && row_len > cols)
    {
        row[0] = '[';
        for (uint8_t i = 0U; i < slots; ++i)
        {
            row[i + 1U] = i < blocks ? (char)CHAR_PROGRESS_BLOCK : ' ';
        }
        row[cols - 1U] = ']';
        row[cols] = '\0';
    }
    else
    {
        row[0] = '\0';
    }
}

/* "PLEASE WAIT" with 1..3 trailing dots that cycle on their own. draw_ota()
 * runs every LCD cycle, so deriving the phase from the clock animates the
 * dots without any button input or extra task. */
static const char *ota_wait_label(void)
{
    static const char *const labels[3] = {"PLEASE WAIT.", "PLEASE WAIT..",
                                          "PLEASE WAIT..."};
    return labels[(_lcd_get_time_ms() / 400U) % 3U];
}

/* Animated "Preparing Update." / ".." / "..." (three progressive dots),
 * driven by the LCD clock like ota_wait_label() so it needs no button input. */
static const char *ota_preparing_label(void)
{
    static const char *const labels[3] = {"Preparing Update.",
                                          "Preparing Update..",
                                          "Preparing Update..."};
    return labels[(_lcd_get_time_ms() / 400U) % 3U];
}

static void draw_ota(const lcd_ota_data_t *d)
{
    /*
     * The transfer can enter VERIFYING immediately after the final progress
     * callback. Hold the completed download screen for one visible LCD
     * interval, but never block this task or the OTA worker. Error/cancel
     * screens always take priority over the cosmetic completion hold.
     */
    enum { OTA_FINAL_PERCENT_HOLD_MS = 1500U };
    static bool have_last_drawn = false;
    static bool final_percent_hold_active = false;
    static uint32_t final_percent_hold_started_ms = 0U;
    static lcd_ota_view_state_t last_drawn_state = LCD_OTA_VIEW_CHECKING;
    static uint8_t last_drawn_pct = 0U;

    const uint32_t now = _lcd_get_time_ms();
    lcd_ota_data_t held_data;
    const lcd_ota_data_t *render = d;

    if (final_percent_hold_active &&
        (render->state == LCD_OTA_VIEW_ERROR ||
         render->state == LCD_OTA_VIEW_CANCELLED ||
         render->state == LCD_OTA_VIEW_CANCELLING ||
         render->state == LCD_OTA_VIEW_DOWNLOADING)) {
        final_percent_hold_active = false;
    }

    const bool entering_post_download_state =
        have_last_drawn &&
        (render->state == LCD_OTA_VIEW_VERIFYING ||
         render->state == LCD_OTA_VIEW_COMPLETE ||
         render->state == LCD_OTA_VIEW_PENDING_APPLY) &&
        (last_drawn_state == LCD_OTA_VIEW_DOWNLOADING ||
         last_drawn_state == LCD_OTA_VIEW_VERIFYING);
    const bool leaving_visible_100_percent =
        have_last_drawn &&
        last_drawn_state == LCD_OTA_VIEW_DOWNLOADING &&
        last_drawn_pct >= 100U &&
        render->state != LCD_OTA_VIEW_DOWNLOADING;

    if (!final_percent_hold_active &&
        (entering_post_download_state || leaving_visible_100_percent) &&
        render->state != LCD_OTA_VIEW_ERROR &&
        render->state != LCD_OTA_VIEW_CANCELLED &&
        render->state != LCD_OTA_VIEW_CANCELLING) {
        final_percent_hold_active = true;
        final_percent_hold_started_ms = now;
    }

    if (final_percent_hold_active) {
        if ((uint32_t)(now - final_percent_hold_started_ms) <
            OTA_FINAL_PERCENT_HOLD_MS) {
            held_data = *d;
            held_data.state = LCD_OTA_VIEW_DOWNLOADING;
            held_data.progress_pct = 100U;
            render = &held_data;
        } else {
            final_percent_hold_active = false;
        }
    }

    /* Update the remembered display only when the actual next state is shown.
     * While holding 100%, keep the previous DOWNLOADING/100 marker so the
     * timer is not restarted on every LCD refresh. */
    if (!final_percent_hold_active) {
        last_drawn_state = render->state;
        last_drawn_pct = render->progress_pct > 100U
                             ? 100U : render->progress_pct;
        have_last_drawn = true;
    }

    const uint8_t pct = render->progress_pct > 100U ? 100U : render->progress_pct;
    if (lcd_geometry_is_20x4())
    {
        char bar[LCD_LINE_SIZE];
        char rows[4][LCD_LINE_SIZE] = {{0}};
        format_ota_progress_bar(bar, sizeof(bar), pct);
        switch (render->state)
        {
        case LCD_OTA_VIEW_CHECKING:
            snprintf(rows[0], LCD_LINE_SIZE, "CHECKING UPDATE");
            snprintf(rows[1], LCD_LINE_SIZE, "%s", ota_wait_label());
            rows[2][0] = '\0';
            rows[3][0] = '\0';
            break;
        case LCD_OTA_VIEW_PREPARING:
            snprintf(rows[0], LCD_LINE_SIZE, "CONNECTING SERVER");
            snprintf(rows[1], LCD_LINE_SIZE, "%s", ota_preparing_label());
            rows[2][0] = '\0';
            rows[3][0] = '\0';
            break;
        case LCD_OTA_VIEW_DOWNLOADING:
            snprintf(rows[0], LCD_LINE_SIZE, "UPDATING FIRMWARE");
            snprintf(rows[1], LCD_LINE_SIZE, "%3u%% COMPLETE", (unsigned)pct);
            snprintf(rows[2], LCD_LINE_SIZE, "%s", bar);
            rows[3][0] = '\0';
            break;
        case LCD_OTA_VIEW_VERIFYING:
            snprintf(rows[0], LCD_LINE_SIZE, "VERIFYING UPDATE");
            snprintf(rows[1], LCD_LINE_SIZE, "CHECKING SHA-256");
            snprintf(rows[2], LCD_LINE_SIZE, "PLEASE WAIT...");
            rows[3][0] = '\0';
            break;
        case LCD_OTA_VIEW_CANCELLING:
            snprintf(rows[0], LCD_LINE_SIZE, "CANCELLING UPDATE");
            snprintf(rows[1], LCD_LINE_SIZE, "PLEASE WAIT...");
            snprintf(rows[2], LCD_LINE_SIZE, "ABORTING SAFELY");
            rows[3][0] = '\0';
            break;
        case LCD_OTA_VIEW_AVAILABLE:
            snprintf(rows[0], LCD_LINE_SIZE, "UPDATE AVAILABLE");
            snprintf(rows[1], LCD_LINE_SIZE, "%.8s -> %.8s",
                     render->current_version, render->available_version);
            rows[2][0] = '\0';
            rows[3][0] = '\0';
            break;
        case LCD_OTA_VIEW_CURRENT:
            snprintf(rows[0], LCD_LINE_SIZE, "SOFTWARE UP TO DATE");
            snprintf(rows[1], LCD_LINE_SIZE, "VERSION %.11s", render->current_version);
            snprintf(rows[2], LCD_LINE_SIZE, "NO UPDATE NEEDED");
            rows[3][0] = '\0';
            break;
        case LCD_OTA_VIEW_CANCELLED:
            snprintf(rows[0], LCD_LINE_SIZE, "UPDATE CANCELLED");
            snprintf(rows[1], LCD_LINE_SIZE, "CURRENT KEPT");
            rows[2][0] = '\0';
            rows[3][0] = '\0';
            break;
        case LCD_OTA_VIEW_COMPLETE:
            snprintf(rows[0], LCD_LINE_SIZE, "UPDATE VERIFIED");
            snprintf(rows[1], LCD_LINE_SIZE, "CURRENT FIRMWARE");
            snprintf(rows[2], LCD_LINE_SIZE, "STILL RUNNING");
            snprintf(rows[3], LCD_LINE_SIZE, "PLEASE WAIT");
            break;
        case LCD_OTA_VIEW_PENDING_APPLY:
            snprintf(rows[0], LCD_LINE_SIZE, "UPDATE PENDING");
            snprintf(rows[1], LCD_LINE_SIZE, "VERSION %.11s", render->available_version);
            snprintf(rows[2], LCD_LINE_SIZE, "ENTER=APPLY UP=DEL");
            snprintf(rows[3], LCD_LINE_SIZE, "BACK=LATER");
            break;
        case LCD_OTA_VIEW_DELETE_CONFIRM:
            snprintf(rows[0], LCD_LINE_SIZE, "DELETE STAGED IMAGE?");
            snprintf(rows[1], LCD_LINE_SIZE, "ENTER=DELETE");
            snprintf(rows[2], LCD_LINE_SIZE, "BACK=KEEP UPDATE");
            snprintf(rows[3], LCD_LINE_SIZE, "CURRENT FW SAFE");
            break;
        case LCD_OTA_VIEW_ERROR:
        default:
            snprintf(rows[0], LCD_LINE_SIZE, "UPDATE FAILED");
            snprintf(rows[1], LCD_LINE_SIZE, "%.20s", render->detail[0] ? render->detail : "TRY AGAIN");
            rows[2][0] = '\0';
            rows[3][0] = '\0';
            break;
        }
        draw_commit_rows((const char *[]){rows[0], rows[1], rows[2], rows[3]});
        return;
    }

    char row0[LCD_LINE_SIZE];
    char row1[LCD_LINE_SIZE];
    char bar[LCD_LINE_SIZE];
    format_ota_progress_bar(bar, sizeof(bar), pct);
    switch (render->state)
    {
    case LCD_OTA_VIEW_CHECKING:
        snprintf(row0, LCD_LINE_SIZE, "CHECKING UPDATE");
        snprintf(row1, LCD_LINE_SIZE, "%s", ota_wait_label());
        break;
    case LCD_OTA_VIEW_PREPARING:
        snprintf(row0, LCD_LINE_SIZE, "CONNECTING...");
        snprintf(row1, LCD_LINE_SIZE, "PREPARING...");
        break;
    case LCD_OTA_VIEW_DOWNLOADING:
        snprintf(row0, LCD_LINE_SIZE, "UPDATING %3u%%", (unsigned)pct);
        snprintf(row1, LCD_LINE_SIZE, "%s", bar);
        break;
    case LCD_OTA_VIEW_VERIFYING:
        snprintf(row0, LCD_LINE_SIZE, "VERIFYING...");
        snprintf(row1, LCD_LINE_SIZE, "SHA-256");
        break;
    case LCD_OTA_VIEW_CANCELLING:
        snprintf(row0, LCD_LINE_SIZE, "CANCELLING...");
        snprintf(row1, LCD_LINE_SIZE, "PLEASE WAIT");
        break;
    case LCD_OTA_VIEW_AVAILABLE:
        snprintf(row0, LCD_LINE_SIZE, "UPDATE READY");
        snprintf(row1, LCD_LINE_SIZE, "%.7s>%.7s", render->current_version, render->available_version);
        break;
    case LCD_OTA_VIEW_CURRENT:
        snprintf(row0, LCD_LINE_SIZE, "UP TO DATE");
        snprintf(row1, LCD_LINE_SIZE, "%.12s", render->current_version);
        break;
    case LCD_OTA_VIEW_CANCELLED:
        snprintf(row0, LCD_LINE_SIZE, "UPDATE CANCELLED");
        snprintf(row1, LCD_LINE_SIZE, "CURRENT KEPT");
        break;
    case LCD_OTA_VIEW_COMPLETE:
        snprintf(row0, LCD_LINE_SIZE, "UPDATE VERIFIED");
        snprintf(row1, LCD_LINE_SIZE, "CURRENT FIRMWARE");
        break;
    case LCD_OTA_VIEW_PENDING_APPLY:
        snprintf(row0, LCD_LINE_SIZE, "PEND %.10s", render->available_version);
        snprintf(row1, LCD_LINE_SIZE, "E=APPLY U=DEL");
        break;
    case LCD_OTA_VIEW_DELETE_CONFIRM:
        snprintf(row0, LCD_LINE_SIZE, "ENTER=DELETE");
        snprintf(row1, LCD_LINE_SIZE, "BACK=KEEP UPDATE");
        break;
    case LCD_OTA_VIEW_ERROR:
    default:
        snprintf(row0, LCD_LINE_SIZE, "UPDATE FAILED");
        row1[0] = '\0';
        break;
    }
    draw_commit(row0, row1);
}

static const char *startup_result_label(bool complete, bool ok)
{
    if (!complete)
    {
        return "WAIT";
    }
    return ok ? "OK" : "FAIL";
}

#define CHAR_SINE_0 0
#define CHAR_SINE_1 1
#define CHAR_SINE_2 2
#define CHAR_SINE_3 3
#define CHAR_SINE_4 4
#define CHAR_SINE_5 5

static const uint8_t cgram_startup_sine_wave[6][8] = {

    /* CHAR_SINE_0 */
    {
        0x04, /* ..#.. */
        0x06, /* ..##. */
        0x03, /* ...## */
        0x01, /* ....# */
        0x01, /* ....# */
        0x03, /* ...## */
        0x06, /* ..##. */
        0x04  /* ..#.. */
    },

    /* CHAR_SINE_1 */
    {
        0x08, /* ...#. */
        0x18, /* ...## */
        0x10, /* ...#. */
        0x10, /* ...#. */
        0x10, /* ...#. */
        0x10, /* ...#. */
        0x18, /* ...## */
        0x08  /* ...#. */
    },

    /* CHAR_SINE_2 */
    {
        0x10, /* ....# */
        0x18, /* ...## */
        0x0C, /* ..##. */
        0x06, /* ..##. */
        0x03, /* ...## */
        0x06, /* ..##. */
        0x0C, /* ..##. */
        0x18  /* ...## */
    },

    /* CHAR_SINE_3 */
    {
        0x08, /* ...#. */
        0x0C, /* ..##. */
        0x06, /* ..##. */
        0x03, /* ...## */
        0x03, /* ...## */
        0x06, /* ..##. */
        0x0C, /* ..##. */
        0x08  /* ...#. */
    },

    /* CHAR_SINE_4 */
    {
        0x01, /* ....# */
        0x03, /* ...## */
        0x06, /* ..##. */
        0x0C, /* ..##. */
        0x18, /* ...## */
        0x0C, /* ..##. */
        0x06, /* ..##. */
        0x03  /* ...## */
    },

    /* CHAR_SINE_5 */
    {
        0x08, /* ...#. */
        0x18, /* ...## */
        0x10, /* ...#. */
        0x10, /* ...#. */
        0x10, /* ...#. */
        0x10, /* ...#. */
        0x18, /* ...## */
        0x08  /* ...#. */
    }};

static void lcd_create_startup_sine_wave(void)
{
    for (uint8_t i = 0; i < 6; ++i)
    {
        lcd_create_custom_char(
            i,
            cgram_startup_sine_wave[i]);
    }
}

static void lcd_draw_startup_sine_wave(void)
{
    lcd_set_cursor(0, 0);

    /*
     * Six adjacent custom characters form the
     * startup pure-sine-wave logo.
     */
    for (uint8_t i = 0; i < 6; ++i)
    {
        lcd_print_char(i);
    }
}

static void draw_startup_status(const lcd_render_state_t *snap)
{

    const lcd_startup_status_data_t *d = &snap->startup_status;
    const uint32_t elapsed = _lcd_get_time_ms() - d->stage_started_ms;

    static lcd_startup_stage_t previous_stage = LCD_STARTUP_STAGE_INVALID;

    const bool stage_changed = (d->stage != previous_stage);

    if (stage_changed)
    {
        ESP_LOGI(APP_TAG, "Startup LCD stage changed: %d -> %d", previous_stage, d->stage);

        previous_stage = d->stage;
    }
    if (d->stage == LCD_STARTUP_STAGE_IDENTITY)
    {
        // static const uint8_t cgram_startup_sine_wave[8] = {
        //     0x00, 0x01, 0x03, 0x06,
        //     0x0C, 0x18, 0x10, 0x00};

        if (stage_changed)
        {
            ESP_LOGI(APP_TAG, "Showing startup identity screen");

            if (lcd_geometry_is_20x4())
            {
                lcd_create_startup_sine_wave();

                lcd_clear();

                lcd_draw_startup_sine_wave();

                lcd_print_centered(1, "JEZZYLINKS");
                lcd_print_centered(2, "SOLAR INVERTER");
                lcd_print_centered(3, "       ");
            }
            else
            {
                lcd_show_message(
                    "   JEZZYLINKS",
                    " SOLAR INVERTER");
            }

            ESP_LOGI(APP_TAG, "Startup identity screen drawn");
        }
        return;
    }

    if (d->stage == LCD_STARTUP_STAGE_LOADING)
    {
        lcd_init_cgram();
        const uint8_t pct =
            loading_progress(elapsed, LCD_STARTUP_LOADING_DURATION_MS);

        char bar[LCD_LINE_SIZE];

        format_loading_bar(bar, sizeof(bar), pct);

        if (lcd_geometry_is_20x4())
        {
            char rows[4][LCD_LINE_SIZE];

            snprintf(rows[0], LCD_LINE_SIZE, "SYSTEM STARTING");
            snprintf(rows[1], LCD_LINE_SIZE, "PLEASE WAIT...");
            snprintf(rows[2], LCD_LINE_SIZE, "%s", bar);
            snprintf(rows[3], LCD_LINE_SIZE, " ");

            draw_commit_rows((const char *[]){
                rows[0],
                rows[1],
                rows[2],
                rows[3]});
        }
        else
        {
            draw_commit("SYSTEM STARTING", bar);
        }

        return;
    }

    if (d->stage == LCD_STARTUP_STAGE_HARDWARE)
    {
        const char *lcd_result = startup_result_label(d->post_complete, d->lcd_ok);
        const char *sensor_result = startup_result_label(
            d->post_complete, d->adc_ok && d->fan_ok);
        if (lcd_geometry_is_20x4())
        {
            char rows[4][LCD_LINE_SIZE];
            snprintf(rows[0], LCD_LINE_SIZE, "HARDWARE CHECK");
            snprintf(rows[1], LCD_LINE_SIZE, "MCU       ESP32 OK");
            snprintf(rows[2], LCD_LINE_SIZE, "LCD        %-4.4s", lcd_result);
            snprintf(rows[3], LCD_LINE_SIZE, "SENSORS    %-4.4s", sensor_result);
            draw_commit_rows((const char *[]){rows[0], rows[1], rows[2], rows[3]});
        }
        else if ((elapsed / 600U) % 2U == 0U)
        {
            draw_commit("HARDWARE CHECK", "MCU ESP32   OK");
        }
        else
        {
            char row[LCD_LINE_SIZE];
            snprintf(row, sizeof(row), "LCD %-4.4s F%-4.4s",
                     lcd_result, d->fan_ok ? "OK" : (d->post_complete ? "FAIL" : "WAIT"));
            draw_commit("HARDWARE CHECK", row);
        }
        return;
    }

    if (d->stage == LCD_STARTUP_STAGE_ADC_INIT ||
        d->stage == LCD_STARTUP_STAGE_ADC_READY)
    {
        const bool ready = d->stage == LCD_STARTUP_STAGE_ADC_READY && d->adc_ok;
        if (lcd_geometry_is_20x4())
        {
            char rows[4][LCD_LINE_SIZE];
            snprintf(rows[0], LCD_LINE_SIZE, "ADC / SENSORS");
            snprintf(rows[1], LCD_LINE_SIZE, "CHANNELS       OK");
            snprintf(rows[2], LCD_LINE_SIZE, "CALIBRATION %-4.4s", ready ? "OK" : "WAIT");
            snprintf(rows[3], LCD_LINE_SIZE, "SAMPLES    %-4.4s", ready ? "VALID" : "WAIT");
            draw_commit_rows((const char *[]){rows[0], rows[1], rows[2], rows[3]});
        }
        else
        {
            draw_commit("ADC / SENSORS", ready ? "SAMPLES    OK" : "SAMPLES  WAIT");
        }
        return;
    }

    if (d->stage == LCD_STARTUP_STAGE_SETTINGS)
    {
        if (lcd_geometry_is_20x4())
        {
            char rows[4][LCD_LINE_SIZE];
            snprintf(rows[0], LCD_LINE_SIZE, "SETTINGS");
            snprintf(rows[1], LCD_LINE_SIZE, "NVS        LOADED");
            snprintf(rows[2], LCD_LINE_SIZE, "PROFILE    VALID");
            snprintf(rows[3], LCD_LINE_SIZE, "SAFETY        READY");
            draw_commit_rows((const char *[]){rows[0], rows[1], rows[2], rows[3]});
        }
        else
        {
            draw_commit("SETTINGS", "NVS       LOADED");
        }
        return;
    }

    if (d->stage == LCD_STARTUP_STAGE_SERVICES)
    {
        network_services_status_t services = {0};
        network_services_get_status(&services);
        if (lcd_geometry_is_20x4())
        {
            char rows[4][LCD_LINE_SIZE];
            snprintf(rows[0], LCD_LINE_SIZE, "SERVICES");
            snprintf(rows[1], LCD_LINE_SIZE, "HTTP       %-6.6s", services.http_running ? "ONLINE" : "WAIT");
            snprintf(rows[2], LCD_LINE_SIZE, "WebSocket  %-6.6s", services.websocket_running ? "ONLINE" : "WAIT");
            snprintf(rows[3], LCD_LINE_SIZE, "mDNS %-4.4s MQTT %-4.4s",
                     services.mdns_running ? "OK" : "WAIT",
                     services.mqtt_connected ? "OK" : (services.mqtt_configured ? "WAIT" : "OFF"));
            draw_commit_rows((const char *[]){rows[0], rows[1], rows[2], rows[3]});
        }
        else if ((elapsed / 700U) % 2U == 0U)
        {
            draw_commit("SERVICES", services.http_running ? "HTTP       OK" : "HTTP      WAIT");
        }
        else
        {
            char row[LCD_LINE_SIZE];
            snprintf(row, sizeof(row), "M:%-4.4s D:%-4.4s",
                     services.mqtt_connected ? "OK" : (services.mqtt_configured ? "WAIT" : "OFF"),
                     services.mdns_running ? "OK" : "WAIT");
            draw_commit("SERVICES", row);
        }
        return;
    }

    if (d->stage == LCD_STARTUP_STAGE_POST)
    {
        const char *result = d->post_complete ? (d->post_passed ? "OK" : "FAIL") : "WAIT";
        if (lcd_geometry_is_20x4())
        {
            draw_commit_rows((const char *[]){"SYSTEM SELF-CHECK", "POWER      OK", "CONTROL    OK", result});
        }
        else if ((elapsed / 650U) % 2U == 0U)
        {
            draw_commit("SYSTEM CHECK", "POWER      OK");
        }
        else
        {
            draw_commit("SYSTEM CHECK", result);
        }
        return;
    }

    if (lcd_geometry_is_20x4())
    {
        draw_commit_rows((const char *[]){"", "  SYSTEM READY OK", "", "  INVERTER ONLINE"});
    }
    else
    {
        draw_commit("SYSTEM READY OK", "INVERTER ONLINE");
    }
}

static const char *startup_stage_label(uint8_t pct)
{
    if (pct < 30U)
        return "WAKING SYSTEM";
    if (pct < 60U)
        return "CHECKING HARDWARE";
    if (pct < 85U)
        return "PREPARING OUTPUT";
    return "READY TO DELIVER";
}

static void draw_loading(const lcd_loading_data_t *d)
{
    uint32_t elapsed = _lcd_get_time_ms() - d->start_ms;
    uint8_t pct = d->live_progress ? d->progress_pct
                                   : loading_progress(elapsed, d->duration_ms);
    char bar[LCD_LINE_SIZE];
    format_loading_bar(bar, sizeof(bar), pct);

    if (lcd_geometry_is_20x4())
    {
        char status[LCD_LINE_SIZE];
        if (d->live_progress)
        {
            static const char spinner[] = "|/-\\";
            snprintf(status, sizeof(status), "  %-17.17s%c",
                     d->status[0] ? d->status : "WAIT",
                     spinner[d->spinner_frame % (sizeof(spinner) - 1U)]);
        }
        else
        {
            snprintf(status, sizeof(status), "  %s", startup_stage_label(pct));
        }
        char progress[LCD_LINE_SIZE];
        snprintf(progress, sizeof(progress), "SYSTEM STARTING %3u%%", pct);
        const char *rows[] = {progress, bar, status, ""};
        draw_commit_rows(rows);
    }
    else
    {
        char row0[LCD_LINE_SIZE];
        if (d->live_progress)
        {
            static const char spinner[] = "|/-\\";
            snprintf(row0, sizeof(row0), "STARTING %3u%% %c", pct,
                     spinner[d->spinner_frame % (sizeof(spinner) - 1U)]);
        }
        else
        {
            snprintf(row0, sizeof(row0), "STARTING %3u%%", pct);
        }
        draw_commit(row0, bar);
    }
}

static void draw_wifi_scan(const lcd_wifi_scan_data_t *d)
{
    static const char spinner[] = {'|', '/', '-', '\\'};
    const char spin = spinner[d->spinner_frame % (sizeof(spinner) / sizeof(spinner[0]))];
    const char marker = lcd_geometry_is_20x4() ? CHAR_WIFI_TX : CHAR_BAR_5;

    if (lcd_geometry_is_20x4())
    {
        char rows[4][LCD_LINE_SIZE];
        if (d->stage == LCD_WIFI_SCAN_SCANNING)
        {
            snprintf(rows[0], LCD_LINE_SIZE, "WI-FI SCAN %c F:%02u", spin, d->count);
            if (d->count == 0U)
            {
                snprintf(rows[1], LCD_LINE_SIZE, "SEARCHING...     ");
                snprintf(rows[2], LCD_LINE_SIZE, "PLEASE WAIT      ");
                rows[3][0] = '\0';
            }
            else
            {
                /* 3 rows, matching the scroll window in handle_wifi_scan_move(). */
                for (uint8_t line = 0U; line < 3U; ++line)
                {
                    const uint8_t idx = d->top_index + line;
                    if (idx < d->count)
                    {
                        format_wifi_scan_row(rows[line + 1U], LCD_LINE_SIZE,
                                             idx == d->selected_index ? marker : ' ',
                                             d->ssid[idx], d->rssi[idx]);
                    }
                    else
                    {
                        snprintf(rows[line + 1U], LCD_LINE_SIZE, "%-20s", "");
                    }
                }
            }
        }
        else if (d->stage == LCD_WIFI_SCAN_FAILED)
        {
            const char *failed_rows[] = {"WI-FI SCAN FAILED", "",
                                         "", ""};
            draw_commit_rows(failed_rows);
            return;
        }
        else if (d->count == 0U)
        {
            const char *done_rows[] = {"NO NETWORKS FOUND", "",
                                       "", ""};
            draw_commit_rows(done_rows);
            return;
        }
        else
        {
            for (uint8_t line = 0U; line < 4U; ++line)
            {
                const uint8_t idx = d->top_index + line;
                if (idx < d->count)
                {
                    format_wifi_scan_row(rows[line], LCD_LINE_SIZE,
                                         idx == d->selected_index ? marker : ' ',
                                         d->ssid[idx], d->rssi[idx]);
                }
                else
                {
                    snprintf(rows[line], LCD_LINE_SIZE, "%-20s", "");
                }
            }
        }
        const char *row_ptrs[] = {rows[0], rows[1], rows[2], rows[3]};
        draw_commit_rows(row_ptrs);
    }
    else if (d->stage == LCD_WIFI_SCAN_SCANNING)
    {
        char row0[LCD_LINE_SIZE];
        char row1[LCD_LINE_SIZE];
        snprintf(row0, LCD_LINE_SIZE, "SCAN %c FOUND:%02u", spin, d->count);
        if (d->count == 0U)
        {
            row1[0] = '\0';
        }
        else
        {
            const uint8_t idx = d->selected_index < d->count ? d->selected_index : 0U;
            format_wifi_scan_row(row1, LCD_LINE_SIZE, marker,
                                 d->ssid[idx], d->rssi[idx]);
        }
        draw_commit(row0, row1);
    }
    else if (d->stage == LCD_WIFI_SCAN_FAILED)
    {
        draw_commit("SCAN FAILED", "");
    }
    else if (d->count == 0U)
    {
        draw_commit("NO NETWORKS", "");
    }
    else
    {
        const uint8_t idx = d->selected_index < d->count ? d->selected_index : 0U;
        char row0[LCD_LINE_SIZE];
        char row1[LCD_LINE_SIZE];
        snprintf(row0, LCD_LINE_SIZE, "NET%02u/%02u",
                 (unsigned)(idx + 1U), (unsigned)d->count);
        format_wifi_scan_row(row1, LCD_LINE_SIZE, marker,
                             d->ssid[idx], d->rssi[idx]);
        draw_commit(row0, row1);
    }
}

static const char *wifi_auth_label(uint8_t authmode)
{
    switch ((wifi_auth_mode_t)authmode)
    {
    case WIFI_AUTH_OPEN:
        return "OPEN";
    case WIFI_AUTH_WEP:
        return "WEP";
    case WIFI_AUTH_WPA_PSK:
        return "WPA";
    case WIFI_AUTH_WPA2_PSK:
        return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK:
        return "WPA/WPA2";
    case WIFI_AUTH_WPA3_PSK:
        return "WPA3";
    default:
        return "UNKNOWN";
    }
}

static void draw_wifi_network_details(const lcd_wifi_network_detail_data_t *d)
{
    if (lcd_geometry_is_20x4())
    {
        char rows[4][LCD_LINE_SIZE];
        snprintf(rows[0], LCD_LINE_SIZE, "NETWORK DETAILS");
        snprintf(rows[1], LCD_LINE_SIZE, "%-20.20s", d->ssid);
        snprintf(rows[2], LCD_LINE_SIZE, "Signal:%4d dBm", (int)d->rssi);
        if (d->channel > 0U)
        {
            snprintf(rows[3], LCD_LINE_SIZE, "%-6.6s C%02u",
                     wifi_auth_label(d->authmode), (unsigned)d->channel);
        }
        else
        {
            snprintf(rows[3], LCD_LINE_SIZE, "%-8.8s C--",
                     wifi_auth_label(d->authmode));
        }
        draw_commit_rows((const char *[]){rows[0], rows[1], rows[2], rows[3]});
    }
    else
    {
        char row0[LCD_LINE_SIZE];
        char row1[LCD_LINE_SIZE];
        switch (d->page % 3U)
        {
        case 0:
            snprintf(row0, LCD_LINE_SIZE, "%-16.16s", d->ssid);
            snprintf(row1, LCD_LINE_SIZE, "SIG:%d dBm", (int)d->rssi);
            break;
        case 1:
            snprintf(row0, LCD_LINE_SIZE, "SECURITY:");
            if (d->channel > 0U)
            {
                snprintf(row1, LCD_LINE_SIZE, "%-9.9s C:%u",
                         wifi_auth_label(d->authmode), (unsigned)d->channel);
            }
            else
            {
                snprintf(row1, LCD_LINE_SIZE, "%-9.9s C:--",
                         wifi_auth_label(d->authmode));
            }
            break;
        default:
            snprintf(row0, LCD_LINE_SIZE, "CONNECT?");
            snprintf(row1, LCD_LINE_SIZE, "Confirm choice");
            break;
        }
        draw_commit(row0, row1);
    }
}

static char wifi_password_display_char(char current)
{
    /* A visible placeholder keeps the initial space character distinguishable
     * on a monochrome LCD; the actual selected character is shown in the C:
     * field on the second row. */
    return current == ' ' ? '_' : (current ? current : '_');
}

static void format_wifi_password_positions(char *out, size_t out_len,
                                           const lcd_wifi_password_data_t *d)
{
    const size_t field_width = LCD_COLS > 2U ? LCD_COLS - 2U : 1U;
    const size_t cursor = d->length;
    const size_t start = cursor >= field_width ? cursor - field_width + 1U : 0U;
    const char current = wifi_password_display_char(d->current_char);

    if (out_len == 0U)
    {
        return;
    }
    memset(out, '.', out_len);
    out[0] = '[';
    if (out_len > 1U)
    {
        const size_t drawable = out_len - 2U < field_width ? out_len - 2U : field_width;
        for (size_t column = 0U; column < drawable; ++column)
        {
            const size_t position = start + column;
            if (position < d->length)
            {
                out[column + 1U] = '*';
            }
            else if (position == cursor && position < LCD_WIFI_PASSWORD_MAX_LEN)
            {
                out[column + 1U] = current;
            }
            else
            {
                out[column + 1U] = '.';
            }
        }
        out[drawable + 1U] = ']';
        out[drawable + 2U] = '\0';
    }
    else
    {
        out[1] = '\0';
    }
}

static void draw_wifi_password(const lcd_wifi_password_data_t *d)
{
    char positions[LCD_LINE_SIZE] = {0};
    format_wifi_password_positions(positions, sizeof(positions), d);
    const unsigned position = d->length < LCD_WIFI_PASSWORD_MAX_LEN
                                  ? (unsigned)d->length + 1U
                                  : (unsigned)LCD_WIFI_PASSWORD_MAX_LEN;
    const char current = wifi_password_display_char(d->current_char);

    if (lcd_geometry_is_20x4())
    {
        char rows[4][LCD_LINE_SIZE];
        snprintf(rows[0], LCD_LINE_SIZE, "%-20.20s", positions);
        snprintf(rows[1], LCD_LINE_SIZE, "P:%02u C:%c", position, current);
        snprintf(rows[2], LCD_LINE_SIZE, "SSID:%-15.15s", d->ssid);
        rows[3][0] = '\0';
        const char *row_ptrs[] = {rows[0], rows[1], rows[2], rows[3]};
        draw_commit_rows(row_ptrs);
    }
    else
    {
        char row1[LCD_LINE_SIZE];
        snprintf(row1, LCD_LINE_SIZE, "P:%02u C:%c", position, current);
        draw_commit(positions, row1);
    }
}

static void draw_wifi_status(const lcd_wifi_status_data_t *d)
{
    if (lcd_geometry_is_20x4())
    {
        char rows[4][LCD_LINE_SIZE];
        switch (d->page % 3U)
        {
        case 0:
            snprintf(rows[0], LCD_LINE_SIZE, "WI-FI STATUS");
            snprintf(rows[1], LCD_LINE_SIZE, "State: %-13.13s", d->state);
            snprintf(rows[2], LCD_LINE_SIZE, "SSID: %-14.14s", d->ssid);
            snprintf(rows[3], LCD_LINE_SIZE, "%-20.20s", d->hostname);
            break;
        case 1:
            snprintf(rows[0], LCD_LINE_SIZE, "IP: %-16.16s", d->ip);
            snprintf(rows[1], LCD_LINE_SIZE, "GW: %-16.16s", d->gateway);
            snprintf(rows[2], LCD_LINE_SIZE, "IP: %-3s LINK: %-5s",
                     d->got_ip ? "YES" : "NO", d->connected ? "UP" : "DOWN");
            snprintf(rows[3], LCD_LINE_SIZE, "%-20.20s", d->hostname);
            break;
        default:
            snprintf(rows[0], LCD_LINE_SIZE, "Signal: %d dBm", d->rssi);
            snprintf(rows[1], LCD_LINE_SIZE, "Internet: %-8s",
                     d->internet_available ? "ONLINE" : "OFFLINE");
            snprintf(rows[2], LCD_LINE_SIZE, "Wi-Fi: %-10.10s", d->state);
            snprintf(rows[3], LCD_LINE_SIZE, "%-20.20s", d->hostname);
            break;
        }
        const char *row_ptrs[] = {rows[0], rows[1], rows[2], rows[3]};
        draw_commit_rows(row_ptrs);
    }
    else
    {
        char row0[LCD_LINE_SIZE];
        char row1[LCD_LINE_SIZE];
        switch (d->page % 6U)
        {
        case 0:
            snprintf(row0, LCD_LINE_SIZE, "WiFi: %-10.10s", d->state);
            snprintf(row1, LCD_LINE_SIZE, "%-16.16s", d->ssid);
            break;
        case 1:
            snprintf(row0, LCD_LINE_SIZE, "IP Address:");
            snprintf(row1, LCD_LINE_SIZE, "%-16.16s", d->ip);
            break;
        case 2:
            snprintf(row0, LCD_LINE_SIZE, "Signal:");
            snprintf(row1, LCD_LINE_SIZE, "%d dBm", (int)d->rssi);
            break;
        case 3:
            snprintf(row0, LCD_LINE_SIZE, "Internet:");
            snprintf(row1, LCD_LINE_SIZE, "%s",
                     d->connected ? (d->internet_available ? "Available" : "Offline") : "N/A");
            break;
        case 4:
            snprintf(row0, LCD_LINE_SIZE, "Device name 1/2");
            snprintf(row1, LCD_LINE_SIZE, "%.16s", d->hostname);
            break;
        default:
            snprintf(row0, LCD_LINE_SIZE, "Device name 2/2");
            snprintf(row1, LCD_LINE_SIZE, "%s",
                     strlen(d->hostname) > 16U ? d->hostname + 16U : "");
            break;
        }
        draw_commit(row0, row1);
    }
}

static void draw_wifi_clients(const lcd_wifi_clients_data_t *d)
{
    if (d->count == 0U)
    {
        if (lcd_geometry_is_20x4())
        {
            draw_commit_rows((const char *[]){"AP CLIENTS: 0", "No devices", "", ""});
        }
        else
        {
            draw_commit("AP CLIENTS: 0", "");
        }
        return;
    }
    if (lcd_geometry_is_20x4())
    {
        char rows[4][LCD_LINE_SIZE];
        snprintf(rows[0], LCD_LINE_SIZE, "AP CLIENTS %u/4", (unsigned)d->count);
        for (uint8_t row = 1U; row < 4U; ++row)
        {
            const uint8_t index = row - 1U;
            if (index < d->count)
            {
                snprintf(rows[row], LCD_LINE_SIZE, "%c%.17s",
                         index == d->selected ? '>' : ' ', d->mac[index]);
            }
            else
            {
                rows[row][0] = '\0';
            }
        }
        draw_commit_rows((const char *[]){rows[0], rows[1], rows[2], rows[3]});
    }
    else
    {
        char row0[LCD_LINE_SIZE];
        snprintf(row0, LCD_LINE_SIZE, ">%-.15s", d->mac[d->selected]);
        draw_commit(row0, "");
    }
}

static void draw_wifi_connecting(const lcd_wifi_connect_data_t *d)
{
    static uint8_t frame = 0;
    frame = (uint8_t)((frame + 1U) % 4U);

    if (lcd_geometry_is_20x4())
    {
        char rows[4][LCD_LINE_SIZE];
        if (d->connected)
        {
            snprintf(rows[0], LCD_LINE_SIZE, "WI-FI CONNECTED");
            snprintf(rows[1], LCD_LINE_SIZE, "%c  %-15.15s",
                     CHAR_WIFI_DEVICE_LOCAL, d->ssid);
            snprintf(rows[2], LCD_LINE_SIZE, "RSSI: %4d dBm", (int)d->rssi);
            snprintf(rows[3], LCD_LINE_SIZE, "%-20.20s",
                     d->detail[0] ? d->detail : "LINK ESTABLISHED");
        }
        else if (d->failed)
        {
            snprintf(rows[0], LCD_LINE_SIZE, "WI-FI CONNECTION");
            snprintf(rows[1], LCD_LINE_SIZE, "FAILED: %-12.12s",
                     d->detail[0] ? d->detail : "Try again");
            snprintf(rows[2], LCD_LINE_SIZE, "RSSI: %4d dBm", (int)d->rssi);
            rows[3][0] = '\0';
        }
        else if (d->timed_out)
        {
            snprintf(rows[0], LCD_LINE_SIZE, "WI-FI TIMEOUT");
            snprintf(rows[1], LCD_LINE_SIZE, "%-20.20s", d->ssid);
            snprintf(rows[2], LCD_LINE_SIZE, "RSSI: %4d dBm", (int)d->rssi);
            snprintf(rows[3], LCD_LINE_SIZE, "%-20.20s",
                     d->detail[0] ? d->detail : "Connection failed");
        }
        else
        {
            const char *activity[] = {"CONNECTING    ", "CONNECTING .  ",
                                      "CONNECTING .. ", "CONNECTING ..."};
            snprintf(rows[0], LCD_LINE_SIZE, "%s", activity[frame]);
            snprintf(rows[1], LCD_LINE_SIZE, "%c %c%c %c %-11.11s",
                     CHAR_WIFI_DEVICE_LOCAL, CHAR_WIFI_LINK, CHAR_WIFI_LINK,
                     CHAR_WIFI_DEVICE_REMOTE, d->ssid);
            snprintf(rows[2], LCD_LINE_SIZE, "RSSI: %4d dBm", (int)d->rssi);
            snprintf(rows[3], LCD_LINE_SIZE, "%c WAITING FOR AP",
                     CHAR_WIFI_RX);
        }
        draw_commit_rows((const char *[]){rows[0], rows[1], rows[2], rows[3]});
    }
    else
    {
        char r0[LCD_LINE_SIZE];
        char r1[LCD_LINE_SIZE];
        char rssi[8];
        if (d->rssi <= -127)
        {
            snprintf(rssi, sizeof(rssi), "--");
        }
        else
        {
            snprintf(rssi, sizeof(rssi), "%d", (int)d->rssi);
        }
        if (d->connected)
        {
            snprintf(r0, LCD_LINE_SIZE, "OK R:%s", rssi);
            snprintf(r1, LCD_LINE_SIZE, "%-16.16s", d->ssid);
        }
        else if (d->failed)
        {
            snprintf(r0, LCD_LINE_SIZE, "CONNECT FAILED");
            snprintf(r1, LCD_LINE_SIZE, "%-16.16s",
                     d->detail[0] ? d->detail : "Try again");
        }
        else if (d->timed_out)
        {
            snprintf(r0, LCD_LINE_SIZE, "TO R:%s", rssi);
            snprintf(r1, LCD_LINE_SIZE, "%-16.16s",
                     d->detail[0] ? d->detail : "No connection");
        }
        else
        {
            static const char spinner[] = {'|', '/', '-', '\\'};
            snprintf(r0, LCD_LINE_SIZE, "CONN%c R:%s",
                     spinner[frame], rssi);
            snprintf(r1, LCD_LINE_SIZE, "%-16.16s", d->ssid);
        }
        draw_commit(r0, r1);
    }
}

static void format_empty_pin_slots(char *line, size_t line_size)
{
    pin_entry_ctx_t empty_ctx = {0};
    empty_ctx.cursor = SECURITY_PIN_LEN;
    pin_entry_render_line(&empty_ctx, line, line_size);
}

static void format_initial_pin_slots(char *line, size_t line_size)
{
    /* A reset PIN context starts at digit zero, ready for the first input. */
    pin_entry_ctx_t initial_ctx = {0};
    pin_entry_render_line(&initial_ctx, line, line_size);
}

static void draw_factory_reset(const factory_reset_ctx_t *d)
{
    factory_reset_action_t action = atomic_load(&d->action);
    const char *r0, *r1;
    switch (d->phase)
    {
    case FACTORY_PHASE_CONFIRM:
        switch (action)
        {
        case FACTORY_ACTION_CLEAR_SETTINGS:
            r0 = "CLEAR SETTINGS? ";
            r1 = "Confirm choice";
            break;
        case FACTORY_ACTION_ERASE_LOGS:
            r0 = "ERASE LOGS?     ";
            r1 = "Confirm choice";
            break;
        case FACTORY_ACTION_RESET_ALL:
        default:
            r0 = "FACTORY RESET?  ";
            r1 = "Confirm choice";
            break;
        }
        draw_commit(r0, r1);
        break;

    case FACTORY_PHASE_PROGRESS:
        switch (action)
        {
        case FACTORY_ACTION_CLEAR_SETTINGS:
            r0 = "CLEARING...     ";
            break;
        case FACTORY_ACTION_ERASE_LOGS:
            r0 = "ERASING LOGS... ";
            break;
        case FACTORY_ACTION_RESET_ALL:
        default:
            r0 = "RESETTING...    ";
            break;
        }
        lcd_show_loading(r0, 1500, LCD_SCREEN_FACTORY_RESET);
        break;

    case FACTORY_RESET_PIN_ENTRY:
    {
        const bool locked = factory_reset_is_locked_out(&sys_lcd.factory_reset);
        const bool pin_reset_pending =
            factory_reset_pin_reset_pending(&sys_lcd.factory_reset);
        const uint8_t attempts_left =
            security_attempts_remaining_for_scope(SECURITY_LOCKOUT_FACTORY_RESET);

        if (lcd_geometry_is_20x4())
        {
            char pin_line[LCD_LINE_SIZE];
            char attempt_line[LCD_LINE_SIZE];
            if (pin_reset_pending)
                format_initial_pin_slots(pin_line, sizeof(pin_line));
            else
                pin_entry_render_line(&d->pin_ctx, pin_line, sizeof(pin_line));

            if (locked)
            {
                const int64_t remaining_ms =
                    security_lockout_remaining_ms_for_scope(
                        SECURITY_LOCKOUT_FACTORY_RESET);
                const uint32_t remaining_s = (remaining_ms > 0)
                                                 ? (uint32_t)(remaining_ms / 1000) + 1U
                                                 : 0U;
                char rows[4][LCD_LINE_SIZE];
                snprintf(rows[0], LCD_LINE_SIZE, "FACTORY RESET");
                snprintf(rows[1], LCD_LINE_SIZE, "PIN LOCKED");
                snprintf(rows[2], LCD_LINE_SIZE, "%-16s", pin_line);
                snprintf(rows[3], LCD_LINE_SIZE, "Retry in %2lus",
                         (unsigned long)remaining_s);
                const char *row_ptrs[] = {rows[0], rows[1], rows[2], rows[3]};
                draw_commit_rows(row_ptrs);
                return;
            }

            snprintf(attempt_line, sizeof(attempt_line),
                     "Attempts left: %u/5", (unsigned)attempts_left);
            const char *rows[] = {
                "FACTORY RESET PIN",
                pin_line,
                attempt_line,
                ""};
            draw_commit_rows(rows);
            return;
        }

        if (locked)
        {
            const int64_t remaining_ms =
                security_lockout_remaining_ms_for_scope(
                    SECURITY_LOCKOUT_FACTORY_RESET);
            const uint32_t remaining_s = (remaining_ms > 0)
                                             ? (uint32_t)(remaining_ms / 1000) + 1U
                                             : 0U;
            char r0_buf[LCD_LINE_SIZE];
            snprintf(r0_buf, sizeof(r0_buf), "LOCKED %2lus",

                     (unsigned long)remaining_s);
            char pin_slots[LCD_LINE_SIZE];
            format_empty_pin_slots(pin_slots, sizeof(pin_slots));
            draw_commit(r0_buf, pin_slots);
            return;
        }

        char r0[LCD_LINE_SIZE], r1[LCD_LINE_SIZE];
        snprintf(r0, sizeof(r0), "%-16s", "Enter PIN:      ");
        if (pin_reset_pending)
            format_initial_pin_slots(r1, sizeof(r1));
        else
            pin_entry_render_line(&d->pin_ctx, r1, sizeof(r1));
        draw_commit(r0, r1);
        break;
    }

    case FACTORY_PHASE_DONE:
        switch (action)
        {
        case FACTORY_ACTION_CLEAR_SETTINGS:
            r0 = "SETTINGS CLEARED";
            r1 = "DEFAULT LOADED  ";
            break;
        case FACTORY_ACTION_ERASE_LOGS:
            r0 = "LOGS ERASED     ";
            r1 = "System Clean    ";
            break;
        case FACTORY_ACTION_RESET_ALL:
        default:
            r0 = "RESET COMPLETE  ";
            r1 = "Restarting...   ";
            break;
        }
        ESP_LOGI("FACTORY_RESET", "Drawing DONE screen");
        if (atomic_load(&sys_lcd.factory_reset.action) == FACTORY_ACTION_RESET_ALL)
            draw_commit(r0, r1);
        else
            lcd_flash_info_to(r0, r1, 2000, LCD_SCREEN_MAIN);
        break;

    case FACTORY_PHASE_IDLE:
    {
        draw_commit("Factory Reset   ", "Select an option");
        break;
    }
    }
}

/*==============================================================================
  Security screen draw helpers
  All draw_security_* functions are self-contained: they build their own
  stack buffers and call draw_commit() themselves. Callers must NOT call
  draw_commit() again after any of these.
==============================================================================*/

/* Submenu item labels — order must match menu_selection indices 0/1/2. */
static const char *const SECURITY_MENU_ITEMS[] = {
    "Change PIN",
    "View Status",
    "Reset PIN",
};
#define SECURITY_MENU_COUNT \
    ((uint8_t)(sizeof(SECURITY_MENU_ITEMS) / sizeof(SECURITY_MENU_ITEMS[0])))

/*------------------------------------------------------------------------------
  draw_security_submenu()
  Scrolling 2-row cursor list for SECURITY_PHASE_IDLE.
  Reads sys_state.menu_selection under a brief sys_state_mutex take (10 ms
  timeout) so we never read a value torn mid-update by the button task.

  Scroll rule: selected item is always visible.
    selection=0 -> top=0  : row0=item[0]>, row1=item[1]
    selection=1 -> top=0  : row0=item[0],  row1=item[1]>
    selection=2 -> top=1  : row0=item[1],  row1=item[2]>

  Layout on the 16-char display:
    ">Change PIN     "
    " View Status    "
------------------------------------------------------------------------------*/
static void draw_security_submenu(void)
{
    uint8_t selection = 0;
    if (xSemaphoreTake(sys_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        selection = (uint8_t)sys_state.menu_selection;
        xSemaphoreGive(sys_state_mutex);
    }

    /* Defensive clamp. */
    if (selection >= SECURITY_MENU_COUNT)
        selection = SECURITY_MENU_COUNT - 1;

    /* Compute top of visible window. */
    uint8_t top = 0;
    if (selection >= 1)
        top = selection - 1;
    if (SECURITY_MENU_COUNT >= 2 && top + 1 >= SECURITY_MENU_COUNT)
        top = SECURITY_MENU_COUNT - 2;

    char r0[LCD_LINE_SIZE], r1[LCD_LINE_SIZE];

    snprintf(r0, sizeof(r0), "%c%-15s",
             (top == selection) ? '>' : ' ',
             SECURITY_MENU_ITEMS[top]);

    uint8_t bot = top + 1;
    if (bot < SECURITY_MENU_COUNT)
        snprintf(r1, sizeof(r1), "%c%-15s",
                 (bot == selection) ? '>' : ' ',
                 SECURITY_MENU_ITEMS[bot]);
    else
        snprintf(r1, sizeof(r1), "%-16s", "");

    draw_commit(r0, r1);
}

/*------------------------------------------------------------------------------
  draw_security_lockout()
  Shown whenever security_is_locked_out() is true during SECURITY_PHASE_PIN_FLOW.
  Displays a live countdown so the user isn't left staring at a frozen
  digit-entry screen with no explanation.
------------------------------------------------------------------------------*/
/*------------------------------------------------------------------------------
  draw_security_status()
  Shown for SECURITY_PHASE_VIEW_STATUS.
  Three possible states, in priority order:
    1. Locked out   -> show countdown
    2. Default PIN  -> warn user to change it
    3. Custom PIN   -> confirm all good
------------------------------------------------------------------------------*/
static void draw_security_status()
{
    char line1[LCD_LINE_SIZE], line2[LCD_LINE_SIZE];
    if (security_pin_change_required())
    {
        snprintf(line1, LCD_LINE_SIZE, "PIN Status:");
        snprintf(line2, LCD_LINE_SIZE, "Default (0000)");
    }
    else if (security_is_locked_out())
    {
        uint32_t remaining_s =
            (uint32_t)((security_lockout_remaining_ms() + 999) / 1000);
        snprintf(line1, LCD_LINE_SIZE, "PIN Status:");
        snprintf(line2, LCD_LINE_SIZE, "Locked %lus", (unsigned long)remaining_s);
    }
    else
    {
        snprintf(line1, LCD_LINE_SIZE, "PIN Status:");
        snprintf(line2, LCD_LINE_SIZE, "Custom, OK");
    }
    draw_commit(line1, line2);
}

/*------------------------------------------------------------------------------
  draw_security_pin_flow()
  Renders digit-entry for Change-PIN and Reset-PIN flows.

  Row 0: context label driven by change_pin_phase_t so the user always
         knows which sub-step they're on (Old / New / Confirm).
  Row 1: digit glyphs from pin_entry_render_line():
         - Active digit: live (0-9)
         - Confirmed digit: '*' (masked)
         - Pending digit: '_' (placeholder)

  Internally:
  1. If locked out, delegates to draw_security_lockout() immediately --
     no need to touch change_pin_ctx at all.
  2. Takes change_pin_mutex with a 20ms timeout to snapshot change_pin_ctx.
     If the mutex is busy (button task mid-update), skips this frame
     rather than blocking lcd_task or rendering a torn struct.

  Returns true if a frame was drawn, false if the frame was skipped.
------------------------------------------------------------------------------*/
static bool draw_security_pin_flow(change_pin_phase_t flow_phase,
                                   security_action_t security_action)
{
    const security_lockout_scope_t scope =
        (security_action == SECURITY_ACTION_OTA_AUTH)
            ? SECURITY_LOCKOUT_OTA
            : SECURITY_LOCKOUT_GENERAL;
    if (security_is_locked_out_for_scope(scope))
    {
        const uint32_t remaining_s =
            (uint32_t)((security_lockout_remaining_ms_for_scope(scope) + 999) / 1000);
        const char *lock_title =
            (security_action == SECURITY_ACTION_OTA_AUTH) ? "OTA LOCKED" : "PIN LOCKED";

        if (lcd_geometry_is_20x4())
        {
            char rows[4][LCD_LINE_SIZE];
            snprintf(rows[0], sizeof(rows[0]), "%-*.*s", LCD_COLS, LCD_COLS,
                     lock_title);
            format_empty_pin_slots(rows[1], sizeof(rows[1]));
            snprintf(rows[2], sizeof(rows[2]), "Retry in %2lus",
                     (unsigned long)remaining_s);
            rows[3][0] = '\0';
            const char *row_ptrs[] = {rows[0], rows[1], rows[2], rows[3]};
            draw_commit_rows(row_ptrs);
        }
        else
        {
            char row0[LCD_LINE_SIZE];
            snprintf(row0, sizeof(row0), "%s %2lus", lock_title,
                     (unsigned long)remaining_s);
            char pin_slots[LCD_LINE_SIZE];
            format_empty_pin_slots(pin_slots, sizeof(pin_slots));
            draw_commit(row0, pin_slots);
        }
        return true;
    }

    change_pin_ctx_t pin_snap;
    if (xSemaphoreTake(change_pin_mutex, pdMS_TO_TICKS(20)) != pdTRUE)
    {
        /* Button task is holding the mutex this tick -- safe to skip. */
        ESP_LOGD(TAG, "Security: change_pin_mutex busy, skipping frame");
        return false;
    }
    memcpy(&pin_snap, &change_pin_ctx, sizeof(pin_snap));
    xSemaphoreGive(change_pin_mutex);

    char r0[LCD_LINE_SIZE], r1[LCD_LINE_SIZE];
    const char *label = "Enter PIN:";

    if (security_action == SECURITY_ACTION_OTA_AUTH)
    {
        label = "OTA PIN:";
    }
    else
    {
        switch (flow_phase)
        {
        case CHANGE_PIN_VERIFY_OLD:
            label = "Enter Old PIN:";
            break;
        case CHANGE_PIN_ENTER_NEW:
            label = "Enter New PIN:";
            break;
        case CHANGE_PIN_CONFIRM_NEW:
            label = "Confirm PIN:";
            break;
        default:
            break;
        }
    }

    snprintf(r0, sizeof(r0), "%-*.*s", LCD_COLS, LCD_COLS, label);
    pin_entry_render_line(&pin_snap.pin_ctx, r1, sizeof(r1));
    draw_commit(r0, r1);
    return true;
}

/*------------------------------------------------------------------------------
  draw_security()
  Top-level dispatcher for LCD_SCREEN_SECURITY.
  Switches on security_phase_t, which is _Atomic and safe to read from
  snap (the mutex-protected copy taken at the top of each lcd_task tick).
------------------------------------------------------------------------------*/
static void draw_security(const lcd_security_data_t *d)
{
    security_phase_t sec_phase = atomic_load(&d->phase);
    security_action_t sec_action = atomic_load(&d->action);

    switch (sec_phase)
    {
    /* ── Idle: browsing the submenu list ─────────────────────────────── */
    case SECURITY_PHASE_IDLE:
        draw_security_submenu();
        break;

    /* ── PIN flow: Change PIN or Reset PIN ───────────────────────────── */
    case SECURITY_PHASE_PIN_FLOW:
    {
        /* Need change_pin_ctx.phase for the row-0 label.
         * Take the mutex briefly just to read one field. */
        change_pin_phase_t flow_phase = CHANGE_PIN_VERIFY_OLD;
        if (xSemaphoreTake(change_pin_mutex, pdMS_TO_TICKS(20)) == pdTRUE)
        {
            flow_phase = change_pin_ctx.phase;
            xSemaphoreGive(change_pin_mutex);
        }
        /* draw_security_pin_flow() takes its own full snapshot internally. */
        draw_security_pin_flow(flow_phase, sec_action);
        break;
    }

    /* ── View status: PIN state readout ─────────────────────────────── */
    case SECURITY_PHASE_VIEW_STATUS:
        draw_security_status();
        break;

    /* ── Unknown phase: defensive reset ─────────────────────────────── */
    default:
        ESP_LOGW(TAG, "Unknown security phase %d -- resetting to IDLE", sec_phase);
        xSemaphoreTake(sys_state_mutex, portMAX_DELAY);
        atomic_store(&sys_lcd.security.phase, SECURITY_PHASE_IDLE);
        atomic_store(&sys_lcd.security.action, SECURITY_ACTION_NONE);
        xSemaphoreGive(sys_state_mutex);
        break;
    }

    (void)sec_action; /* available for logging/future use */
}

/*==============================================================================
  LCD reinit helper — called when integrity check fails
==============================================================================*/
void lcd_task_reinit(lcd_screen_id_t *last_screen)
{
    /* Save important state before wipe. */
    uint8_t saved_sub_page = sys_lcd.main.sub_page;
    uint32_t saved_interval = sys_lcd.main.sub_page_interval_ms;
    security_phase_t saved_sec_phase = atomic_load(&sys_lcd.security.phase);
    security_action_t saved_sec_action = atomic_load(&sys_lcd.security.action);

    memset(&sys_lcd, 0, sizeof(sys_lcd));

    /* Restore main-screen cycling state. */
    sys_lcd.main.sub_page = saved_sub_page;
    sys_lcd.main.sub_page_interval_ms = saved_interval;

    /* Restore or cleanly abort security state.
     * If a PIN flow was in progress when corruption occurred, aborting it
     * cleanly is safer than trying to resume with potentially torn ctx. */
    if (saved_sec_phase == SECURITY_PHASE_PIN_FLOW)
    {
        atomic_store(&sys_lcd.security.phase, SECURITY_PHASE_IDLE);
        atomic_store(&sys_lcd.security.action, SECURITY_ACTION_NONE);
        xSemaphoreTake(change_pin_mutex, portMAX_DELAY);
        memset(&change_pin_ctx, 0, sizeof(change_pin_ctx));
        xSemaphoreGive(change_pin_mutex);
        ESP_LOGW("LCD_REINIT",
                 "Security PIN flow aborted: LCD corruption recovery");
    }
    else
    {
        atomic_store(&sys_lcd.security.phase, saved_sec_phase);
        atomic_store(&sys_lcd.security.action, saved_sec_action);
    }

    /* Reinitialize LCD hardware and force full redraw. */
    const esp_err_t init_err = lcd_init(LCD_ADDR, SDA_PIN, SCL_PIN);
    if (init_err != ESP_OK)
    {
        ESP_LOGE("LCD_REINIT", "LCD reinitialization failed: %s",
                 esp_err_to_name(init_err));
        return;
    }
    lcd_init_cgram();
    *last_screen = LCD_SCREEN_COUNT;

    /* Reset dirty-check buffers so draw_commit re-writes every character. */
    reset_row_cache();

    ESP_LOGI("LCD_REINIT", "LCD reinitialized, sub_page=%d sec_phase=%d",
             sys_lcd.main.sub_page, (int)atomic_load(&sys_lcd.security.phase));
}

/*==============================================================================
  HELPER FUNCTIONS
==============================================================================*/
static uint32_t _lcd_get_time_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

extern flash_entry_t s_queue[LCD_FLASH_QUEUE_DEPTH];

void lcd_task(void *arg)
{
    lcd_watchdog_init(xTaskGetCurrentTaskHandle());
    lcd_render_state_t snap;
    static lcd_screen_id_t last_screen = LCD_SCREEN_COUNT;
    static uint32_t standby_page_last_change_ms = 0U;
    static uint32_t last_diagnostic_refresh_ms = 0U;
    uint32_t last_lcd_recover_ms = 0U;
    uint32_t last_lcd_refresh_ms = 0U;
    uint8_t lcd_recovery_failures = 0U;
    bool need_clear = true;

    sys_lcd.main.sub_page = MAIN_SUB_OUTPUT;
    sys_lcd.main.sub_page_interval_ms = 5000;

    lcd_integrity_init();

    reset_row_cache();

    ESP_LOGI(TAG, "lcd_task started (%dx%d)", lcd_geometry_cols(), lcd_geometry_rows());
    if (lcd_is_initialized())
    {
        lcd_init_cgram();
    }
    else
    {
        ESP_LOGE(TAG, "LCD task started without an initialized controller");
    }
    lcd_flash_init(xTaskGetCurrentTaskHandle());
    if (sys_event_group != NULL && lcd_is_initialized())
    {
        xEventGroupSetBits(sys_event_group, APP_EVENT_LCD_READY);
    }
    while (1)

    {
        /* ====== STEP 1: LCD health ====== */
        lcd_watchdog_feed();

        /* ====== STEP 1b: LCD I2C RECOVERY ======
         * A failed I2C write (e.g. a timeout while flash/TLS work starves the
         * I2C interrupt) leaves the HD44780's 4-bit nibble alignment shifted;
         * from then on every byte is decoded as garbage and the row cache would
         * keep it on screen. The driver refuses further writes once a write has
         * failed, so resynchronise the controller here, between draw passes,
         * and repaint from scratch. Retry no more than once per interval while
         * the bus is still unreachable. */
        const bool lcd_needs_recovery =
            !lcd_is_initialized() || lcd_io_error_pending();

        if (lcd_needs_recovery)
        {
            const uint32_t recover_now_ms = _lcd_get_time_ms();
            if (recover_now_ms - last_lcd_recover_ms >= LCD_RECOVER_RETRY_MS)
            {
                last_lcd_recover_ms = recover_now_ms;
                esp_err_t recover_err = ESP_ERR_INVALID_STATE;

                if (lcd_is_initialized() && lcd_io_error_pending())
                {
                    ESP_LOGW(TAG,
                             "LCD I2C write failed (%lu total); resynchronising",
                             (unsigned long)lcd_io_error_count());
                    recover_err = lcd_resync();
                }
                else
                {
                    /* Also recover from a failed initialisation/reinitialisation.
                     * Previously the task only entered recovery while the driver
                     * reported itself initialized, leaving a failed init stuck
                     * until the inverter was rebooted. */
                    ESP_LOGW(TAG, "LCD controller not initialized; retrying init");
                    recover_err = lcd_init(LCD_ADDR, SDA_PIN, SCL_PIN);
                }

                if (recover_err != ESP_OK)
                {
                    if (lcd_recovery_failures < UINT8_MAX)
                        lcd_recovery_failures++;

                    ESP_LOGE(TAG, "LCD recovery attempt failed (%s), streak=%u",
                             esp_err_to_name(recover_err),
                             (unsigned)lcd_recovery_failures);

                    /* Repeated nibble resync failures may mean the controller
                     * is in a state the soft sequence cannot recover from.
                     * After a few attempts, perform a complete hardware init.
                     * The normal one-second retry remains in force if this
                     * full initialization also fails. */
                    if (lcd_is_initialized() &&
                        lcd_recovery_failures >= LCD_RECOVER_FULL_INIT_AFTER)
                    {
                        ESP_LOGW(TAG, "LCD resync repeatedly failed; trying full init");
                        recover_err = lcd_init(LCD_ADDR, SDA_PIN, SCL_PIN);
                        if (recover_err != ESP_OK)
                        {
                            ESP_LOGE(TAG, "LCD full init failed: %s",
                                     esp_err_to_name(recover_err));
                        }
                    }
                }

                if (recover_err == ESP_OK && lcd_is_initialized())
                {
                    lcd_recovery_failures = 0U;
                    lcd_init_cgram();
                    reset_row_cache();
                    need_clear = true;
                    last_lcd_refresh_ms = recover_now_ms;
                    ESP_LOGI(TAG, "LCD recovery completed; forcing full redraw");
                }
            }
        }
        else if (lcd_is_initialized())
        {
            /* Cheap self-heal for a character corrupted without an I2C error:
             * periodically forget what is on screen so every row is rewritten.
             * Nothing is cleared, so there is no flicker. */
            const uint32_t refresh_now_ms = _lcd_get_time_ms();
            if (refresh_now_ms - last_lcd_refresh_ms >= LCD_FORCE_REDRAW_MS)
            {
                last_lcd_refresh_ms = refresh_now_ms;
                reset_row_cache();
            }
        }

        /* ====== STEP 2: SNAPSHOT STATE ====== */
        menu_state_t menu_state_snapshot;
        uint8_t menu_selection_snapshot;
        xSemaphoreTake(sys_state_mutex, portMAX_DELAY);
        memcpy(&snap, &sys_lcd, sizeof(snap));
        diag_data.uptime_seconds = (uint32_t)(esp_timer_get_time() / 1000000ULL);
        menu_state_snapshot = sys_state.menu_state;
        menu_selection_snapshot = sys_state.menu_selection;
        xSemaphoreGive(sys_state_mutex);

        /* Uptime and memory diagnostics are live views, not one-time snapshots.
         * Refresh only while those diagnostic items are on screen. */
        const uint32_t diagnostic_now_ms = _lcd_get_time_ms();
        if (snap.screen == LCD_SCREEN_DIAGNOSTIC &&
            menu_state_snapshot == MENU_DIAGNOSTIC &&
            (menu_selection_snapshot == 4U || menu_selection_snapshot == 5U) &&
            (last_diagnostic_refresh_ms == 0U ||
             diagnostic_now_ms - last_diagnostic_refresh_ms >= 1000U))
        {
            if (menu_selection_snapshot == 5U)
            {
                lcd_show_memory_usage_diagnostic();
            }
            else
            {
                lcd_draw_diagnostics_screen(menu_selection_snapshot);
            }
            last_diagnostic_refresh_ms = diagnostic_now_ms;
        }
        else if (snap.screen != LCD_SCREEN_DIAGNOSTIC)
        {
            last_diagnostic_refresh_ms = 0U;
        }

        /* ====== STEP 4: FLASH EXPIRY ====== */
        if (lcd_flash_is_expired())
        {
            ESP_LOGI(TAG, "Flash expired");
            lcd_screen_id_t fallback = lcd_flash_clear_and_get_return();
            if (lcd_flash_queue_has_pending())
            {
                flash_entry_t next;
                if (lcd_flash_dequeue(&next)) {
                    const char *rows[4] = {
                        next.line0, next.line1, next.line2, next.line3
                    };
                    lcd_flash_enqueue_rows_to(rows, next.row_count,
                                              next.duration_ms, next.priority,
                                              next.return_to);
                }
            }
            else
            {
                xSemaphoreTake(sys_state_mutex, portMAX_DELAY);
                sys_lcd.screen = fallback;
                xSemaphoreGive(sys_state_mutex);
            }
        }
        if (lcd_flash_is_active())
            snap.screen = LCD_SCREEN_FLASH_MSG;

        /* ====== STEP 5: MAIN SCREEN SUB-PAGE HANDLING ====== */
        if (!lcd_geometry_is_20x4() && snap.screen == LCD_SCREEN_MAIN)
        {
            const uint32_t now = _lcd_get_time_ms();
            if (snap.main.sub_page_last_change_ms == 0U)
            {
                xSemaphoreTake(sys_state_mutex, portMAX_DELAY);
                sys_lcd.main.sub_page_last_change_ms = now;
                xSemaphoreGive(sys_state_mutex);
            }
            else if (now - snap.main.sub_page_last_change_ms >=
                     (snap.main.sub_page_interval_ms ? snap.main.sub_page_interval_ms : 6000U))
            {
                lcd_main_next_page();
            }
        }
        if (snap.screen != LCD_SCREEN_STANDBY)
        {
            standby_page_last_change_ms = 0U;
        }

        /* ====== STEP 6: SCREEN CHANGE DETECTION ====== */
        if (snap.screen != last_screen)
        {
            lcd_clear();
            reset_row_cache();
            last_screen = snap.screen;
            need_clear = false;
        }
        else if (need_clear)
        {
            lcd_clear();
            need_clear = false;
        }

        /* ====== STEP 7: DRAW CURRENT SCREEN ====== */
        switch (snap.screen)
        {
        case LCD_SCREEN_MAIN:
            draw_main(&snap.main);
            break;

        case LCD_SCREEN_MENU:
            draw_menu(&snap.menu);
            break;

        case LCD_SCREEN_VALUE_EDIT:
            draw_value_edit(&snap.value_edit);
            break;

        case LCD_SCREEN_MONITORING_DETAIL:
            draw_detail(&snap.monitor_detail);
            break;

        case LCD_SCREEN_DIAGNOSTIC:
            draw_detail(&snap.diagnostic);
            break;

        case LCD_SCREEN_SETTINGS_VIEW:
            draw_detail(&snap.settings_view);
            break;

        case LCD_SCREEN_STARTUP_SEQ:
            draw_startup(&snap.startup);
            break;

        case LCD_SCREEN_STARTUP_STATUS:
        {
            draw_startup_status(&snap);
            /* app_main owns startup transitions. Timer expiry must never imply
             * that ADC, settings, POST, or services have completed. */
            break;
        }

        case LCD_SCREEN_SHUTDOWN_SEQ:
            draw_shutdown(&snap.shutdown);
            break;

        case LCD_SCREEN_FAULT:
            draw_fault(&snap.fault);
            if (snap.fault.transient &&
                _lcd_get_time_ms() - snap.fault.entered_ms >= 5000U)
            {
                xSemaphoreTake(sys_state_mutex, portMAX_DELAY);
                if (sys_lcd.screen == LCD_SCREEN_FAULT && sys_lcd.fault.transient)
                {
                    sys_lcd.fault.transient = false;
                    sys_lcd.screen = LCD_SCREEN_MAIN;
                }
                xSemaphoreGive(sys_state_mutex);
            }
            break;

        case LCD_SCREEN_SYSTEM_EVENT:
            break;

        case LCD_SCREEN_FACTORY_RESET:
            draw_factory_reset(&snap.factory_reset);
            break;

        case LCD_SCREEN_WIFI_SCAN:
            draw_wifi_scan(&snap.wifi_scan);
            break;

        case LCD_SCREEN_WIFI_NETWORK_DETAILS:
            draw_wifi_network_details(&snap.wifi_network_detail);
            if (_lcd_get_time_ms() - snap.wifi_network_detail.entered_ms >= 60000U)
            {
                xSemaphoreTake(sys_state_mutex, portMAX_DELAY);
                sys_lcd.screen = LCD_SCREEN_WIFI_SCAN;
                xSemaphoreGive(sys_state_mutex);
            }
            break;

        case LCD_SCREEN_WIFI_PASSWORD:
            draw_wifi_password(&snap.wifi_password);
            if (_lcd_get_time_ms() - snap.wifi_password.entered_ms >= 60000U)
            {
                xSemaphoreTake(sys_state_mutex, portMAX_DELAY);
                sys_lcd.screen = LCD_SCREEN_MENU;
                xSemaphoreGive(sys_state_mutex);
            }
            break;

        case LCD_SCREEN_WIFI_STATUS:
            draw_wifi_status(&snap.wifi_status);
            break;

        case LCD_SCREEN_WIFI_CONNECTING:
            draw_wifi_connecting(&snap.wifi_connect);
            if (!snap.wifi_connect.connected && !snap.wifi_connect.failed &&
                !snap.wifi_connect.timed_out &&
                _lcd_get_time_ms() - snap.wifi_connect.entered_ms >= 30000U)
            {
                xSemaphoreTake(sys_state_mutex, portMAX_DELAY);
                sys_lcd.wifi_connect.timed_out = true;
                sys_lcd.wifi_connect.entered_ms = _lcd_get_time_ms();
                xSemaphoreGive(sys_state_mutex);
            }
            else if ((snap.wifi_connect.connected || snap.wifi_connect.failed ||
                      snap.wifi_connect.timed_out) &&
                     _lcd_get_time_ms() - snap.wifi_connect.entered_ms >= 5000U)
            {
                xSemaphoreTake(sys_state_mutex, portMAX_DELAY);
                sys_lcd.screen = LCD_SCREEN_MENU;
                xSemaphoreGive(sys_state_mutex);
            }
            break;

        case LCD_SCREEN_WIFI_CLIENTS:
            draw_wifi_clients(&snap.wifi_clients);
            break;

        case LCD_SCREEN_CONFIRMATION:
            draw_confirm(&snap.confirm);
            break;

        case LCD_SCREEN_STANDBY:
        {
            const uint32_t now = _lcd_get_time_ms();
            draw_standby(&snap.standby);

            /* Keep the saver informative without requiring a button: rotate
             * between the existing status and battery pages every 5 seconds. */
            if (standby_page_last_change_ms == 0U)
            {
                standby_page_last_change_ms = now;
            }
            else if (now - standby_page_last_change_ms >= 5000U)
            {
                lcd_standby_next_page();
                standby_page_last_change_ms = now;
            }
            break;
        }

        case LCD_SCREEN_FLASH_MSG:
        {
            static active_flash_t previous_flash = {0};
            active_flash_t flash;
            if (lcd_flash_get(&flash))
            {
                const bool changed =
                    previous_flash.row_count != flash.row_count ||
                    previous_flash.priority != flash.priority ||
                    strcmp(previous_flash.line0, flash.line0) != 0 ||
                    strcmp(previous_flash.line1, flash.line1) != 0 ||
                    strcmp(previous_flash.line2, flash.line2) != 0 ||
                    strcmp(previous_flash.line3, flash.line3) != 0;
                if (changed)
                {
                    previous_flash = flash;
                    ESP_LOGI(TAG, "Flash updated: '%s' / '%s'",
                             flash.line0, flash.line1);
                }

                if (flash.priority == FLASH_PRI_WARNING)
                {
                    if (lcd_geometry_is_20x4())
                    {
                        draw_commit_rows((const char *[]){
                            "SYSTEM WARNING", flash.line0, flash.line1,
                            "CHECK SYSTEM"
                        });
                    }
                    else
                    {
                        draw_commit("SYSTEM WARNING", flash.line1);
                    }
                }
                else if (lcd_geometry_is_20x4() && flash.row_count >= 4U)
                {
                    draw_commit_rows((const char *[]){
                        flash.line0, flash.line1, flash.line2, flash.line3
                    });
                }
                else
                {
                    draw_commit(flash.line0, flash.line1);
                }
            }
            break;
        }

        case LCD_SCREEN_LOADING:
        {
            draw_loading(&snap.loading);
            uint32_t elapsed = _lcd_get_time_ms() - snap.loading.start_ms;
            if (elapsed >= snap.loading.duration_ms)
            {
                if (!snap.loading.live_progress)
                {
                    xSemaphoreTake(sys_state_mutex, portMAX_DELAY);

                    if (sys_lcd.screen == LCD_SCREEN_LOADING &&
                        sys_lcd.loading.start_ms == snap.loading.start_ms)
                    {
                        sys_lcd.loading.active = false;
                        sys_lcd.screen = sys_lcd.loading.next_screen;
                    }
                    xSemaphoreGive(sys_state_mutex);
                }
            }
            break;
        }

        case LCD_SCREEN_OTA:
            draw_ota(&snap.ota);
            break;

        case LCD_SCREEN_SECURITY:
            draw_security(&snap.security);
            break;

        default:
            ESP_LOGW(TAG, "Unknown screen: %d", snap.screen);
            break;
        }

#ifdef LCD_DEBUG_TIMING
        uint32_t draw_end_ms = _lcd_get_time_ms();
        uint32_t draw_time = draw_end_ms - draw_start_ms;
        if (draw_time > 50)
            ESP_LOGW(TAG, "Slow draw: %lu ms for screen %d",
                     draw_time, snap.screen);
#endif

        /* ====== STEP 8: YIELD ======
         * Sleep for the normal refresh interval, but wake immediately when a
         * writer or flash queue publishes a state change. */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
    }
}
