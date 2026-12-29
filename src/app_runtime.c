#include "storage/nvs_manager.h"
#include <stdio.h>
#include "app/app_runtime.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <esp_system.h>
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include <nvs_flash.h>
#include <nvs.h>
#include "driver/ledc.h"
#include <driver/gpio.h>
#include "driver/i2c.h"
#include <stdint.h>
#include <stdatomic.h>
#include <string.h>
#include <esp_log.h>
#include <math.h>
#include "system/task_watchdog.h"
#include "system/core_affinity.h"
// System state
#include "system/system_state.h"
#include "telemetry/telemetry_health.h"
#include "diagnostics/system_diagnostics.h"
#include "events/fault_log.h"

#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_continuous.h>
#include <esp_adc/adc_cali_scheme.h>
#include "esp_sleep.h"
#include "driver/rtc_io.h"
#include "esp_private/system_internal.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/soc_caps.h"
#include "soc/soc.h"
#include "esp_event.h"
#include <driver/i2c.h>
#include "lcd/lcd.h"
#include "lcd/lcd_writer.h"
#include "esp_wifi.h"
#include "esp_wifi_types.h"
#include "freertos/event_groups.h"
#include "security/security.h"
#include "security/factory_reset.h"

#include "sdkconfig.h"
#include "rom/ets_sys.h"
#include "system/utils.h" // Added MIN & MAX
#include <stdbool.h>
#include "app/button_controller.h"
#include "hardware/hardware_config.h"
#include "post/post_fan.h"
#include "post/fan_tach.h"

// Battery Management
#include "battery/battery_estimator.h"
#include "battery/battery_filter.h"
#include "battery/battery_health.h"
#include "battery/battery_rest.h"
#include "battery/battery_soc.h"
#include "battery/coulomb_counter.h"
#include "battery/battery_storage.h"

/* ── NEW: lcd_state / lcd_writer headers ──────────────────────────────── */
#include "lcd/lcd_state.h"
#include "lcd/lcd_writer.h"

// WIFI Credentials
#include "esp_wifi.h"
#include "lcd/lcd_watchdog.h"
#include "lcd/lcd_flash_queue.h"
#include "lcd/lcd_event_receiver.h"

// SECURITY
#include "security/change_pin_flow.h"
#include "security/protection.h"
// Events
#include "events/event_dispatcher.h"
#include "events/system_events.h"
#include "events/fault_log.h"
#include "events/protection_handler.h"

// Utility
#include "utility/led.h"
#include "utility/buzzer.h"
#include "post/post_manager.h"
#include "utility/quiet_hours.h"
#include "wifi/wifi_security.h"
#include "wifi/wifi_controller.h"
#include "wifi/wifi_monitor.h"
#include "wifi/wifi_scan.h"
#include "wifi/wifi_storage.h"
#include "ota/ota_service.h"
#include "system/firmware_version.h"
#include "app/app_buttons.h"
#include "app/app_menu.h"
#include "app/app_services.h"
#include "server/websocket/websocket_server.h"
#include "cloud/cloud_reporting.h"
#include "system/inverter_errors.h"
#include "adc/adc_manager.h"

/* ── All original #defines─────────────────────────────── */
#define WEATHER_API_KEY "YOUR_OPEN_WEATHER_API_KEY"
#define CITY_NAME "Lagos"
#define WEATHER_CHECK_INTERNAL_MS 60000
#define FIRMWARE_VERSION INVERTER_FIRMWARE_VERSION
/*
 * Let lcd_init() discover the actual HW-61 PCF8574T address. The A0/A1/A2
 * solder links determine which address in 0x20-0x27 is active.
 */
#define LCD_ADDR 0x27U
#define SCROLL_DELAY_MS 300
#define ANIM_DELAY_MS 80
#define SDA_PIN GPIO_I2C_SDA
#define SCL_PIN GPIO_I2C_SCL
#define CONFIG_USE_BUTTONS 1
#define TELEMETRY_STALE_TIMEOUT_MS 1000U
#define CONFIG_USE_LCD 1
#define CONFIG_USE_DEEP_SLEEP 0
#define CONFIG_USE_DISPLAY_TIMEOUT_TASK 1
#define VOLTAGE_DIVIDER_RATIO ((R1_DIVIDER + R2_DIVIDER) / (float)R2_DIVIDER)
#define ADC_ERROR_CODE 0xFD
#define WATCHDOG_ERROR_CODE 0xFE
#define STACK_OVERFLOW_ERROR_CODE 0xFC
#define PERSISTENT_ERROR_CODE 0xFF
#define FAN_DISCONNECTED_THRESHOLD 50
#define FAN_DISCONNECT_RETRIES 3
#define FAN_CHECK_INTERVAL_MS 10000
#define DC_VOLTAGE_MIN 10.0f
#define DC_VOLTAGE_MAX 60.0f
#define AC_VOLTAGE_MIN 200.0f
#define AC_VOLTAGE_MAX 250.0f
#define GRID_VOLTAGE_MIN 200.0f
#define GRID_VOLTAGE_MAX 250.0f
#define GRID_FREQ_MIN 49.5f
#define GRID_FREQ_MAX 50.5f
#define DC_CURRENT_MAX 100.0f
#define AC_CURRENT_MAX 50.0f
#define HEATSINK_TEMP_MAX 85.0f
#define TRANSFORMER_TEMP_MAX 100.0f
#define AMBIENT_TEMP_MAX 50.0f
#define AMBIENT_TEMP_MIN -10.0f
#define FAN_START_TEMP 60.0f
#define DC_INJECTION_MAX 0.5f
#define INSULATION_RESISTANCE_MIN 1.0f
#define DC_BUS_IMBALANCE_MAX 5.0f
#define POWER_FACTOR_MIN 0.7f
#define BATTERY_SOC_MIN 20.0f
#define BATTERY_HEALTH_MIN 70.0f
#define MIN_OFF_TIME_MS 5000
#define FAULT_OVERCURRENT (1 << 0)
#define FAULT_SHORT_CIRCUIT (1 << 1)
#define FAULT_GROUND_FAULT (1 << 2)
#define FAULT_ARC_DETECTED (1 << 3)
#define FAULT_GATE_DRIVER (1 << 4)
#define FAULT_SENSOR_COMM (1 << 5)
#define FAULT_CAN_COMM (1 << 6)
#define FAULT_REVERSE_POLARITY (1 << 7)
#define FAULT_WATCHDOG (1 << 8)
#define SYS_STATE_MUTEX_TIMEOUT_MS 100
#define SLEEP_TIMEOUT 1800
#define UI_MENU_TIMEOUT_MS (5U * 60U * 1000U)
#define UI_STANDBY_TIMEOUT_MS (10U * 60U * 1000U)
#define LCD_PWM_FREQ 5000
#define LCD_PWM_RES LEDC_TIMER_8_BIT
#define LCD_BACKLIGHT_LEDC_TIMER LEDC_TIMER_1
#define LCD_BACKLIGHT_LEDC_CHANNEL LEDC_CHANNEL_3
#define ALERT_TONE_FREQ 500
#define ALERT_TONE_VOLUME 200
#define WAKEUP_BUTTON_1 GPIO_BTN_ENTER
#define WAKEUP_BUTTON_2 GPIO_BTN_BACK

// Tags
#define tag "LCD"
#define NVS_LOAD_TAG "NVS_LOAD"

#define BUTTON_NONE -1
#define BATTERY_MENU_COUNT 3
#define BATTERY_PROFILE_VERSION 1
#define BATTERY_TYPE_KEY "bat_type"
_Static_assert(sizeof(BATTERY_TYPE_KEY) <= 16U,
               "Battery type NVS key exceeds ESP-IDF's 15-character limit");
#define BATTERY_CAPACITY_KEY "bat_capacity"
#define BATTERY_CAPACITY_DEFAULT_AH 200U
#define BATTERY_CAPACITY_MIN_AH 1U
#define BATTERY_CAPACITY_MAX_AH 10000U
#define NVS_VOLTAGE_KEY_PREFIX "voltage_"
#define BATTERY_VOLTAGE_SYSTEM_KEY "inv_bat_volt"
#define BATTERY_CAPACITY_AH "bat_capacity_ah"
#define DEFAULT_BATTERY_PROFILE BATTERY_LITHIUM_ION
#define FREQUENCY_SETTING_KEY "frequency"
#define R1_DIVIDER 15000.0f
#define R2_DIVIDER 4700.0f
#define SHUNT_RESISTOR 0.005f
#define CURRENT_GAIN 50.0f
#define TEMP_BETA 3950.0f
#define NTC_25C 10000.0f
#define ADC_REF_VOLTAGE 3.3f
#define PWM_FREQ 5000
#define PWM_RESOLUTION LEDC_TIMER_13_BIT
#define ADC_CALIBRATION_SAMPLES 64
#define DEFAULT_SCROLL_SPEED 3
#define MAX_TEMPERATURE 85.0f
#define MAX_CURRENT 25.0f
#define LOW_BATTERY_VOLTAGE_THRESHOLD 10.5f
#define HIGH_BATTERY_VOLTAGE 14.8f
#define UNDER_VOLTAGE_THRESHOLD 160.0f
#define OVER_VOLTAGE_THRESHOLD 260.0f
#define BATTERY_VOLTAGE_THRESHOLD 12.0f
#define INVERTER_OUTPUT_VOLTAGE_THRESHOLD 220.0f
#define ERROR_ADC_FAILURE 0xFD
#define ERROR_WATCHDOG_TIMEOUT 0xFE
#define ERROR_STACK_OVERFLOW 0xFC
#define ERROR_PERSISTENT_FAULT 0xFF
#define LOW_BATTERY_ERROR 0x01
#define OVER_UNDER_VOLTAGE_ERROR 0x02
#define INVERTER_VOLTAGE_ERROR 0x03
#define FAN_DISCONNECTED_ERROR 0x04
#define OVER_TEMPERATURE_ERROR 0x06
#define OVERLOAD_ERROR 0x07
#define CONSECUTIVE_ERROR_CODE 0x08
#define RTC_MAGIC_FLAG 0xA5A5A5A5
#define BUTTON_MAX 5
#define DEBOUNCE_THRESHOLD_MS 50
#define LONG_PRESS_MS 1000
#define HOLD_PRESS_MS 500
#define VERY_LONG_PRESS_MS 2000
#define DOUBLE_CLICK_MS 400
#define REPEAT_INITIAL_DELAY_MS 500
#define REPEAT_INTERVAL_MS 100
#define ISR_QUEUE_SIZE 10
#define TASK_POLL_INTERVAL_MS 10
#define RESET_TIMEOUT_MS 10000
#define LONG_PRESS_THRESHOLD_MS 2000
#define VERY_LONG_PRESS_THRESHOLD_MS 5000
#define SEQUENCE_TIMEOUT_MS 3000
#define MENU_TIMEOUT_MS UI_MENU_TIMEOUT_MS // 10 seconds -- return to home after inactivity outside the home UI
#define FACTORY_RESET_HOLD_MS 10000
#define FAST_INCREMENT_THRESHOLD_MS 500
#define REPEAT_ACCELERATION_MS 100
#define VALUE_CONFIRM_TIMEOUT_MS 5000
#define MAX_REPEAT_MULTIPLIER 10
#define PRECISION_MODE_DIVISOR 10
#define CLICK_TIMEOUT_MS 400
#define MENU_INDICATOR_MIN_ITEMS 3
#define MENU_INDICATOR_MAX_LEN 6
#define MENU_ARROW '>'
#define MENU_INDENT ' '
#define CHAR_SELECTED 0x3E
#define DISPLAY_BUFFER_SIZE 17
#define SCREEN_DISPLAY_DURATION_MS 5000
#define SCREEN_SWITCH_INTERVAL_MS 1000
#define ERROR_DISPLAY_INTERVAL_MS 1000
#define STARTUP_DELAY_MS 2000
#define INVERTER_STARTUP_STEP_DELAY_MS 300U
#define NUM_DISPLAY_SCREENS 3
#define LCD_SCROLL_DELAY_MS 300
#define LCD_BLINK_INTERVAL_MS 500
#define LCD_REFRESH_RATE_MS 500
#define LCD_ROTATION_INTERVAL_MS 5000
#define VOLTAGE_DELTA_THRESH 0.09f
#define LOAD_DELTA_THRESH 1
#define LINE1_CYCLE_MS 3000
#define INVERTER_RATED_WATTS 2400
#define BATT_CELLS 5
#define BATT_V_MIN 44.0f
#define BATT_V_MAX 54.4f
#define STARTUP_ANIMATION_DURATION_MS 2000
#define VOLTAGE_SMOOTHING_FACTOR 0.2f
#define LOAD_SMOOTHING_FACTOR 0.3f
#define MAX_MENU_HISTORY 10
#define R1 10000.0
#define R2 2000.0
#define ADC_CHANNEL ADC1_CHANNEL_0
#define ADC_WIDTH ADC_WIDTH_BIT_12
#define ADC_ATTEN ADC_ATTEN_DB_11
#define ADC_CHANNEL_USE 2
#define MAIN_MENU_ITEM_COUNT 3
#define VOLTAGE_TYPE_COUNT 3
#define MAX_PROFILES 3
#define MIN_FREQUENCY 50
#define MAX_FREQUENCY 200
#define FREQUENCY_STEP 1
#define MAX_AP_NUM 10
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1
#define MAX_RETRY 5
#define LOG_TAG "LOG_MANAGER"
#define NVS_TAG "NVS"
#define MAX_ERROR_LOG_ENTRIES 10

// Queue for button events
QueueHandle_t button_event_queue;
QueueHandle_t protection_event_queue;
QueueHandle_t g_event_subscriber_queue[EVENT_SUB_COUNT];

/* ── Global handles (unchanged) ───────────────────────────────────────── */

lcd_render_state_t sys_lcd;
EventGroupHandle_t sys_event_group;
SemaphoreHandle_t sys_state_mutex;
TaskHandle_t lcd_task_handle = NULL;
static atomic_bool s_settings_persistence_pending;
/* Serialises concurrent calls to save_settings().
 * button_task and settings_persistence_task can both call save_settings()
 * at the same time.  Without serialisation the second caller hits the
 * 2-second lock_storage() timeout → storage_nvs_open() returns
 * ESP_ERR_TIMEOUT → save_settings() returns false → "Save Failed". */
/* Save-serialisation mutex.  Initialised as a static semaphore so it is
 * available before any task calls save_settings(), eliminating the
 * lazy-creation race between button_task and settings_persistence_task
 * that previously allowed both tasks to enter save_settings_locked()
 * concurrently and hit a 3-second NVS lock timeout. */
static StaticSemaphore_t s_save_mutex_storage;
static SemaphoreHandle_t s_save_mutex;
static atomic_bool s_settings_persistence_active;

#define SETTINGS_PERSISTENCE_TASK_STACK_SIZE 4096U
#define SETTINGS_PERSISTENCE_TASK_PRIORITY 3U
active_flash_t s_active_flash = {0};
bool g_system_initialized = false;
battery_estimator_t bat_estimate;
battery_system_t battery;

const uint64_t wakeup_pin_mask =
    (1ULL << WAKEUP_BUTTON_1) | (1ULL << WAKEUP_BUTTON_2);

static bool nvs_initialized = false;

// battery submenu started here
typedef enum
{
    BATTERY_CUTOFF_MENU_MAIN,
    BATTERY_CUTOFF_MENU_SELECT_TYPE,
    BATTERY_CUTOFF_MENU_SELECT_VOLTAGE,
    BATTERY_CUTOFF_MENU_EDIT_CUTOFF
} battery_cutoff_menu_state_t;

// Base profiles array (12V reference)
static const battery_profile_t battery_profiles[BATTERY_TYPE_COUNT] = {
    [BATTERY_LEAD_ACID] = {
        .name_prefix = "L-Acid",
        .chemistry = BATTERY_CHEMISTRY_LEAD_ACID,
        .depth_of_discharge_max = 0.50f,
        .bulk_charge_voltage_v = 14.4f,
        .float_charge_voltage_v = 13.5f,
        .equalization_voltage_v = 15.5f,
        .full_charge_voltage_v = 12.7f,
        .nominal_voltage_actual_v = 12.0f,
        .low_voltage_warning_v = 11.8f,
        .low_voltage_alarm_v = 11.5f,
        .cutoff_voltage_v = 10.5f,
        .cutoff_voltage_min_v = 10.0f,
        .high_battery_voltage_v = 15.5f,
        .recharge_voltage_v = 11.5f,
        .overvoltage_protection_v = 15.5f,
        .undervoltage_protection_v = 10.0f,
        .max_charge_current_per_100ah = 20.0f,
        .max_discharge_current_per_100ah = 100.0f,
        .recommended_charge_current_per_100ah = 10.0f,
        .trickle_charge_current_per_100ah = 1.0f,
        .temp_coefficient = -0.03f,
        .operating_temp_min = -20.0f,
        .operating_temp_max = 50.0f,
        .charge_temp_min = -10.0f,
        .charge_temp_max = 50.0f,
        .discharge_temp_min = -20.0f,
        .discharge_temp_max = 50.0f,
        .bulk_charge_timeout_min = 480,
        .absorption_time_min = 180,
        .float_time_min = 1440,
        .equalization_time_min = 120,
        .equalization_interval_days = 30,
        .soc_full_threshold = 98.0f,
        .soc_empty_threshold = 5.0f,
        .soc_low_warning = 20.0f,
        .internal_resistance_mohm_12v = 5.0f,
        .cycle_life_rated = 500,
        .cycle_life_dod = 0.50f,
        .self_discharge_rate = 5.0f,
        .charge_termination_current_per_100ah = 1.0f,
        .charge_termination_voltage_v = 14.4f,
        .charge_termination_timeout = 480.0f,
        .requires_balancing = false,
        .balance_start_voltage_v = 0.0f,
        .balance_voltage_delta_max = 0.0f,
        .has_bms = false,
        .requires_external_bms = false,
        .supports_temperature_comp = true,
        .charge_efficiency = 0.85f,
        .discharge_efficiency = 0.90f,
        .requires_equalization = true,
        .is_sealed = false,
        .maintenance_interval_days = 30},

    [BATTERY_AGM] = {.name_prefix = "AGM", .chemistry = BATTERY_CHEMISTRY_AGM, .depth_of_discharge_max = 0.70f, .bulk_charge_voltage_v = 14.4f, .float_charge_voltage_v = 13.6f, .equalization_voltage_v = 14.8f, .full_charge_voltage_v = 12.8f, .nominal_voltage_actual_v = 12.0f, .low_voltage_warning_v = 11.8f, .low_voltage_alarm_v = 11.3f, .cutoff_voltage_v = 10.8f, .cutoff_voltage_min_v = 10.5f, .recharge_voltage_v = 11.5f, .high_battery_voltage_v = 15.0f, .overvoltage_protection_v = 15.0f, .undervoltage_protection_v = 10.5f, .max_charge_current_per_100ah = 30.0f, .max_discharge_current_per_100ah = 100.0f, .recommended_charge_current_per_100ah = 15.0f, .trickle_charge_current_per_100ah = 1.5f, .temp_coefficient = -0.025f, .operating_temp_min = -20.0f, .operating_temp_max = 50.0f, .charge_temp_min = -10.0f, .charge_temp_max = 50.0f, .discharge_temp_min = -20.0f, .discharge_temp_max = 50.0f, .bulk_charge_timeout_min = 360, .absorption_time_min = 120, .float_time_min = 1440, .equalization_time_min = 60, .equalization_interval_days = 90, .soc_full_threshold = 98.0f, .soc_empty_threshold = 5.0f, .soc_low_warning = 20.0f, .internal_resistance_mohm_12v = 4.0f, .cycle_life_rated = 800, .cycle_life_dod = 0.50f, .self_discharge_rate = 3.0f, .charge_termination_current_per_100ah = 1.5f, .charge_termination_voltage_v = 14.4f, .charge_termination_timeout = 360.0f, .requires_balancing = false, .balance_start_voltage_v = 0.0f, .balance_voltage_delta_max = 0.0f, .has_bms = false, .requires_external_bms = false, .supports_temperature_comp = true, .charge_efficiency = 0.90f, .discharge_efficiency = 0.95f, .requires_equalization = true, .is_sealed = true, .maintenance_interval_days = 90},

    [BATTERY_GEL] = {.name_prefix = "GEL", .chemistry = BATTERY_CHEMISTRY_GEL, .depth_of_discharge_max = 0.80f, .bulk_charge_voltage_v = 14.1f, .float_charge_voltage_v = 13.5f, .equalization_voltage_v = 14.4f, .full_charge_voltage_v = 12.8f, .nominal_voltage_actual_v = 12.0f, .low_voltage_warning_v = 11.9f, .low_voltage_alarm_v = 11.5f, .cutoff_voltage_v = 11.0f, .cutoff_voltage_min_v = 10.5f, .recharge_voltage_v = 11.8f, .high_battery_voltage_v = 14.8f, .overvoltage_protection_v = 14.8f, .undervoltage_protection_v = 10.5f, .max_charge_current_per_100ah = 25.0f, .max_discharge_current_per_100ah = 80.0f, .recommended_charge_current_per_100ah = 12.0f, .trickle_charge_current_per_100ah = 1.2f, .temp_coefficient = -0.028f, .operating_temp_min = -20.0f, .operating_temp_max = 55.0f, .charge_temp_min = -10.0f, .charge_temp_max = 50.0f, .discharge_temp_min = -20.0f, .discharge_temp_max = 55.0f, .bulk_charge_timeout_min = 420, .absorption_time_min = 180, .float_time_min = 1440, .equalization_time_min = 90, .equalization_interval_days = 120, .soc_full_threshold = 98.0f, .soc_empty_threshold = 5.0f, .soc_low_warning = 20.0f, .internal_resistance_mohm_12v = 6.0f, .cycle_life_rated = 1200, .cycle_life_dod = 0.50f, .self_discharge_rate = 2.0f, .charge_termination_current_per_100ah = 1.2f, .charge_termination_voltage_v = 14.1f, .charge_termination_timeout = 420.0f, .requires_balancing = false, .balance_start_voltage_v = 0.0f, .balance_voltage_delta_max = 0.0f, .has_bms = false, .requires_external_bms = false, .supports_temperature_comp = true, .charge_efficiency = 0.88f, .discharge_efficiency = 0.93f, .requires_equalization = true, .is_sealed = true, .maintenance_interval_days = 120},

    [BATTERY_LIFEPO4] = {.name_prefix = "LiFePO4", .chemistry = BATTERY_CHEMISTRY_LIFEPO4, .depth_of_discharge_max = 0.95f, .bulk_charge_voltage_v = 14.6f, .float_charge_voltage_v = 13.6f, .equalization_voltage_v = 0.0f, .full_charge_voltage_v = 14.4f, .nominal_voltage_actual_v = 12.8f, .low_voltage_warning_v = 12.4f, .low_voltage_alarm_v = 12.0f, .cutoff_voltage_v = 11.0f, .cutoff_voltage_min_v = 10.0f, .recharge_voltage_v = 12.4f, .high_battery_voltage_v = 15.0f, .overvoltage_protection_v = 15.0f, .undervoltage_protection_v = 10.0f, .max_charge_current_per_100ah = 50.0f, .max_discharge_current_per_100ah = 100.0f, .recommended_charge_current_per_100ah = 30.0f, .trickle_charge_current_per_100ah = 0.0f, .temp_coefficient = 0.0f, .operating_temp_min = -20.0f, .operating_temp_max = 60.0f, .charge_temp_min = 0.0f, .charge_temp_max = 45.0f, .discharge_temp_min = -20.0f, .discharge_temp_max = 60.0f, .bulk_charge_timeout_min = 240, .absorption_time_min = 60, .float_time_min = 0, .equalization_time_min = 0, .equalization_interval_days = 0, .soc_full_threshold = 98.0f, .soc_empty_threshold = 5.0f, .soc_low_warning = 20.0f, .internal_resistance_mohm_12v = 15.0f, .cycle_life_rated = 3000, .cycle_life_dod = 0.80f, .self_discharge_rate = 3.0f, .charge_termination_current_per_100ah = 2.0f, .charge_termination_voltage_v = 14.4f, .charge_termination_timeout = 240.0f, .requires_balancing = true, .balance_start_voltage_v = 14.0f, .balance_voltage_delta_max = 50.0f, .has_bms = true, .requires_external_bms = false, .supports_temperature_comp = false, .charge_efficiency = 0.95f, .discharge_efficiency = 0.98f, .requires_equalization = false, .is_sealed = true, .maintenance_interval_days = 0},

    [BATTERY_LITHIUM_ION] = {.name_prefix = "Li-Ion", .chemistry = BATTERY_CHEMISTRY_LITHIUM_ION, .depth_of_discharge_max = 0.90f, .bulk_charge_voltage_v = 12.6f, .float_charge_voltage_v = 12.4f, .equalization_voltage_v = 0.0f, .full_charge_voltage_v = 12.6f, .nominal_voltage_actual_v = 11.1f, .low_voltage_warning_v = 10.5f, .low_voltage_alarm_v = 10.0f, .cutoff_voltage_v = 9.0f, .cutoff_voltage_min_v = 8.4f, .recharge_voltage_v = 10.5f, .high_battery_voltage_v = 13.0f, .overvoltage_protection_v = 13.0f, .undervoltage_protection_v = 8.4f, .max_charge_current_per_100ah = 50.0f, .max_discharge_current_per_100ah = 100.0f, .recommended_charge_current_per_100ah = 20.0f, .trickle_charge_current_per_100ah = 0.0f, .temp_coefficient = 0.0f, .operating_temp_min = -10.0f, .operating_temp_max = 50.0f, .charge_temp_min = 0.0f, .charge_temp_max = 45.0f, .discharge_temp_min = -10.0f, .discharge_temp_max = 50.0f, .bulk_charge_timeout_min = 180, .absorption_time_min = 30, .float_time_min = 0, .equalization_time_min = 0, .equalization_interval_days = 0, .soc_full_threshold = 99.0f, .soc_empty_threshold = 5.0f, .soc_low_warning = 20.0f, .internal_resistance_mohm_12v = 25.0f, .cycle_life_rated = 1000, .cycle_life_dod = 0.80f, .self_discharge_rate = 5.0f, .charge_termination_current_per_100ah = 1.0f, .charge_termination_voltage_v = 12.6f, .charge_termination_timeout = 180.0f, .requires_balancing = true, .balance_start_voltage_v = 12.4f, .balance_voltage_delta_max = 30.0f, .has_bms = true, .requires_external_bms = false, .supports_temperature_comp = false, .charge_efficiency = 0.92f, .discharge_efficiency = 0.96f, .requires_equalization = false, .is_sealed = true, .maintenance_interval_days = 0},

    [BATTERY_NIMH] = {.name_prefix = "NiMH", .chemistry = BATTERY_CHEMISTRY_NIMH, .depth_of_discharge_max = 0.90f, .bulk_charge_voltage_v = 16.8f, .float_charge_voltage_v = 14.4f, .equalization_voltage_v = 0.0f, .full_charge_voltage_v = 16.0f, .nominal_voltage_actual_v = 14.4f, .low_voltage_warning_v = 12.0f, .low_voltage_alarm_v = 11.0f, .cutoff_voltage_v = 10.0f, .cutoff_voltage_min_v = 9.0f, .recharge_voltage_v = 12.0f, .high_battery_voltage_v = 17.5f, .overvoltage_protection_v = 17.5f, .undervoltage_protection_v = 9.0f, .max_charge_current_per_100ah = 50.0f, .max_discharge_current_per_100ah = 200.0f, .recommended_charge_current_per_100ah = 10.0f, .trickle_charge_current_per_100ah = 1.0f, .temp_coefficient = -0.01f, .operating_temp_min = -20.0f, .operating_temp_max = 60.0f, .charge_temp_min = 0.0f, .charge_temp_max = 45.0f, .discharge_temp_min = -20.0f, .discharge_temp_max = 60.0f, .bulk_charge_timeout_min = 600, .absorption_time_min = 60, .float_time_min = 60, .equalization_time_min = 0, .equalization_interval_days = 0, .soc_full_threshold = 95.0f, .soc_empty_threshold = 10.0f, .soc_low_warning = 25.0f, .internal_resistance_mohm_12v = 100.0f, .cycle_life_rated = 500, .cycle_life_dod = 0.80f, .self_discharge_rate = 30.0f, .charge_termination_current_per_100ah = 0.5f, .charge_termination_voltage_v = 16.8f, .charge_termination_timeout = 600.0f, .requires_balancing = false, .balance_start_voltage_v = 0.0f, .balance_voltage_delta_max = 0.0f, .has_bms = false, .requires_external_bms = false, .supports_temperature_comp = true, .charge_efficiency = 0.70f, .discharge_efficiency = 0.85f, .requires_equalization = false, .is_sealed = true, .maintenance_interval_days = 0}};

/**
 * @brief Generate a battery profile for a specific voltage system and capacity
 *
 * @param battery_type Type of battery chemistry
 * @param voltage_system System voltage (12V, 24V, 48V)
 * @param capacity_ah Battery capacity in ampere-hours
 * @param profile_out Pointer to output battery profile structure
 * @return true if profile generated successfully, false otherwise
 */
bool battery_generate_profile(battery_type_t battery_type,
                              voltage_system_t voltage_system,
                              uint16_t capacity_ah,
                              battery_profile_t *profile_out)
{
    if (battery_type >= BATTERY_TYPE_COUNT || profile_out == NULL ||
        capacity_ah < BATTERY_CAPACITY_MIN_AH ||
        capacity_ah > BATTERY_CAPACITY_MAX_AH ||
        (voltage_system != VOLTAGE_SYSTEM_12V &&
         voltage_system != VOLTAGE_SYSTEM_24V &&
         voltage_system != VOLTAGE_SYSTEM_48V))
    {
        return false;
    }

    const battery_profile_t *base = &battery_profiles[battery_type];
    float voltage_multiplier = (float)voltage_system / 12.0f;
    float capacity_multiplier = (float)capacity_ah / 100.0f;
    int name_prefix_len = snprintf(profile_out->name_prefix,
                                   sizeof(profile_out->name_prefix),
                                   "%.*s %uV",
                                   3,
                                   base->name_prefix,
                                   (unsigned)voltage_system);
    (void)name_prefix_len;
    // Copy basic info
    profile_out->chemistry = base->chemistry;
    profile_out->nominal_voltage = voltage_system;
    /* The static chemistry templates do not carry runtime selection IDs.
     * Persist/restore the requested profile ID from the function argument;
     * copying base->profile_id silently reset every restored chemistry to 0. */
    profile_out->profile_id = battery_type;

    // Capacity
    profile_out->capacity_ah = capacity_ah;
    profile_out->usable_capacity_ah = (uint16_t)(capacity_ah * base->depth_of_discharge_max);
    profile_out->depth_of_discharge_max = base->depth_of_discharge_max;
    profile_out->high_battery_voltage_v = base->high_battery_voltage_v * voltage_multiplier;

    // Scale voltages by voltage multiplier
    profile_out->bulk_charge_voltage_v = base->bulk_charge_voltage_v * voltage_multiplier;
    profile_out->float_charge_voltage_v = base->float_charge_voltage_v * voltage_multiplier;
    profile_out->equalization_voltage_v = base->equalization_voltage_v * voltage_multiplier;
    profile_out->full_charge_voltage_v = base->full_charge_voltage_v * voltage_multiplier;
    profile_out->nominal_voltage_actual_v = base->nominal_voltage_actual_v * voltage_multiplier;
    profile_out->low_voltage_warning_v = base->low_voltage_warning_v * voltage_multiplier;
    profile_out->low_voltage_alarm_v = base->low_voltage_alarm_v * voltage_multiplier;
    profile_out->cutoff_voltage_v = base->cutoff_voltage_v * voltage_multiplier;
    profile_out->cutoff_voltage_min_v = base->cutoff_voltage_min_v * voltage_multiplier;
    profile_out->recharge_voltage_v = base->recharge_voltage_v * voltage_multiplier;
    profile_out->overvoltage_protection_v = base->overvoltage_protection_v * voltage_multiplier;
    profile_out->undervoltage_protection_v = base->undervoltage_protection_v * voltage_multiplier;
    profile_out->charge_termination_voltage_v = base->charge_termination_voltage_v * voltage_multiplier;
    profile_out->balance_start_voltage_v = base->balance_start_voltage_v * voltage_multiplier;

    // Scale currents by capacity
    profile_out->max_charge_current_per_100ah = base->max_charge_current_per_100ah * capacity_multiplier;
    profile_out->max_discharge_current_per_100ah = base->max_discharge_current_per_100ah * capacity_multiplier;
    profile_out->recommended_charge_current_per_100ah = base->recommended_charge_current_per_100ah * capacity_multiplier;
    profile_out->trickle_charge_current_per_100ah = base->trickle_charge_current_per_100ah * capacity_multiplier;
    profile_out->charge_termination_current_per_100ah = base->charge_termination_current_per_100ah * capacity_multiplier;
    // Temperature parameters (no scaling needed)
    profile_out->temp_coefficient = base->temp_coefficient;
    profile_out->operating_temp_min = base->operating_temp_min;
    profile_out->operating_temp_max = base->operating_temp_max;
    profile_out->charge_temp_min = base->charge_temp_min;
    profile_out->charge_temp_max = base->charge_temp_max;
    profile_out->discharge_temp_min = base->discharge_temp_min;
    profile_out->discharge_temp_max = base->discharge_temp_max;

    // Timing parameters (no scaling needed)
    profile_out->bulk_charge_timeout_min = base->bulk_charge_timeout_min;
    profile_out->absorption_time_min = base->absorption_time_min;
    profile_out->float_time_min = base->float_time_min;
    profile_out->equalization_time_min = base->equalization_time_min;
    profile_out->equalization_interval_days = base->equalization_interval_days;

    // SOC parameters (no scaling needed)
    profile_out->soc_full_threshold = base->soc_full_threshold;
    profile_out->soc_empty_threshold = base->soc_empty_threshold;
    profile_out->soc_low_warning = base->soc_low_warning;

    // Internal resistance scales with voltage, inversely with capacity
    profile_out->internal_resistance_mohm_12v = (base->internal_resistance_mohm_12v * voltage_multiplier) / capacity_multiplier;

    // Cycle life (no scaling needed)
    profile_out->cycle_life_rated = base->cycle_life_rated;
    profile_out->cycle_life_dod = base->cycle_life_dod;

    // Self-discharge (no scaling needed)
    profile_out->self_discharge_rate = base->self_discharge_rate;

    // Charge termination
    profile_out->charge_termination_timeout = base->charge_termination_timeout;

    // Balancing
    profile_out->requires_balancing = base->requires_balancing;
    profile_out->balance_voltage_delta_max = base->balance_voltage_delta_max;

    // Safety features (no scaling needed)
    profile_out->has_bms = base->has_bms;
    profile_out->requires_external_bms = base->requires_external_bms;
    profile_out->supports_temperature_comp = base->supports_temperature_comp;

    // Efficiency (no scaling needed)
    profile_out->charge_efficiency = base->charge_efficiency;
    profile_out->discharge_efficiency = base->discharge_efficiency;

    // Maintenance (no scaling needed)
    profile_out->requires_equalization = base->requires_equalization;
    profile_out->is_sealed = base->is_sealed;
    profile_out->maintenance_interval_days = base->maintenance_interval_days;

    return true;
}

/**
 * @brief Print battery profile details
 */
void battery_print_profile(const battery_profile_t *profile)
{
    printf("\n========================================\n");
    printf("BATTERY PROFILE: %s\n", profile->name_prefix);
    printf("========================================\n");

    printf("\n--- IDENTIFICATION ---\n");
    printf("Chemistry: %d\n", profile->chemistry);
    printf("Nominal Voltage: %.2fV\n", profile->nominal_voltage_actual_v);
    printf("Capacity: %fAh (Usable: %dAh)\n", profile->capacity_ah, profile->usable_capacity_ah);
    printf("Max DoD: %.1f%%\n", profile->depth_of_discharge_max * 100.0f);

    printf("\n--- CHARGING VOLTAGES ---\n");
    printf("Bulk Charge: %.2fV\n", profile->bulk_charge_voltage_v);
    printf("Float Charge: %.2fV\n", profile->float_charge_voltage_v);
    printf("Equalization: %.2fV\n", profile->equalization_voltage_v);
    printf("Full Charge: %.2fV\n", profile->full_charge_voltage_v);

    printf("\n--- OPERATING VOLTAGES ---\n");
    printf("Nominal (Actual): %.2fV\n", profile->nominal_voltage_actual_v);
    printf("Low Warning: %.2fV\n", profile->low_voltage_warning_v);
    printf("Low Alarm: %.2fV\n", profile->low_voltage_alarm_v);
    printf("Cutoff: %.2fV\n", profile->cutoff_voltage_v);
    printf("Cutoff Min: %.2fV\n", profile->cutoff_voltage_min_v);
    printf("Recharge: %.2fV\n", profile->recharge_voltage_v);

    printf("\n--- PROTECTION VOLTAGES ---\n");
    printf("Overvoltage: %.2fV\n", profile->overvoltage_protection_v);
    printf("Undervoltage: %.2fV\n", profile->undervoltage_protection_v);

    printf("\n--- CURRENT LIMITS ---\n");
    printf("Max Charge: %.2fA\n", profile->max_charge_current_per_100ah);
    printf("Max Discharge: %.2fA\n", profile->max_discharge_current_per_100ah);
    printf("Recommended Charge: %.2fA\n", profile->recommended_charge_current_per_100ah);
    printf("Trickle Charge: %.2fA\n", profile->trickle_charge_current_per_100ah);

    printf("\n--- TEMPERATURE LIMITS ---\n");
    printf("Operating: %.1f°C to %.1f°C\n",
           profile->operating_temp_min, profile->operating_temp_max);
    printf("Charging: %.1f°C to %.1f°C\n",
           profile->charge_temp_min, profile->charge_temp_max);
    printf("Discharging: %.1f°C to %.1f°C\n",
           profile->discharge_temp_min, profile->discharge_temp_max);
    printf("Temp Coefficient: %.3fV/°C/cell\n", profile->temp_coefficient);

    printf("\n--- CHARGING TIMING ---\n");
    printf("Bulk Timeout: %d min\n", profile->bulk_charge_timeout_min);
    printf("Absorption: %d min\n", profile->absorption_time_min);
    printf("Float: %d min\n", profile->float_time_min);
    printf("Equalization: %d min (every %d days)\n",
           profile->equalization_time_min, profile->equalization_interval_days);

    printf("\n--- STATE OF CHARGE ---\n");
    printf("Full Threshold: %.1f%%\n", profile->soc_full_threshold);
    printf("Empty Threshold: %.1f%%\n", profile->soc_empty_threshold);
    printf("Low Warning: %.1f%%\n", profile->soc_low_warning);

    printf("\n--- BATTERY CHARACTERISTICS ---\n");
    printf("Internal Resistance: %.2f mΩ\n", profile->internal_resistance_mohm_12v);
    printf("Cycle Life: %d cycles @ %.0f%% DoD\n",
           profile->cycle_life_rated, profile->cycle_life_dod * 100.0f);
    printf("Self-discharge: %.1f%%/month\n", profile->self_discharge_rate);
    printf("Charge Efficiency: %.1f%%\n", profile->charge_efficiency * 100.0f);
    printf("Discharge Efficiency: %.1f%%\n", profile->discharge_efficiency * 100.0f);

    printf("\n--- SAFETY FEATURES ---\n");
    printf("Has BMS: %s\n", profile->has_bms ? "Yes" : "No");
    printf("Requires External BMS: %s\n", profile->requires_external_bms ? "Yes" : "No");
    printf("Temperature Compensation: %s\n", profile->supports_temperature_comp ? "Yes" : "No");
    printf("Requires Balancing: %s\n", profile->requires_balancing ? "Yes" : "No");
    if (profile->requires_balancing)
    {
        printf("  Balance Start Voltage: %.2fV\n", profile->balance_start_voltage_v);
        printf("  Max Cell Delta: %.1f mV\n", profile->balance_voltage_delta_max);
    }

    printf("\n--- MAINTENANCE ---\n");
    printf("Requires Equalization: %s\n", profile->requires_equalization ? "Yes" : "No");
    printf("Sealed Battery: %s\n", profile->is_sealed ? "Yes" : "No");
    printf("Maintenance Interval: %d days\n", profile->maintenance_interval_days);

    printf("========================================\n\n");
}

/**
 * @brief Save battery configuration to NVS
 */
bool battery_save_configuration(battery_type_t battery_type,
                                voltage_system_t voltage_system,
                                uint16_t capacity_ah)
{
    nvs_handle_t nvs_handle;
    esp_err_t err;

    // Open NVS in read-write mode
    if (battery_type >= BATTERY_TYPE_COUNT ||
        (voltage_system != VOLTAGE_SYSTEM_12V &&
         voltage_system != VOLTAGE_SYSTEM_24V &&
         voltage_system != VOLTAGE_SYSTEM_48V) ||
        capacity_ah < BATTERY_CAPACITY_MIN_AH ||
        capacity_ah > BATTERY_CAPACITY_MAX_AH)
    {
        ESP_LOGW("BAT_PROFILE", "Refusing invalid battery configuration");
        return false;
    }

    err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK)
    {
        printf("ERROR: Failed to open NVS for writing!\n");
        return false;
    }

    // Save battery type
    err = nvs_set_u8(nvs_handle, BATTERY_TYPE_KEY, (uint8_t)battery_type);
    if (err != ESP_OK)
    {
        ESP_LOGE("BAT_PROFILE", "Failed to save namespace='%s' key='%s': %s (0x%x)",
                 NVS_NS_SYSTEM, BATTERY_TYPE_KEY, esp_err_to_name(err), err);
        storage_nvs_close(nvs_handle);
        return false;
    }

    // Save voltage system
    err = nvs_set_u8(nvs_handle, BATTERY_VOLTAGE_SYSTEM_KEY, (uint8_t)voltage_system);
    if (err != ESP_OK)
    {
        ESP_LOGE("BAT_PROFILE", "Failed to save namespace='%s' key='%s': %s (0x%x)",
                 NVS_NS_SYSTEM, BATTERY_VOLTAGE_SYSTEM_KEY,
                 esp_err_to_name(err), err);
        storage_nvs_close(nvs_handle);
        return false;
    }

    // Save capacity
    err = nvs_set_u16(nvs_handle, BATTERY_CAPACITY_KEY, capacity_ah);
    if (err != ESP_OK)
    {
        ESP_LOGE("BAT_PROFILE", "Failed to save namespace='%s' key='%s': %s (0x%x)",
                 NVS_NS_SYSTEM, BATTERY_CAPACITY_KEY, esp_err_to_name(err), err);
        storage_nvs_close(nvs_handle);
        return false;
    }

    // Commit changes
    err = nvs_commit(nvs_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE("BAT_PROFILE", "Failed to commit namespace='%s': %s (0x%x)",
                 NVS_NS_SYSTEM, esp_err_to_name(err), err);
        storage_nvs_close(nvs_handle);
        return false;
    }

    storage_nvs_close(nvs_handle);

    return true;
}

/**
 * @brief Get battery profile from NVS or generate default
 */
bool battery_load_profile(battery_profile_t *profile_out)
{
    if (profile_out == NULL)
    {
        return false;
    }

    nvs_handle_t nvs_handle;
    uint8_t battery_type =
        profile_out->profile_id >= BATTERY_LEAD_ACID &&
                profile_out->profile_id < BATTERY_TYPE_COUNT
            ? (uint8_t)profile_out->profile_id
            : (uint8_t)BATTERY_AGM;
    uint8_t voltage_system =
        (profile_out->nominal_voltage == VOLTAGE_SYSTEM_12V ||
         profile_out->nominal_voltage == VOLTAGE_SYSTEM_24V ||
         profile_out->nominal_voltage == VOLTAGE_SYSTEM_48V)
            ? (uint8_t)profile_out->nominal_voltage
            : (uint8_t)VOLTAGE_SYSTEM_12V;
    uint16_t capacity_ah =
        profile_out->capacity_ah >= (float)BATTERY_CAPACITY_MIN_AH &&
                profile_out->capacity_ah <= (float)BATTERY_CAPACITY_MAX_AH
            ? (uint16_t)lroundf(profile_out->capacity_ah)
            : (uint16_t)BATTERY_CAPACITY_DEFAULT_AH;

    esp_err_t err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE("BAT_PROFILE", "Unable to open NVS for profile restore: %s",
                 esp_err_to_name(err));
        return false;
    }

    /*
     * These profile fields are also part of the canonical settings table.
     * Older firmware revisions stored some numeric values with different NVS
     * types. Try the legacy i32 representation when a u8/u16 read reports a
     * type mismatch, and keep the already-loaded runtime value if a legacy
     * field is missing or unreadable. A bad capacity key must not discard a
     * valid battery type and silently replace the whole profile at boot.
     */
    esp_err_t field_err = nvs_get_u8(nvs_handle, BATTERY_TYPE_KEY, &battery_type);
    if (field_err == ESP_ERR_NVS_TYPE_MISMATCH)
    {
        int32_t legacy_type = -1;
        const esp_err_t legacy_err = nvs_get_i32(nvs_handle, BATTERY_TYPE_KEY,
                                                 &legacy_type);
        if (legacy_err == ESP_OK && legacy_type >= BATTERY_LEAD_ACID &&
            legacy_type < BATTERY_TYPE_COUNT)
        {
            battery_type = (uint8_t)legacy_type;
            ESP_LOGW("BAT_PROFILE", "Recovered legacy i32 battery type from NVS");
        }
        else
        {
            ESP_LOGW("BAT_PROFILE", "Could not recover legacy battery type: %s",
                     esp_err_to_name(legacy_err));
        }
    }
    else if (field_err != ESP_OK && field_err != ESP_ERR_NVS_NOT_FOUND)
    {
        ESP_LOGW("BAT_PROFILE", "Reading '%s' failed: %s; retaining loaded type=%u",
                 BATTERY_TYPE_KEY, esp_err_to_name(field_err),
                 (unsigned)battery_type);
    }
    else if (field_err == ESP_ERR_NVS_NOT_FOUND)
    {
        /* Firmware versions before the canonical battery_type key used
         * bat_type. Recover that value without erasing unrelated settings;
         * the normal settings transaction will persist it under the current
         * key after legacy recovery. */
        uint8_t legacy_key_type = 0U;
        esp_err_t legacy_key_err = nvs_get_u8(nvs_handle, "bat_type",
                                              &legacy_key_type);
        if (legacy_key_err == ESP_ERR_NVS_TYPE_MISMATCH)
        {
            int32_t legacy_key_i32 = -1;
            legacy_key_err = nvs_get_i32(nvs_handle, "bat_type",
                                         &legacy_key_i32);
            if (legacy_key_err == ESP_OK &&
                legacy_key_i32 >= BATTERY_LEAD_ACID &&
                legacy_key_i32 < BATTERY_TYPE_COUNT)
            {
                legacy_key_type = (uint8_t)legacy_key_i32;
            }
            else
            {
                legacy_key_err = ESP_ERR_INVALID_ARG;
            }
        }
        if (legacy_key_err == ESP_OK &&
            legacy_key_type < BATTERY_TYPE_COUNT)
        {
            battery_type = legacy_key_type;
            ESP_LOGW("BAT_PROFILE",
                     "Recovered legacy battery type key 'bat_type'=%u",
                     (unsigned)battery_type);
        }
        else
        {
            ESP_LOGW("BAT_PROFILE",
                     "NVS key '%s' missing; retaining loaded type=%u",
                     BATTERY_TYPE_KEY, (unsigned)battery_type);
        }
    }

    field_err = nvs_get_u8(nvs_handle, BATTERY_VOLTAGE_SYSTEM_KEY,
                           &voltage_system);
    if (field_err == ESP_ERR_NVS_TYPE_MISMATCH)
    {
        int32_t legacy_voltage = 0;
        const esp_err_t legacy_err = nvs_get_i32(nvs_handle,
                                                 BATTERY_VOLTAGE_SYSTEM_KEY,
                                                 &legacy_voltage);
        if (legacy_err == ESP_OK &&
            (legacy_voltage == VOLTAGE_SYSTEM_12V ||
             legacy_voltage == VOLTAGE_SYSTEM_24V ||
             legacy_voltage == VOLTAGE_SYSTEM_48V))
        {
            voltage_system = (uint8_t)legacy_voltage;
            ESP_LOGW("BAT_PROFILE", "Recovered legacy i32 battery voltage system");
        }
        else
        {
            ESP_LOGW("BAT_PROFILE", "Could not recover legacy voltage system: %s",
                     esp_err_to_name(legacy_err));
        }
    }
    else if (field_err != ESP_OK && field_err != ESP_ERR_NVS_NOT_FOUND)
    {
        ESP_LOGW("BAT_PROFILE", "Reading '%s' failed: %s; retaining voltage=%uV",
                 BATTERY_VOLTAGE_SYSTEM_KEY, esp_err_to_name(field_err),
                 (unsigned)voltage_system);
    }

    field_err = nvs_get_u16(nvs_handle, BATTERY_CAPACITY_KEY, &capacity_ah);
    if (field_err == ESP_ERR_NVS_TYPE_MISMATCH)
    {
        int32_t legacy_capacity = 0;
        const esp_err_t legacy_err = nvs_get_i32(nvs_handle,
                                                 BATTERY_CAPACITY_KEY,
                                                 &legacy_capacity);
        if (legacy_err == ESP_OK && legacy_capacity > 0 &&
            legacy_capacity <= UINT16_MAX)
        {
            capacity_ah = (uint16_t)legacy_capacity;
            ESP_LOGW("BAT_PROFILE", "Recovered legacy i32 battery capacity");
        }
        else
        {
            ESP_LOGW("BAT_PROFILE", "Could not recover legacy capacity: %s",
                     esp_err_to_name(legacy_err));
        }
    }
    else if (field_err != ESP_OK && field_err != ESP_ERR_NVS_NOT_FOUND)
    {
        ESP_LOGW("BAT_PROFILE", "Reading '%s' failed: %s; retaining capacity=%uAh",
                 BATTERY_CAPACITY_KEY, esp_err_to_name(field_err),
                 (unsigned)capacity_ah);
    }

    storage_nvs_close(nvs_handle);

    if (battery_type >= BATTERY_TYPE_COUNT)
    {
        ESP_LOGE("BAT_PROFILE", "Invalid battery type %u in NVS key '%s'",
                 (unsigned)battery_type, BATTERY_TYPE_KEY);
        return false;
    }
    if (voltage_system != VOLTAGE_SYSTEM_12V &&
        voltage_system != VOLTAGE_SYSTEM_24V &&
        voltage_system != VOLTAGE_SYSTEM_48V)
    {
        ESP_LOGE("BAT_PROFILE", "Invalid battery voltage system %u in NVS",
                 (unsigned)voltage_system);
        return false;
    }
    if (capacity_ah < BATTERY_CAPACITY_MIN_AH ||
        capacity_ah > BATTERY_CAPACITY_MAX_AH)
    {
        ESP_LOGW("BAT_PROFILE",
                 "Invalid battery capacity %uAh; using default %uAh",
                 (unsigned)capacity_ah, (unsigned)BATTERY_CAPACITY_DEFAULT_AH);
        capacity_ah = (uint16_t)BATTERY_CAPACITY_DEFAULT_AH;
    }

    const bool loaded = battery_generate_profile((battery_type_t)battery_type,
                                                 (voltage_system_t)voltage_system,
                                                 capacity_ah, profile_out);
    if (loaded)
    {
        ESP_LOGI("BAT_PROFILE",
                 "Restored battery profile: key=%s key_len=%u type=%u voltage=%uV capacity=%uAh",
                 BATTERY_TYPE_KEY, (unsigned)(sizeof(BATTERY_TYPE_KEY) - 1U),
                 (unsigned)battery_type, (unsigned)voltage_system,
                 (unsigned)capacity_ah);
    }
    return loaded;
}

void battery_system_init(battery_profile_t *profile)
{
    if (!profile)
    {
        return;
    }

    /* Never overwrite user configuration during boot. Generate a safe,
     * documented fallback only when no valid profile has been loaded yet. */
    if (profile->capacity_ah <= 0.0f || profile->nominal_voltage == 0)
    {
        if (!battery_generate_profile(DEFAULT_BATTERY_PROFILE,
                                      VOLTAGE_SYSTEM_12V,
                                      200,
                                      profile))
        {
            memset(profile, 0, sizeof(*profile));
        }
    }
    ESP_LOGI("BATTERY", "Battery profile ready: %s", profile->name_prefix);
}

void battery_profile_load_from_nvs(battery_profile_t *profile)
{
    printf("\n=== EXAMPLE 2: Load from NVS ===\n");

    battery_profile_t current_battery;

    // Load battery profile from NVS
    if (battery_load_profile(&current_battery))
    {
        printf("Battery profile loaded successfully!\n");
        battery_print_profile(&current_battery);

        // Use the profile for battery management
        printf("Using profile for battery management:\n");
        printf("Charging at %.2fA until %.2fV\n",
               current_battery.recommended_charge_current_per_100ah,
               current_battery.bulk_charge_voltage_v);
        printf("Will cutoff discharge at %.2fV\n",
               current_battery.cutoff_voltage_v);
    }
    else
    {
        printf("Failed to load battery profile from NVS!\n");
    }
}

// Battery type names for display
const char *battery_type_names[BATTERY_TYPE_COUNT] = {
    "Lead-Acid",   // BATTERY_LEAD_ACID = 0
    "AGM",         // BATTERY_AGM = 1
    "GEL",         // BATTERY_GEL = 2
    "LiFePO4",     // BATTERY_LIFEPO4 = 3
    "Lithium Ion", // BATTERY_LITHIUM_ION = 4
    "NiMH"         // BATTERY_NIMH = 5
};

/* Voltage system names for the settings-menu select item. voltage_system_t
 * values (12/24/48) are not sequential/zero-based, so a select's
 * 0..N-1 index has to be mapped through voltage_system_values[] below
 * rather than cast directly like battery_type_t is. */
#define BATTERY_VOLTAGE_SYSTEM_OPTION_COUNT 3
const char *battery_voltage_system_names[BATTERY_VOLTAGE_SYSTEM_OPTION_COUNT] = {
    "12V",
    "24V",
    "48V"};
static const voltage_system_t voltage_system_values[BATTERY_VOLTAGE_SYSTEM_OPTION_COUNT] = {
    VOLTAGE_SYSTEM_12V,
    VOLTAGE_SYSTEM_24V,
    VOLTAGE_SYSTEM_48V};

/* Reverse lookup: nominal_voltage -> select index, for populating the
 * select's current selection_index when entering edit mode. Falls back
 * to index 0 (12V) if the stored value doesn't match any option. */
static int voltage_system_to_index(voltage_system_t v)
{
    for (int i = 0; i < BATTERY_VOLTAGE_SYSTEM_OPTION_COUNT; i++)
    {
        if (voltage_system_values[i] == v)
            return i;
    }
    return 0;
}

// Call this to display and handle selection
/* ── select_battery_type() ──────────────────────────────────────────────── */
void select_battery_type(button_id_t btn)
{
    static battery_chemistry_t selected = BATTERY_AGM;
    static bool updated = true;

    switch (btn)
    {
    case BTN_UP:
        selected = (selected + 1) % BATTERY_TYPE_COUNT;
        updated = true;
        break;
    case BTN_DOWN:
        selected = (selected - 1 + BATTERY_TYPE_COUNT) % BATTERY_TYPE_COUNT;
        updated = true;
        break;
    case BTN_ENTER:
    {
        bool saved = battery_save_configuration(
            (battery_type_t)selected, VOLTAGE_SYSTEM_48V, 200);
        if (saved == true)
        {
            lcd_flash_saved("Battery Type", battery_type_names[selected]);
        }
        else
        {
            lcd_flash_info("Save Failed!    ", "                ", 1500);
        }
        updated = true;
        break;
    }
    default:
        break;
    }

    if (updated)
    {
        char r0[LCD_LINE_SIZE], r1[LCD_LINE_SIZE];
        snprintf(r0, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, "Select Battery:");
        snprintf(r1, LCD_LINE_SIZE, "> %-14.14s", battery_type_names[selected]);
        lcd_show_menu(r0, r1);
        updated = false;
    }
}

typedef struct
{
    uint8_t error_code;    // Raw error code (ERR_OVER_TEMP etc. cast to uint8_t)
    uint32_t timestamp_ms; // xTaskGetTickCount() * portTICK_PERIOD_MS at log time
    char description[16];  // Human-readable, NUL-terminated, matches last_error_msg width
} error_log_entry_t;

typedef enum
{
    VALUE_TYPE_VOLTAGE = 0,
    VALUE_TYPE_FREQUENCY,
    VALUE_TYPE_CURRENT,
    VALUE_TYPE_TEMPERATURE,
    VALUE_TYPE_BATTERY_VOLTAGE,
    VALUE_TYPE_MENU_SELECTION,
    VALUE_TYPE_TIMEOUT,
    VALUE_TYPE_BLUETOOTH,
    VALUE_TYPE_WIFI,
    VALUE_TYPE_AUTO_SHUTDOWN,
    VALUE_TYPE_SCROLL_ENABLE,
    VALUE_TYPE_SCROLL_SPEED,
    VALUE_TYPE_BATTERY_TYPE,
    VALUE_TYPE_BATTERY_CAPACITY,
    VALUE_TYPE_BATTERY_VOLTAGE_SYSTEM,
    VALUE_TYPE_SOUND_ENABLE,
    VALUE_TYPE_SOUND_VOLUME,
    VALUE_TYPE_QUIET_HOURS_ENABLE,
    VALUE_TYPE_QUIET_HOURS_START,
    VALUE_TYPE_QUIET_HOURS_END,
    VALUE_TYPE_UTC_OFFSET,
    VALUE_TYPE_SET_TIME_HOUR,
    VALUE_TYPE_SET_TIME_MINUTE,
    VALUE_TYPE_WIFI_AUTO_REC,
    VALUE_TYPE_WIFI_AUTO_ON,
    VALUE_TYPE_COUNT
} value_edit_param_t;

system_state_t sys_state;

typedef struct
{
    uint8_t click_count;
    int64_t first_click_time;
    int64_t last_release_time;
    bool waiting_for_timeout;
    button_id_t button_id;
} click_detector_t;

static click_detector_t g_click_detectors[BUTTON_MAX_CLICK_COUNT]; // One detector per button

// adc   //added manually
static const char *TAG_ERROR = "ERROR_MONITOR";
static const char *TAG_NVS = "NVS";
static const char *TAG_SYS = "System";

// Create a struct for both ADC and ADC2
typedef struct
{
    float calibration_values[2]; // [0]=offset, [1]=gain
    bool adc2_calibrated;        // Flag to indicate if ADC2 is calibrated
    bool calibrated;
    bool calibration_mode;
} adc_calibration_t;
// Create an array to hold calibration data for both ADC1 and ADC2
static adc_calibration_t adc_calibration[ADC_CHANNEL_USE]; // Array for ADC1 and ADC2

// Factory reset confirmation menu states
typedef enum
{
    FACTORY_RESET_CONFIRM,     // Initial prompt
    FACTORY_RESET_YES_SELECTED // Yes is selected
} factory_reset_state_t;

diagnostic_data_t diag_data;

// Security Architectural data
change_pin_ctx_t change_pin_ctx;
SemaphoreHandle_t change_pin_mutex = NULL;

// Menu editing state
static menu_edit_state_t menu_edit = {
    .temp_value = 0,
    .edit_step = 0,
    .value_changed = false,
};

typedef enum
{
    MENU_EDIT_TRUE,
    MENU_EDIT_FALSE
} menu_edit_t;

menu_edit_t menu_edit_status = MENU_EDIT_FALSE;

// ================== RTC STRUCT ==================
typedef struct
{
    uint32_t magic_flag;        // To validate RTC memory content
    TickType_t last_sleep_time; // Time of last sleep entry
    bool was_inverter_active;
    bool ac_was_connected;
    uint16_t last_error;
    uint32_t wake_count;
} rtc_mem_t;

// GLOBAL LED controller
led_pattern_t pattern =
    {
        .led = LED_STATUS,
        .type = LED_PATTERN_BLINK,
        .brightness = 100,
        .on_time_ms = 200,
        .off_time_ms = 200,
        .repeat = 5,
};

// Get current time in milliseconds
int64_t lcd_get_current_time_ms(void)
{
    return esp_timer_get_time() / 1000;
}

void lcd_create_custom_char(uint8_t location, const uint8_t charmap[8]);

adc_cali_handle_t handle = NULL;

// =============== FUNCTION PROTOTYPES ===============

esp_err_t init_hardware();
esp_err_t nvs_init(bool erase_on_fail);
bool save_settings();
static bool save_settings_locked(void);
bool load_settings();
void lcd_show_bt_edit_screen(const char *label, const char *value);
void lcd_show_value_edit_screen(void);
void lcd_show_bt_connecting_screen(const char *device_name);
void lcd_show_factory_reset_screen(void);
void power_task(void *arg);
void error_handler();
void log_all_error_flags(uint32_t flags);
void toggle_display();

// Function prototypes
void inverter_power_on(void);
void shutdown_inverter(void);
void inverter_emergency_disable(fault_source_t source, float value,
                                const char *reason);
static void post_inverter_power_event(bool powered_on);
static void post_inverter_fault_event(void);
static void post_inverter_success_event(void);
static void post_factory_reset_event(bool success);
void post_button_click_event(void);
void enter_diagnostic_mode(void);
void exit_diagnostic_mode(void);
void lcd_draw_diagnostics_screen(uint8_t index);
void perform_factory_reset(void);
void show_menu_screen(menu_state_t menu_st, int selection);
void menu_navigate_up(void);
void menu_navigate_down(void);
void menu_go_back(void);
bool check_safety_conditions(void);
static void set_last_start_error(inverter_start_error_code_t code,
                                 const char *reason);
void handle_menu_timeout(void);
void enter_submenu(menu_state_t submenu);
void clear_menu_history(void);
bool pop_menu_history(menu_state_t *state, int *selection);
void enter_detail_view(menu_state_t parent_menu, int parent_selection);
void exit_detail_view(void);
void push_menu_history(menu_state_t state, uint8_t selection);

void update_lcd_activity_state(void);

void process_battery_voltage(void);

bool inverter_set_output_voltage(float voltage_setpoint);
bool inverter_set_output_frequency(float frequency_setpoint);
bool inverter_set_current_limit(float current_limit);
bool thermal_protection_set_limit(float temperature_limit_celsius);
bool battery_monitor_set_cutoff(float cutoff_voltage);
void set_system_timeout(uint32_t timeout_ms);
void inverter_emergency_shutdown(void);
static void apply_voltage_threshold(float v);
static void apply_frequency(float v);
static void apply_current_limit(float v);
static void apply_temperature_limit(float v);
static void apply_battery_cutoff(float v);
static void apply_wifi(float v);
static void apply_wifi_auto_rec(float v);
static void apply_wifi_auto_on(float v);
static void apply_bluetooth(float v);
static void apply_auto_shutdown(float v);
static void apply_scroll_enable(float v);
static void apply_scroll_speed(float v);
static void apply_system_timeout(float v);
static void apply_battery_type(float v);
static void apply_battery_capacity(float v);
static void apply_battery_voltage_system(float v);
static void apply_battery_capacity(float v);
static void apply_sound_enable(float v);
static void apply_sound_volume(float v);
static void apply_quiet_hours_enable(float v);
static void apply_quiet_hours_start(float v);
static void apply_quiet_hours_end(float v);
static void apply_utc_offset(float v);
static void apply_set_time_hour(float v);
static void apply_set_time_minute(float v);
static void sync_battery_protection_thresholds(void);
static float battery_overvoltage_limit_v(const battery_profile_t *p);
static void sync_battery_estimator_configuration(void);
static void sync_battery_voltage_state(void);
static inline float clamp_float(float value, float min, float max);

// Value adjustment functions
void increase_value(bool fast_mode, bool precision_mode);
void decrease_value(bool fast_mode, bool precision_mode);
void enter_value_edit_mode(value_edit_context_t *value_type);
bool exit_value_edit_mode(bool save_changes);
void apply_value_change(void);
void reset_value_to_backup(void);
float *get_current_value_pointer(void);
value_edit_context_t *get_current_value_config(void);
float calculate_increment(bool fast_mode, bool precision_mode);
bool validate_value_range(float new_value);
void handle_value_confirmation(void);
void update_system_parameter(value_edit_context_t *config, float new_value);
const menu_item_t *get_menu_items(menu_state_t state, int *item_count);
void edit_voltage_threshold(void);
void edit_current_limit(void);
void edit_frequency_range(void);
void edit_temperature_alarm(void);
void edit_system_timeout(void);
void edit_auto_shutdown(void);
void edit_scroll_enable(void);
void edit_scroll_speed(void);
void edit_battery_type(void);
void edit_battery_cutoff_voltage(void);
void edit_battery_voltage_system(void);
void edit_sound_enable(void);
void edit_sound_volume(void);
void edit_quiet_hours_enable(void);
void edit_quiet_hours_start(void);
void edit_quiet_hours_end(void);
void edit_utc_offset(void);
void edit_set_time_hour(void);
void edit_set_time_minute(void);
void security_pin(void);

// Submenu functions
void lcd_show_monitoring_detail(const char *label, float value, const char *unit);
void lcd_draw_diagnostics_screen(uint8_t index);
void lcd_draw_settings_view_screen(uint8_t index);

void clear_settings(void);
void reload_default_settings(void);
// Function to save the frequency setting to NVS
void save_frequency_to_nvs(int frequency);
esp_err_t get_setting_value(const char *key, int32_t default_val, int32_t *out_value);
esp_err_t set_setting_value(const char *key, int32_t value);
static bool validate_and_clamp_settings(void);

void menu_exit();
menu_state_t display_menu_state();
void adjust_factory_reset(button_event_info_t *btn);
esp_err_t init_menu_system();
esp_err_t restore_from_deep_sleep();
void enter_deep_sleep(uint32_t sleep_seconds);
void init_deep_sleep(uint64_t wakeup_pin_mask, int wakeup_time_sec);
void save_calibration();
void load_calibration();
void check_protections();
void update_led_status();
void perform_factory_reset();
void show_system_info();
void update_activity();
esp_err_t lcd_power_init();
void LCD_power(bool enable);
void lcd_set_brightness(uint8_t brightness);
esp_err_t init_system_state();
void handle_critical_error(); // centralized error handling
bool battery_save_configuration(battery_type_t type, voltage_system_t voltage_sys, uint16_t capacity_ah);
void battery_print_profile(const battery_profile_t *profile);
bool battery_load_profile(battery_profile_t *profile);
void log_error_to_nvs(uint16_t error_code);
void perform_system_restart(bool factory_reset);
// deep sleep function
void enable_brownout();
void disable_brownout();
// battery functions
void show_battery_voltage();
void show_temperature();
void display_battery_settings();
// watch dog registration for various tasks
void register_task_to_wdt(TaskHandle_t task);

// Calibration menu
void adjust_calibration_setting(button_event_info_t btn);
void log_error_state();

RTC_DATA_ATTR rtc_mem_t rtc_mem; // Must be placed in RTC fast memory
static const char *APP_TAG = "BUTTON_APP";
extern void update_activity(); // Activity timestamp updater

static value_edit_context_t value_edit[] = {
    [VALUE_TYPE_VOLTAGE] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 100.0f,
        .max_value = 240.000f,
        .temp_value = 220.0f,
        .increment_small = 1.0f,
        .increment_large = 5.0f,
        .increment_precision = 0.1f,
        .decimal_places = 1,
        .unit = "V",
        .label = "Voltage Threshold",
        .is_critical = true,
        .live_update = true,
        .apply = apply_voltage_threshold,
        .step_size = 1.0f,
        .current_value = 220.0f},

    [VALUE_TYPE_FREQUENCY] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 45.0f,
        .max_value = 65.0f,
        .increment_small = 0.1f,
        .increment_large = 1.0f,
        .increment_precision = 0.01f,
        .step_size = 0.1f,
        .decimal_places = 2,
        .unit = "Hz",
        .label = "Frequency",
        .is_critical = true,
        .live_update = true,
        .current_value = 50.0f,
        .apply = apply_frequency,
    },

    [VALUE_TYPE_CURRENT] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 1.0f,
        .max_value = 50.0f,
        .increment_small = 0.5f,
        .increment_large = 2.0f,
        .increment_precision = 0.1f,
        .step_size = 0.1f,
        .decimal_places = 1,
        .unit = "A",
        .label = "Current Limit",
        .is_critical = true,
        .live_update = true,
        .current_value = 25.0f,
        .apply = apply_current_limit,
    },

    [VALUE_TYPE_TEMPERATURE] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 40.0f,
        .max_value = 85.0f,
        .increment_small = 1.0f,
        .increment_large = 5.0f,
        .increment_precision = 0.5f,
        .step_size = 0.5f,
        .decimal_places = 1,
        .unit = "°C",
        .label = "Temperature Limit",
        .is_critical = true,
        .live_update = true,
        .current_value = 60.0f,
        .apply = apply_temperature_limit,
    },

    [VALUE_TYPE_BATTERY_VOLTAGE] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 0.0f,
        .max_value = 0.0f,
        .increment_small = 0.1f,
        .increment_large = 1.0f,
        .increment_precision = 0.1f,
        .step_size = 0.1f,
        .decimal_places = 2,
        .unit = "V",
        .label = "Battery Cutoff",
        .is_critical = true,
        .live_update = true,
        .current_value = 0.0f,
        .apply = apply_battery_cutoff,
    },

    [VALUE_TYPE_MENU_SELECTION] = {
        .edit_type = VALUE_EDIT_SELECT,
        .min_value = 0,
        .max_value = 0,
        .temp_value = 0,
        .unit = "",
        .label = "Menu Select",
        .is_critical = false,
        .live_update = false,
        .apply = NULL,
    },

    [VALUE_TYPE_BLUETOOTH] = {
        .edit_type = VALUE_EDIT_BOOL,
        .bool_value = false,
        .unit = "",
        .label = "Bluetooth",
        .is_critical = false,
        .live_update = true,
        .apply = apply_bluetooth,
    },

    [VALUE_TYPE_WIFI] = {
        .edit_type = VALUE_EDIT_BOOL,
        .selection_index = 0,
        .bool_value = false,
        .unit = "",
        .label = "WiFi",
        .is_critical = false,
        .live_update = true,
        .apply = apply_wifi,
    },
    [VALUE_TYPE_WIFI_AUTO_REC] = {
        .edit_type = VALUE_EDIT_BOOL,
        .current_value = 1.0f,
        .unit = "",
        .label = "Wi-Fi Auto Rec",
        .is_critical = false,
        .live_update = false,
        .apply = apply_wifi_auto_rec,
    },
    [VALUE_TYPE_WIFI_AUTO_ON] = {
        .edit_type = VALUE_EDIT_BOOL,
        .current_value = 0.0f,
        .unit = "",
        .label = "Wi-Fi Auto On",
        .is_critical = false,
        .live_update = false,
        .apply = apply_wifi_auto_on,
    },
    [VALUE_TYPE_TIMEOUT] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 5000.0f,
        .max_value = 300000.0f,
        .increment_small = 1000.0f,
        .increment_large = 30000.0f,
        .increment_precision = 100.0f,
        .decimal_places = 0,
        .unit = "ms",
        .label = "System Timeout",
        .is_critical = false,
        .live_update = true,
        .step_size = 1000.0f,
        .current_value = 300000.0f,
        .apply = apply_system_timeout,
    },

    [VALUE_TYPE_AUTO_SHUTDOWN] = {
        .edit_type = VALUE_EDIT_BOOL,
        .current_value = 0.0f,
        .unit = "",
        .label = "Auto Shutdown",
        .is_critical = false,
        .live_update = true,
        .apply = apply_auto_shutdown,
    },

    [VALUE_TYPE_SCROLL_ENABLE] = {
        .edit_type = VALUE_EDIT_BOOL,
        .current_value = 0.0f,
        .unit = "",
        .label = "Scroll Enable",
        .is_critical = false,
        .live_update = true,
        .apply = apply_scroll_enable,
    },

    [VALUE_TYPE_SCROLL_SPEED] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 1.0f,
        .max_value = 10.0f,
        .increment_small = 1.0f,
        .increment_large = 2.0f,
        .increment_precision = 1.0f,
        .decimal_places = 0,
        .unit = "",
        .label = "Scroll Speed",
        .is_critical = false,
        .live_update = true,
        .step_size = 1.0f,
        .current_value = DEFAULT_SCROLL_SPEED,
        .apply = apply_scroll_speed,
    },

    [VALUE_TYPE_BATTERY_TYPE] = {
        .edit_type = VALUE_EDIT_SELECT,
        .selection_index = 0,
        .max_selection = BATTERY_TYPE_COUNT,
        .options = battery_type_names,
        .unit = "",
        .label = "Battery Type",
        .is_critical = true, /* changes charge/cutoff voltages — confirm before applying */
        .live_update = false,
        .apply = apply_battery_type,
    },

    [VALUE_TYPE_BATTERY_CAPACITY] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = (float)BATTERY_CAPACITY_MIN_AH,
        .max_value = (float)BATTERY_CAPACITY_MAX_AH,
        .increment_small = 10.0f,
        .increment_large = 100.0f,
        .increment_precision = 1.0f,
        .step_size = 10.0f,
        .decimal_places = 0,
        .unit = "Ah",
        .label = "Battery Capacity",
        .is_critical = true,
        .live_update = false,
        .current_value = (float)BATTERY_CAPACITY_DEFAULT_AH,
        .apply = apply_battery_capacity,
    },

    [VALUE_TYPE_BATTERY_VOLTAGE_SYSTEM] = {
        .edit_type = VALUE_EDIT_SELECT,
        .selection_index = 0,
        .max_selection = BATTERY_VOLTAGE_SYSTEM_OPTION_COUNT,
        .options = battery_voltage_system_names,
        .unit = "",
        .label = "Voltage System",
        .is_critical = true, /* rescales every voltage/current field — confirm before applying */
        .live_update = false,
        .apply = apply_battery_voltage_system,
    },

    [VALUE_TYPE_SOUND_ENABLE] = {
        .edit_type = VALUE_EDIT_BOOL,
        .current_value = 1.0f,
        .unit = "",
        .label = "Sound",
        .is_critical = false,
        .live_update = true,
        .apply = apply_sound_enable,
    },

    [VALUE_TYPE_SOUND_VOLUME] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 0.0f,
        .max_value = 100.0f,
        .increment_small = 10.0f,
        .increment_large = 10.0f,
        .increment_precision = 10.0f,
        .step_size = 10.0f,
        .decimal_places = 0,
        .unit = "%",
        .label = "Sound Volume",
        .is_critical = false,
        .live_update = true,
        .current_value = 50.0f,
        .apply = apply_sound_volume,
    },

    [VALUE_TYPE_QUIET_HOURS_ENABLE] = {
        .edit_type = VALUE_EDIT_BOOL,
        .current_value = 0.0f,
        .unit = "",
        .label = "Quiet Hours",
        .is_critical = false,
        .live_update = true,
        .apply = apply_quiet_hours_enable,
    },

    [VALUE_TYPE_QUIET_HOURS_START] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 0.0f,
        .max_value = 23.0f,
        .increment_small = 1.0f,
        .increment_large = 4.0f,
        .increment_precision = 1.0f,
        .step_size = 1.0f,
        .decimal_places = 0,
        .unit = "h",
        .label = "Quiet Start",
        .is_critical = false,
        .live_update = true,
        .current_value = 22.0f,
        .apply = apply_quiet_hours_start,
    },

    [VALUE_TYPE_QUIET_HOURS_END] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 0.0f,
        .max_value = 23.0f,
        .increment_small = 1.0f,
        .increment_large = 4.0f,
        .increment_precision = 1.0f,
        .step_size = 1.0f,
        .decimal_places = 0,
        .unit = "h",
        .label = "Quiet End",
        .is_critical = false,
        .live_update = true,
        .current_value = 6.0f,
        .apply = apply_quiet_hours_end,
    },

    [VALUE_TYPE_UTC_OFFSET] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = -12.0f,
        .max_value = 14.0f,
        .increment_small = 1.0f,
        .increment_large = 4.0f,
        .increment_precision = 1.0f,
        .step_size = 1.0f,
        .decimal_places = 0,
        .unit = "h",
        .label = "UTC Offset",
        .is_critical = false,
        .live_update = true,
        .current_value = 0.0f,
        .apply = apply_utc_offset,
    },

    [VALUE_TYPE_SET_TIME_HOUR] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 0.0f,
        .max_value = 23.0f,
        .increment_small = 1.0f,
        .increment_large = 4.0f,
        .increment_precision = 1.0f,
        .step_size = 1.0f,
        .decimal_places = 0,
        .unit = "h",
        .label = "Set Hour",
        .is_critical = false,
        .live_update = true,
        .current_value = 0.0f,
        .apply = apply_set_time_hour,
    },

    [VALUE_TYPE_SET_TIME_MINUTE] = {
        .edit_type = VALUE_EDIT_NUMERIC,
        .min_value = 0.0f,
        .max_value = 59.0f,
        .increment_small = 1.0f,
        .increment_large = 5.0f,
        .increment_precision = 1.0f,
        .step_size = 1.0f,
        .decimal_places = 0,
        .unit = "m",
        .label = "Set Minute",
        .is_critical = false,
        .live_update = true,
        .current_value = 0.0f,
        .apply = apply_set_time_minute,
    },
};

// =============== LCD CONTROLLER INITIALIZATION ===============
esp_err_t lcd_controller_init(void)
{
#if CONFIG_USE_LCD
    /* The LCD power rail must already be enabled before HD44780 startup. */
    const esp_err_t err = lcd_init(LCD_ADDR, SDA_PIN, SCL_PIN);
    if (err != ESP_OK)
    {
        ESP_LOGE("LCD", "LCD controller initialization failed: %s",
                 esp_err_to_name(err));
    }
    return err;
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

// =============== HARDWARE INITIALIZATION ===============
esp_err_t init_hardware(void)
{
    esp_err_t init_err = ESP_OK;
    ESP_LOGI("STARTUP", "init_hardware(): BEGIN");
    // ==========================================================
    // Initialize LED Driver
    // ==========================================================
#if CONFIG_USE_LED_PWM
    led_init();
    ESP_LOGI("STARTUP", "LED initialized");
    ESP_LOGI("STARTUP", "fan initialization begins");
    const esp_err_t fan_err = post_fan_init();
    ESP_LOGI("STARTUP", "fan initialization complete: %s", esp_err_to_name(fan_err));
    if (fan_err != ESP_OK)
    {
        ESP_LOGE(APP_TAG, "Fan initialization failed: %s", esp_err_to_name(fan_err));
        return fan_err;
    }
#endif

    // ==========================================================
    // Initialize Battery Estimator and restore persistent state
    // ==========================================================
    battery_chemistry_t bat_chemistry = sys_state.battery_profile.chemistry;
    voltage_system_t nominal_voltage = sys_state.battery_profile.nominal_voltage;
    float capacity_ah = sys_state.battery_profile.capacity_ah;

    ESP_LOGI("STARTUP", "battery estimator initialization begins");
    battery_estimator_init(&bat_estimate, bat_chemistry, nominal_voltage, capacity_ah);
    ESP_LOGI("STARTUP", "battery estimator initialization complete");

    ESP_LOGI("STARTUP", "battery storage load begins");
    if (battery_storage_load(&battery.storage))
    {
        /* Restore into bat_estimate -- the estimator actually driven by
         * battery_estimator_update() every cycle. battery_estimator_init()
         * above already set bat_estimate.counter.rated_capacity_ah and
         * bat_estimate.health.rated_capacity_ah correctly, so restoring
         * measured_capacity_ah here doesn't get clamped to [0,0] the way
         * it would if rated_capacity_ah were still at its zero-init
         * default (restoring into the separate, never-initialized
         * global battery.cc/battery.health here would hit exactly that). */
        coulomb_counter_set_soc(
            &bat_estimate.counter,
            battery.storage.soc);

        battery_health_restore(
            &bat_estimate.health,
            battery.storage.soh,
            battery.storage.measured_capacity_ah,
            battery.storage.equivalent_full_cycles);

        /* The persisted profile contains the user-configured rated capacity.
         * Keep every estimator capacity field aligned after reboot. */
        bat_estimate.rated_capacity_ah = battery.storage.rated_capacity_ah;
        bat_estimate.counter.rated_capacity_ah = battery.storage.rated_capacity_ah;
        bat_estimate.health.rated_capacity_ah = battery.storage.rated_capacity_ah;

        bat_chemistry =
            (battery_chemistry_t)battery.storage.chemistry;
        bat_estimate.chemistry = bat_chemistry;

        /* Seed the display mirror immediately, so anything reading
         * battery.soc/.soh before the first battery_estimator_update()
         * call sees the restored values instead of the 100%/100%
         * battery_estimator_init() defaults. */
        battery.soc = battery.storage.soc;
        battery.soh = battery.storage.soh;
    }
    ESP_LOGI("STARTUP", "battery storage load complete");

    // ==========================================================
    // Initialize Buzzer Driver
    // ==========================================================
    ESP_LOGI("STARTUP", "buzzer initialization begins");
    const esp_err_t buzzer_err = buzzer_init();
    ESP_LOGI("STARTUP", "buzzer initialization complete: %s",
             esp_err_to_name(buzzer_err));
    if (buzzer_err != ESP_OK)
    {
        ESP_LOGE(APP_TAG, "Buzzer unavailable; continuing without audio: %s",
                 esp_err_to_name(buzzer_err));
        init_err = buzzer_err;
    }

    // ==========================================================
    // Initialize System State
    // ==========================================================
    sys_state.flags.last_user_activity = xTaskGetTickCount();
    sys_state.flags.last_power_event = xTaskGetTickCount();
    sys_state.display.display_on = true;

#if CONFIG_USE_DEEP_SLEEP
    // ==========================================================
    // Configure Deep Sleep Wakeup Sources
    // ==========================================================
    esp_sleep_enable_ext0_wakeup(GPIO_NUM_14, 1);
    esp_sleep_enable_timer_wakeup(3600ULL * 1000000ULL);
#endif

/* Display timeout/standby work is serviced by app_main's existing loop.
 * Avoid allocating a separate 2 KiB task stack for this periodic check. */
    ESP_LOGI("STARTUP", "init_hardware(): COMPLETE");
    return init_err;
}

#define NVS_FLOAT_SCALE 100.0f
#define NVS_SETTINGS_TXN_VERSION 4U
#define NVS_SETTINGS_PREVIOUS_TXN_VERSION 3U
#define NVS_SETTINGS_TXN_VALID_KEY "set_txn_ok"
#define NVS_SETTINGS_TXN_GEN_KEY "set_txn_gen"
#define NVS_SETTINGS_TXN_CRC_KEY "set_txn_crc"

/* ESP-IDF NVS keys are limited to 15 characters (excluding NUL). Keep
 * transaction metadata names short enough for every nvs_get/set_* call. */
_Static_assert(sizeof(NVS_SETTINGS_TXN_VALID_KEY) <= 16U,
               "NVS transaction valid key exceeds the NVS key limit");
_Static_assert(sizeof(NVS_SETTINGS_TXN_GEN_KEY) <= 16U,
               "NVS transaction generation key exceeds the NVS key limit");
_Static_assert(sizeof(NVS_SETTINGS_TXN_CRC_KEY) <= 16U,
               "NVS transaction CRC key exceeds the NVS key limit");

typedef struct
{
    const char *key;
    void *field;
    size_t size;
    float default_val;
    bool is_scaled_float;
    const char *label; /* friendly name for the View Settings screen */
    bool is_signed_8;  /* true for signed int8_t storage such as UTC offset */
    bool is_bool;      /* true for a C bool stored as NVS u8 */
} nvs_setting_t;

static nvs_setting_t g_settings[] = {
    {BATTERY_VOLTAGE_SYSTEM_KEY, &sys_state.inverter.battery_voltage_system, sizeof(uint8_t), 12, false, "Bat Volt System", false, false},
    {"inverter_active", &sys_state.inverter.inverter_active, sizeof(uint8_t), 0, false, "Inverter Active", false, true},
    {BATTERY_TYPE_KEY, &sys_state.battery_profile.profile_id, sizeof(uint8_t), BATTERY_AGM, false, "Battery Type", false, false},
    {BATTERY_CAPACITY_KEY, &sys_state.battery_profile.capacity_ah, sizeof(float), (float)BATTERY_CAPACITY_DEFAULT_AH, false, "Battery Capacity", false, false},
    {"bat_charge_cur", &sys_state.battery_profile.max_charge_current_per_100ah, sizeof(int32_t), 0, true, "Max Charge Cur", false, false},
    {"bat_disc_cur", &sys_state.battery_profile.max_discharge_current_per_100ah, sizeof(int32_t), 0, true, "Max Discharge Cur", false, false},
    {"bat_full_volt", &sys_state.battery_profile.high_battery_voltage_v, sizeof(int32_t), 0, true, "Bat Full Volt", false, false},
    {"bat_cutoff_volt", &sys_state.battery_profile.cutoff_voltage_v, sizeof(int32_t), 10.5f, true, "Battery Cutoff", false, false},
    {"bat_rech_volt", &sys_state.battery_profile.recharge_voltage_v, sizeof(int32_t), 14.8f, true, "Recharge Volt", false, false},
    {"brightness", &sys_state.display.brightness, sizeof(int32_t), 100, false, "LCD Brightness", false, false},
    {"backlight_time", &sys_state.display.backlight_timeout, sizeof(int32_t), 30, false, "Backlight Time", false, false},
    {"auto_shutdown", &sys_state.display.auto_shutdown_enabled, sizeof(uint8_t), 0, false, "Auto Shutdown", false, true},
    {"scroll_en", &sys_state.display.scroll_enabled, sizeof(uint8_t), 0, false, "Scroll Enable", false, true},
    {"sound_en", &sys_state.sound_enabled, sizeof(uint8_t), 1, false, "Sound", false, true},
    {"sound_vol", &sys_state.buzzer_volume, sizeof(uint8_t), 50, false, "Sound Volume", false, false},
    {"quiet_en", &sys_state.quiet_hours_enabled, sizeof(uint8_t), 0, false, "Quiet Hours", false, true},
    {"quiet_start", &sys_state.quiet_hours_start, sizeof(uint8_t), 22, false, "Quiet Start", false, false},
    {"quiet_end", &sys_state.quiet_hours_end, sizeof(uint8_t), 6, false, "Quiet End", false, false},
    {"utc_offset", &sys_state.utc_offset_hours, sizeof(int8_t), 0, false, "UTC Offset", true, false},
    {"man_hour", &sys_state.manual_time_hour, sizeof(uint8_t), 0, false, "Set Hour", false, false},
    {"man_min", &sys_state.manual_time_minute, sizeof(uint8_t), 0, false, "Set Minute", false, false},
    {"time_set", &sys_state.time_manually_set, sizeof(uint8_t), 0, false, "Time Manually Set", false, true},
    {"scroll_spd", &sys_state.display.scroll_speed, sizeof(uint8_t), DEFAULT_SCROLL_SPEED, false, "Scroll Speed", false, false},
    {"out_volt", &sys_state.inverter.output_voltage, sizeof(int32_t), 220.0f, true, "Output Voltage", false, false},
    {"out_freq", &sys_state.inverter.output_frequency, sizeof(int32_t), 50.0f, true, "Output Freq", false, false},
    {"volt_threshold", &sys_state.settings.voltage_threshold, sizeof(int32_t), 220.0f, true, "Voltage Thresh", false, false},
    {"current_limit", &sys_state.settings.current_limit, sizeof(int32_t), 50.0f, true, "Current Limit", false, false},
    {"temp_alarm", &sys_state.settings.temperature_alarm, sizeof(int32_t), 70.0f, true, "Temp Alarm", false, false},
    {"frequency_range", &sys_state.settings.frequency_range, sizeof(int32_t), 50, false, "Freq Range", false, false},
    {"system_timeout", &sys_state.settings.system_timeout, sizeof(int32_t), 300000, false, "Sys Timeout", false, false},
    {"security_en", &sys_state.security.enabled, sizeof(uint8_t), 1, false, "Security Enable", false, true},
    {"bluetooth_en", &sys_state.bluetooth.enabled, sizeof(bool), 0, false, "Bluetooth", false, true},
    {"wifi_auto_rec", &sys_state.wifi.auto_reconnect, sizeof(bool), 1, false, "Wi-Fi Auto Rec", false, true},
    {"wifi_auto_on", &sys_state.wifi.auto_enable, sizeof(bool), 0, false, "Wi-Fi Auto On", false, true},
};

#define NVS_SETTINGS_COUNT (sizeof(g_settings) / sizeof(g_settings[0]))
/*
 * Map the active value editor to exactly one canonical persistent setting.
 * This is deliberately explicit: editor labels are presentation strings and
 * must never be used as persistence keys.
 *
 * Wi-Fi is intentionally excluded. Its ON/OFF transition is asynchronous and
 * app_services owns both the radio operation and APP_WIFI_ENABLED_KEY commit.
 */
static size_t settings_index_for_key(const char *key)
{
    for (size_t i = 0U; i < NVS_SETTINGS_COUNT; ++i)
    {
        if (strcmp(g_settings[i].key, key) == 0)
            return i;
    }
    return (size_t)-1;
}

static size_t settings_index_for_editor(const value_edit_context_t *ctx)
{
    if (ctx == &value_edit[VALUE_TYPE_VOLTAGE])
        return settings_index_for_key("volt_threshold");
    if (ctx == &value_edit[VALUE_TYPE_FREQUENCY])
        return settings_index_for_key("frequency_range");
    if (ctx == &value_edit[VALUE_TYPE_CURRENT])
        return settings_index_for_key("current_limit");
    if (ctx == &value_edit[VALUE_TYPE_TEMPERATURE])
        return settings_index_for_key("temp_alarm");
    if (ctx == &value_edit[VALUE_TYPE_BATTERY_VOLTAGE])
        return settings_index_for_key("bat_cutoff_volt");
    if (ctx == &value_edit[VALUE_TYPE_TIMEOUT])
        return settings_index_for_key("system_timeout");
    if (ctx == &value_edit[VALUE_TYPE_AUTO_SHUTDOWN])
        return settings_index_for_key("auto_shutdown");
    if (ctx == &value_edit[VALUE_TYPE_SCROLL_ENABLE])
        return settings_index_for_key("scroll_en");
    if (ctx == &value_edit[VALUE_TYPE_SCROLL_SPEED])
        return settings_index_for_key("scroll_spd");
    if (ctx == &value_edit[VALUE_TYPE_BATTERY_TYPE])
        return settings_index_for_key(BATTERY_TYPE_KEY);
    if (ctx == &value_edit[VALUE_TYPE_BATTERY_CAPACITY])
        return settings_index_for_key(BATTERY_CAPACITY_KEY);
    if (ctx == &value_edit[VALUE_TYPE_BATTERY_VOLTAGE_SYSTEM])
        return settings_index_for_key(BATTERY_VOLTAGE_SYSTEM_KEY);
    if (ctx == &value_edit[VALUE_TYPE_SOUND_ENABLE])
        return settings_index_for_key("sound_en");
    if (ctx == &value_edit[VALUE_TYPE_SOUND_VOLUME])
        return settings_index_for_key("sound_vol");
    if (ctx == &value_edit[VALUE_TYPE_QUIET_HOURS_ENABLE])
        return settings_index_for_key("quiet_en");
    if (ctx == &value_edit[VALUE_TYPE_QUIET_HOURS_START])
        return settings_index_for_key("quiet_start");
    if (ctx == &value_edit[VALUE_TYPE_QUIET_HOURS_END])
        return settings_index_for_key("quiet_end");
    if (ctx == &value_edit[VALUE_TYPE_UTC_OFFSET])
        return settings_index_for_key("utc_offset");
    if (ctx == &value_edit[VALUE_TYPE_SET_TIME_HOUR])
        return settings_index_for_key("man_hour");
    if (ctx == &value_edit[VALUE_TYPE_SET_TIME_MINUTE])
        return settings_index_for_key("man_min");
    if (ctx == &value_edit[VALUE_TYPE_BLUETOOTH])
        return settings_index_for_key("bluetooth_en");
    if (ctx == &value_edit[VALUE_TYPE_WIFI_AUTO_REC])
        return settings_index_for_key("wifi_auto_rec");
    if (ctx == &value_edit[VALUE_TYPE_WIFI_AUTO_ON])
        return settings_index_for_key("wifi_auto_on");

    /* Wi-Fi is intentionally excluded. Its ON/OFF transition is asynchronous
     * and app_services owns the radio operation and APP_WIFI_ENABLED_KEY
     * persistence. */
    return (size_t)-1;
}

/* Store the canonical on-NVS representation so a failed transaction can
 * restore every setting, not only the field currently being edited. */
typedef struct
{
    int32_t value;
} settings_value_snapshot_t;

static settings_value_snapshot_t s_edit_snapshot[NVS_SETTINGS_COUNT];
static bool s_edit_snapshot_valid;
/* Canonical NVS setting selected by the current foreground editor session. */
static size_t s_edit_setting_index = (size_t)-1;

/* Runtime state that is derived from persistent settings but is not itself
 * represented by the compact NVS settings table.  A failed transaction must
 * restore both flash-facing values and live runtime state. */
static battery_profile_t s_edit_battery_profile_snapshot;
static float s_edit_current_limit_snapshot;
static float s_edit_temperature_limit_snapshot;
static uint64_t s_edit_system_timeout_snapshot;
static float s_edit_output_voltage_snapshot;
static float s_edit_output_frequency_snapshot;
static bool s_edit_runtime_snapshot_valid;

static bool settings_uses_u16_storage(const nvs_setting_t *setting)
{
    return strcmp(setting->key, BATTERY_CAPACITY_KEY) == 0;
}

static bool settings_uses_i8_storage(const nvs_setting_t *setting)
{
    return setting->is_signed_8;
}

static int32_t settings_encoded_value(const nvs_setting_t *setting)
{
    if (setting->is_bool)
    {
        return *(const bool *)setting->field ? 1 : 0;
    }
    if (setting->is_scaled_float)
    {
        /* Use roundf() rather than truncation.  A float that round-trips
         * through NVS (float → (int32_t)(f*100) → store → load → f/100)
         * may differ by 1 LSB due to floating-point representation.  With
         * truncation, (int32_t)(21.6f * 100.0f) can equal 2159 while the
         * loaded-back value yields 2160.  roundf() makes the encoding
         * stable across the round-trip and prevents spurious CRC mismatches
         * in settings_fingerprint() on every boot. */
        return (int32_t)roundf(*(const float *)setting->field * NVS_FLOAT_SCALE);
    }
    if (settings_uses_i8_storage(setting))
    {
        return (int32_t)*(const int8_t *)setting->field;
    }
    if (setting->size == sizeof(uint8_t))
    {
        return (int32_t)*(const uint8_t *)setting->field;
    }
    if (settings_uses_u16_storage(setting))
    {
        return (int32_t)*(const float *)setting->field;
    }
    return *(const int32_t *)setting->field;
}

static void settings_snapshot_capture(settings_value_snapshot_t *snapshot)
{
    for (size_t i = 0U; i < NVS_SETTINGS_COUNT; ++i)
    {
        snapshot[i].value = settings_encoded_value(&g_settings[i]);
    }
}

static void settings_runtime_snapshot_capture(void)
{
    s_edit_battery_profile_snapshot = sys_state.battery_profile;
    s_edit_current_limit_snapshot = sys_state.current_limit;
    s_edit_temperature_limit_snapshot = sys_state.temperature_limit;
    s_edit_system_timeout_snapshot = sys_state.system_timeout;
    s_edit_output_voltage_snapshot = sys_state.inverter.output_voltage;
    s_edit_output_frequency_snapshot = sys_state.inverter.output_frequency;
    s_edit_runtime_snapshot_valid = true;
}

static void settings_runtime_snapshot_restore(void)
{
    if (!s_edit_runtime_snapshot_valid)
        return;

    sys_state.battery_profile = s_edit_battery_profile_snapshot;
    sys_state.current_limit = s_edit_current_limit_snapshot;
    sys_state.temperature_limit = s_edit_temperature_limit_snapshot;
    sys_state.system_timeout = s_edit_system_timeout_snapshot;
    sys_state.inverter.output_voltage = s_edit_output_voltage_snapshot;
    sys_state.inverter.output_frequency = s_edit_output_frequency_snapshot;

    sys_state.battery_cutoff = sys_state.battery_profile.cutoff_voltage_v;
    sys_state.cutoff_voltage = sys_state.battery_profile.cutoff_voltage_v;
    sys_state.inverter.battery_voltage_system =
        (uint8_t)sys_state.battery_profile.nominal_voltage;
    sys_state.battery_voltage_system =
        (uint8_t)sys_state.battery_profile.nominal_voltage;

    sync_battery_estimator_configuration();
    sync_battery_protection_thresholds();
    s_edit_runtime_snapshot_valid = false;
}

static void settings_restore_current_snapshot(void)
{
    if (!s_edit_snapshot_valid ||
        s_edit_setting_index >= NVS_SETTINGS_COUNT)
        return;

    const nvs_setting_t *setting = &g_settings[s_edit_setting_index];
    const int32_t value = s_edit_snapshot[s_edit_setting_index].value;

    if (setting->is_bool)
        *(bool *)setting->field = value != 0;
    else if (setting->is_scaled_float)
        *(float *)setting->field = (float)value / NVS_FLOAT_SCALE;
    else if (settings_uses_i8_storage(setting))
        *(int8_t *)setting->field = (int8_t)value;
    else if (setting->size == sizeof(uint8_t))
        *(uint8_t *)setting->field = (uint8_t)value;
    else if (settings_uses_u16_storage(setting))
        *(float *)setting->field = (float)value;
    else
        *(int32_t *)setting->field = value;

    sync_battery_voltage_state();
    sync_battery_protection_thresholds();
    settings_runtime_snapshot_restore();
    sys_state.system_timeout = (uint64_t)sys_state.settings.system_timeout;
}

/* The transaction CRC is always computed from a captured snapshot, never from
 * live memory, so the CRC is guaranteed to describe exactly the values that
 * were written to flash even if another task changes a runtime field while
 * the (slow) NVS write is in progress. */
static uint32_t settings_fingerprint_from_snapshot(const settings_value_snapshot_t *snapshot)
{
    uint32_t hash = 2166136261UL;
    for (size_t i = 0U; i < NVS_SETTINGS_COUNT; ++i)
    {
        const int32_t encoded = snapshot[i].value;
        const uint8_t *bytes = (const uint8_t *)&encoded;
        for (size_t j = 0U; j < sizeof(encoded); ++j)
        {
            hash ^= bytes[j];
            hash *= 16777619UL;
        }
        hash ^= (uint32_t)i;
        hash *= 16777619UL;
    }
    return hash ^ NVS_SETTINGS_TXN_VERSION;
}

/* Fingerprint of the current live settings (used when validating what was
 * just loaded from flash). */
static uint32_t settings_fingerprint(void)
{
    settings_value_snapshot_t snapshot[NVS_SETTINGS_COUNT];
    settings_snapshot_capture(snapshot);
    return settings_fingerprint_from_snapshot(snapshot);
}

static void nvs_apply_defaults(void)
{
    for (size_t i = 0U; i < NVS_SETTINGS_COUNT; ++i)
    {
        nvs_setting_t *setting = &g_settings[i];
        if (setting->is_bool)
        {
            *(bool *)setting->field = setting->default_val != 0.0f;
        }
        else if (setting->is_scaled_float)
        {
            *(float *)setting->field = setting->default_val;
        }
        else if (settings_uses_i8_storage(setting))
        {
            *(int8_t *)setting->field = (int8_t)setting->default_val;
        }
        else if (setting->size == sizeof(uint8_t))
        {
            *(uint8_t *)setting->field = (uint8_t)setting->default_val;
        }
        else if (settings_uses_u16_storage(setting))
        {
            *(float *)setting->field = setting->default_val;
        }
        else
        {
            *(int32_t *)setting->field = (int32_t)setting->default_val;
        }
    }
}

/* Write one setting from its canonical encoded value (as produced by
 * settings_encoded_value()).  Using the captured value instead of re-reading
 * the live field keeps the stored data, the CRC and the read-back check all
 * describing the same snapshot.
 *
 * settings_encoded_value() uses roundf() for scaled floats; a bare C cast
 * would truncate (16.8 * 100 = 1679.9999 in float32) and make the read-back
 * verification report a mismatch ("Save Failed"). */
static esp_err_t nvs_write_encoded(nvs_handle_t handle,
                                   const nvs_setting_t *setting,
                                   int32_t encoded)
{
    if (setting->is_bool)
    {
        return nvs_set_u8(handle, setting->key, encoded ? 1U : 0U);
    }
    if (setting->is_scaled_float)
    {
        return nvs_set_i32(handle, setting->key, encoded);
    }
    if (settings_uses_i8_storage(setting))
    {
        return nvs_set_i8(handle, setting->key, (int8_t)encoded);
    }
    if (setting->size == sizeof(uint8_t))
    {
        return nvs_set_u8(handle, setting->key, (uint8_t)encoded);
    }
    if (settings_uses_u16_storage(setting))
    {
        return nvs_set_u16(handle, setting->key, (uint16_t)encoded);
    }
    return nvs_set_i32(handle, setting->key, encoded);
}

static esp_err_t nvs_read_setting(nvs_handle_t handle,
                                  const nvs_setting_t *setting,
                                  int32_t *out_value)
{
    if (setting->is_bool)
    {
        uint8_t value = 0U;
        const esp_err_t err = nvs_get_u8(handle, setting->key, &value);
        *out_value = value ? 1 : 0;
        return err;
    }
    if (setting->is_scaled_float)
    {
        return nvs_get_i32(handle, setting->key, out_value);
    }
    if (settings_uses_i8_storage(setting))
    {
        int8_t value = 0;
        const esp_err_t err = nvs_get_i8(handle, setting->key, &value);
        *out_value = (int32_t)value;
        return err;
    }
    if (setting->size == sizeof(uint8_t))
    {
        uint8_t value = 0U;
        const esp_err_t err = nvs_get_u8(handle, setting->key, &value);
        *out_value = (int32_t)value;
        return err;
    }
    if (settings_uses_u16_storage(setting))
    {
        uint16_t value = 0U;
        const esp_err_t err = nvs_get_u16(handle, setting->key, &value);
        *out_value = (int32_t)value;
        return err;
    }
    return nvs_get_i32(handle, setting->key, out_value);
}

static esp_err_t nvs_verify_settings(nvs_handle_t handle,
                                     const settings_value_snapshot_t *expected)
{
    for (size_t i = 0U; i < NVS_SETTINGS_COUNT; ++i)
    {
        int32_t actual = 0;
        const esp_err_t err = nvs_read_setting(handle, &g_settings[i], &actual);
        if (err != ESP_OK)
        {
            ESP_LOGE("NVS_SAVE",
                     "Read-back failed namespace='%s' key='%s': %s (0x%x)",
                     NVS_NS_SYSTEM, g_settings[i].key,
                     esp_err_to_name(err), err);
            return err;
        }
        if (actual != expected[i].value)
        {
            ESP_LOGE("NVS_SAVE",
                     "Read-back mismatch namespace='%s' key='%s': expected=%ld actual=%ld",
                     NVS_NS_SYSTEM, g_settings[i].key,
                     (long)expected[i].value, (long)actual);
            return ESP_ERR_INVALID_STATE;
        }
    }
    return ESP_OK;
}

size_t app_settings_count(void)
{
    return NVS_SETTINGS_COUNT;
}

/* Write every setting from an already captured snapshot. */
static esp_err_t nvs_save_snapshot(nvs_handle_t handle,
                                   const settings_value_snapshot_t *snapshot)
{
    esp_err_t err = ESP_OK;
    esp_err_t first_err = ESP_OK;
    const char *NVS_SAVING_TAG = "NVS_SAVE";

    for (size_t i = 0; i < NVS_SETTINGS_COUNT; i++)
    {
        const nvs_setting_t *s = &g_settings[i];

        err = nvs_write_encoded(handle, s, snapshot[i].value);
        if (err == ESP_ERR_NVS_TYPE_MISMATCH)
        {
            /* NVS fixes a key's type when it is first created. Older
             * firmware stored some numeric settings with a different type.
             * Migrate only this conflicting key, not the namespace. */
            ESP_LOGW(NVS_SAVING_TAG,
                     "Migrating legacy type for namespace='%s' key='%s'",
                     NVS_NS_SYSTEM, s->key);
            const esp_err_t erase_err = nvs_erase_key(handle, s->key);
            if (erase_err == ESP_OK || erase_err == ESP_ERR_NVS_NOT_FOUND)
            {
                err = nvs_write_encoded(handle, s, snapshot[i].value);
            }
            else
            {
                err = erase_err;
            }
        }

        if (err != ESP_OK)
        {
            ESP_LOGE(NVS_SAVING_TAG,
                     "Failed to save namespace='%s' key='%s' value=%ld: %s (0x%x)",
                     NVS_NS_SYSTEM, s->key, (long)snapshot[i].value,
                     esp_err_to_name(err), err);
            if (first_err == ESP_OK)
            {
                first_err = err;
            }
        }
    }

    return first_err;
}

esp_err_t nvs_save_all(nvs_handle_t handle)
{
    settings_value_snapshot_t snapshot[NVS_SETTINGS_COUNT];
    settings_snapshot_capture(snapshot);
    return nvs_save_snapshot(handle, snapshot);
}

esp_err_t nvs_load_all(nvs_handle_t handle)
{
    esp_err_t first_err = ESP_OK;
    for (size_t i = 0; i < NVS_SETTINGS_COUNT; i++)
    {
        nvs_setting_t *s = &g_settings[i];
        esp_err_t err = ESP_OK;
        if (s->is_bool)
        {
            uint8_t val = s->default_val != 0.0f ? 1U : 0U;
            err = nvs_get_u8(handle, s->key, &val);
            if (err != ESP_OK)
            {
                ESP_LOGW(NVS_LOAD_TAG, "Failed to load key '%s': %s (0x%x); using default %u",
                         s->key, esp_err_to_name(err), err, val);
                err = ESP_OK; /* missing/legacy bool falls back to its default */
            }
            *(bool *)s->field = val != 0U;
        }
        else if (s->is_scaled_float)
        {
            /* Use roundf() for the default to match settings_encoded_value()
             * and nvs_write_encoded().  A bare (int32_t)(default * scale)
             * truncates toward zero; roundf() is stable across round-trips. */
            int32_t scaled = (int32_t)roundf(s->default_val * NVS_FLOAT_SCALE);
            err = nvs_get_i32(handle, s->key, &scaled);
            if (err != ESP_OK)
            {
                ESP_LOGW(NVS_LOAD_TAG, "Failed to load key '%s': %s (0x%x); using default %.2f",
                         s->key, esp_err_to_name(err), err, s->default_val);
            }
            *(float *)s->field = (float)scaled / NVS_FLOAT_SCALE;
        }
        else if (settings_uses_i8_storage(s))
        {
            int8_t val = (int8_t)s->default_val;
            err = nvs_get_i8(handle, s->key, &val);
            if (err != ESP_OK)
            {
                ESP_LOGW(NVS_LOAD_TAG, "Failed to load key '%s': %s (0x%x); using default %d",
                         s->key, esp_err_to_name(err), err, (int)val);
            }
            *(int8_t *)s->field = val;
        }
        else if (s->size == sizeof(uint8_t))
        {
            uint8_t val = (uint8_t)s->default_val;
            err = nvs_get_u8(handle, s->key, &val);
            if (err != ESP_OK)
            {
                ESP_LOGW(NVS_LOAD_TAG, "Failed to load key '%s': %s (0x%x); using default %u",
                         s->key, esp_err_to_name(err), err, val);
            }
            *(uint8_t *)s->field = val;
        }
        else if (settings_uses_u16_storage(s))
        {
            uint16_t val = (uint16_t)s->default_val;
            err = nvs_get_u16(handle, s->key, &val);
            if (err != ESP_OK)
            {
                ESP_LOGW(NVS_LOAD_TAG, "Failed to load key '%s': %s (0x%x); using default %u",
                         s->key, esp_err_to_name(err), err, (unsigned)val);
            }
            *(float *)s->field = (float)val;
        }
        else
        {
            int32_t val = (int32_t)s->default_val;
            err = nvs_get_i32(handle, s->key, &val);
            if (err != ESP_OK)
            {
                ESP_LOGW(NVS_LOAD_TAG, "Failed to load key '%s': %s (0x%x); using default %ld",
                         s->key, esp_err_to_name(err), err, (long)val);
            }
            *(int32_t *)s->field = val;
        }
        /* Missing keys are expected on first boot and during migrations.
         * Other read failures, especially TYPE_MISMATCH or INVALID_STATE,
         * must be propagated so the caller can mark settings for recovery. */
        if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND && first_err == ESP_OK)
        {
            first_err = err;
        }
    }
    return first_err;
}

#define DEFAULT_SETTINGS_COUNT (sizeof(g_settings) / sizeof(g_settings[0]))

esp_err_t get_setting_value(const char *key, int32_t default_val, int32_t *out_value)
{
    nvs_handle_t nvs;
    esp_err_t err;

    if (key == NULL || out_value == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READONLY, &nvs);
    if (err != ESP_OK)
    {
        *out_value = default_val;
        return err;
    }

    err = nvs_get_i32(nvs, key, out_value);
    storage_nvs_close(nvs);

    if (err != ESP_OK)
    {
        ESP_LOGW("NVS_SETTING", "Key '%s' not found or read failed (%s), using default %ld", key, esp_err_to_name(err), (long)default_val);
        *out_value = default_val;
    }

    return err;
}

esp_err_t set_setting_value(const char *key, int32_t value)
{
    nvs_handle_t nvs;
    esp_err_t err;

    if (key == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READWRITE, &nvs);
    if (err != ESP_OK)
    {
        ESP_LOGE("NVS_SETTING", "Failed to open NVS for writing: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_i32(nvs, key, value);
    if (err != ESP_OK)
    {
        ESP_LOGE("NVS_SETTING", "Failed to set '%s': %s", key, esp_err_to_name(err));
        storage_nvs_close(nvs);
        return err;
    }

    err = nvs_commit(nvs);
    if (err != ESP_OK)
    {
        ESP_LOGE("NVS_SETTING", "Failed to commit '%s': %s", key, esp_err_to_name(err));
    }

    storage_nvs_close(nvs);
    return err;
}

esp_err_t nvs_init(bool erase_on_fail)
{
    /* Kept as a compatibility entry point; storage_nvs_init is authoritative. */
    (void)erase_on_fail;
    const esp_err_t err = storage_nvs_init();
    nvs_initialized = (err == ESP_OK);
    if (err != ESP_OK)
    {
        ESP_LOGE("NVS_INIT", "NVS unavailable: %s (0x%x)",
                 esp_err_to_name(err), err);
    }
    return err;
}

/**
 * @brief Check if NVS is initialized
 */
bool nvs_is_initialized(void)
{
    return storage_nvs_is_ready();
}

/**
 * @brief Get NVS statistics
 */
void nvs_print_stats(void)
{
    nvs_stats_t stats;
    const esp_err_t err = storage_nvs_get_stats(&stats);
    if (err == ESP_OK)
    {
        ESP_LOGI("NVS_STAT", "used=%d free=%d total=%d namespaces=%d",
                 stats.used_entries, stats.free_entries,
                 stats.total_entries, stats.namespace_count);
    }
    else
    {
        ESP_LOGE("NVS_STAT", "stats failed: %s", esp_err_to_name(err));
    }
}

/**
 * @brief Factory reset - erase all NVS data
 */
esp_err_t nvs_factory_reset(void)
{
    return storage_nvs_factory_reset();
}

/**
 * @brief Erase a specific namespace
 */
esp_err_t nvs_erase_namespace(const char *namespace_name)
{
    return storage_nvs_erase_namespace(namespace_name);
}

void save_calibration()
{
    const char *NVS_CALIBRATION = "calibration"; // NVS namespace for calibration data
    // Save ADC calibration values to NVS
    nvs_handle_t handle;
    esp_err_t err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGE("NVS", "Failed to open NVS for calibration save: %s", esp_err_to_name(err));
        return;
    }

    err = nvs_set_blob(handle, "adc_cal", adc_calibration, sizeof(adc_calibration));
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
        if (err == ESP_OK)
        {
            ESP_LOGI(NVS_CALIBRATION, "Calibration data saved successfully.");
        }
        else
        {
            ESP_LOGE(NVS_CALIBRATION, "Failed to commit calibration data: %s", esp_err_to_name(err));
        }
    }
    else
    {
        ESP_LOGE(NVS_CALIBRATION, "Failed to set calibration data: %s", esp_err_to_name(err));
    }

    storage_nvs_close(handle);
}

void load_calibration()
{
    const char *TAG_ADC_CALIB = "ADC_CALIBRATION";
    // Load ADC calibration values from NVS
    ESP_LOGI(TAG_ADC_CALIB, "Loading ADC calibration values...");
    // Load calibration values from NVS
    // If not found, use default values
    nvs_handle_t handle;
    // Create required size variable to hold the size of the calibration data
    float calibration_values[4][2]; // [0]=offset, [1]=gain
    size_t required_size = sizeof(calibration_values);
    // Initialize calibration values to defaults
    for (int i = 0; i < ADC_CHANNEL_USE; i++)
    {
        adc_calibration[i].calibration_values[0] = 0.0f; // Offset
        adc_calibration[i].calibration_values[1] = 1.0f; // Gain
        adc_calibration[i].calibrated = false;           // Mark as not calibrated
        adc_calibration[i].calibration_mode = false;     // Not in calibration mode
        // Initialize calibration values for each channel
    }
    esp_err_t err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND)
    {
        ESP_LOGI(TAG_ADC_CALIB, "No calibration data found, using defaults");
        for (int i = 0; i < ADC_CHANNEL_USE; i++)
        {
            adc_calibration[i].calibration_values[0] = 0.0f; // Offset
            adc_calibration[i].calibration_values[1] = 1.0f; // Gain
            adc_calibration[i].calibrated = false;           // Mark as not calibrated
            adc_calibration[i].calibration_mode = false;     // Not in calibration mode
        }
        return;
    }
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG_NVS, "Failed to open NVS for reading calibration: %s", esp_err_to_name(err));
    }
    else
    {
        err = nvs_get_blob(handle, "adc_cal", calibration_values, &required_size);
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG_ADC_CALIB, "No calibration data found, using defaults");
            for (int i = 0; i < ADC_CHANNEL_USE; i++)
            {
                adc_calibration[i].calibration_values[0] = 0.0f; // Offset
                adc_calibration[i].calibration_values[1] = 1.0f; // Gain
                adc_calibration[i].calibrated = false;           // Mark as not calibrated
                adc_calibration[i].calibration_mode = false;     // Not in calibration mode
            }
        }
        else
        {
            ESP_LOGI(TAG_ADC_CALIB, "Calibration data loaded successfully");
        }

        storage_nvs_close(handle);
    }

    save_settings(); // Save the settings, possibly updated calibration
}

// load all the nvs settings

static void settings_persistence_task(void *parameter)
{
    (void)parameter;
    const bool saved = save_settings();
    ESP_LOGI("NVS_SAVE", "Deferred settings persistence %s",
             saved ? "completed" : "failed");
    atomic_store(&s_settings_persistence_active, false);
    vTaskDelete(NULL);
}

void app_runtime_start_deferred_settings_persistence(void)
{
    if (!atomic_exchange(&s_settings_persistence_pending, false))
    {
        return;
    }

    bool expected = false;
    if (!atomic_compare_exchange_strong(&s_settings_persistence_active,
                                        &expected, true))
    {
        ESP_LOGW("NVS_SAVE", "Deferred settings persistence already active");
        return;
    }

    if (xTaskCreatePinnedToCore(settings_persistence_task,
                                "settings_save",
                                SETTINGS_PERSISTENCE_TASK_STACK_SIZE,
                                NULL,
                                SETTINGS_PERSISTENCE_TASK_PRIORITY,
                                NULL, APP_CORE_SYSTEM) != pdPASS)
    {
        atomic_store(&s_settings_persistence_active, false);
        ESP_LOGE("NVS_SAVE", "Could not create deferred settings persistence task");
    }
}

bool load_settings()
{
    nvs_handle_t nvs;
    esp_err_t err;
    bool load_error = false;
    const char *NVS_LOADING_TAG = "NVS_LOAD";

    err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READONLY, &nvs);
    if (err != ESP_OK)
    {
        ESP_LOGE(NVS_LOADING_TAG,
                 "Failed to open NVS: %s",
                 esp_err_to_name(err));
        return false;
    }

    /* Load normal settings. */
    if (nvs_load_all(nvs) != ESP_OK)
    {
        load_error = true;
    }

    /* Validate settings transaction while handle is still open. */
    uint8_t txn_marker = 0U;
    uint32_t stored_crc = 0U;

    const bool txn_present =
        nvs_get_u8(nvs,
                   NVS_SETTINGS_TXN_VALID_KEY,
                   &txn_marker) == ESP_OK;

    const bool crc_present =
        nvs_get_u32(nvs,
                    NVS_SETTINGS_TXN_CRC_KEY,
                    &stored_crc) == ESP_OK;

    /* Compute this before battery_load_profile() regenerates the profile.
     * It lets startup logs distinguish a flash/load mismatch from a later
     * runtime overwrite of the selected battery type. */
    const uint32_t loaded_fingerprint = settings_fingerprint();
    ESP_LOGI(NVS_LOADING_TAG,
             "Loaded settings transaction: marker_present=%d marker=%u crc_present=%d stored_crc=0x%08lx loaded_crc=0x%08lx battery_type=%u",
             txn_present ? 1 : 0, (unsigned)txn_marker,
             crc_present ? 1 : 0,
             (unsigned long)stored_crc,
             (unsigned long)loaded_fingerprint,
             (unsigned)sys_state.battery_profile.profile_id);

    /* True only when flash holds a complete, current-version transaction whose
     * CRC matches the values just decoded.  Only then are the decoded values
     * known to be ones the user actually saved. */
    bool txn_trusted = false;

    if (txn_present && txn_marker != NVS_SETTINGS_TXN_VERSION)
    {
        /* An older marker is a migration signal, not proof that the decoded
         * settings are corrupt. Preserve compatible values and rewrite the
         * current marker after startup. */
        ESP_LOGW(NVS_LOADING_TAG,
                 "Settings transaction schema %u -> %u; preserving compatible values",
                 (unsigned)txn_marker, (unsigned)NVS_SETTINGS_TXN_VERSION);
        /* Version 3 is the immediately preceding schema. Its existing fields
         * retain their representation; only sound_vol is new and defaults to
         * 50 when absent. Treat those values as trusted so derived runtime
         * copies (including current/temperature limits and battery cutoff)
         * are restored before the migration is persisted. */
        if (txn_marker == NVS_SETTINGS_PREVIOUS_TXN_VERSION)
        {
            txn_trusted = true;
        }
        load_error = true;
    }
    else if (txn_present &&
             (!crc_present || stored_crc != loaded_fingerprint))
    {
        ESP_LOGE(NVS_LOADING_TAG,
                 "Settings transaction checksum invalid; restoring validated defaults");

        nvs_apply_defaults();
        load_error = true;
    }
    else if (txn_present)
    {
        txn_trusted = true;
    }

    /* Keep timeout fields synchronized (after any default restore above). */
    sys_state.system_timeout =
        sys_state.settings.system_timeout;

    if (txn_trusted)
    {
        /* current_limit / temperature_limit are persisted through
         * sys_state.settings.*, but the protection code reads the runtime
         * copies.  Restore them from the saved values; otherwise a saved edit
         * is shown in the menu but the runtime keeps its boot default (and
         * validate_and_clamp_settings() checks the wrong copy). */
        sys_state.current_limit = sys_state.settings.current_limit;
        sys_state.temperature_limit = sys_state.settings.temperature_alarm;
    }

    /* The user-editable battery cutoff lives inside the generated profile.
     * battery_load_profile() regenerates the whole profile from
     * type/voltage/capacity, which would silently discard an edited cutoff. */
    const float saved_cutoff_v = sys_state.battery_profile.cutoff_voltage_v;

    /*
     * IMPORTANT:
     * battery_load_profile() opens NVS itself.
     * Therefore the current NVS handle MUST be closed first.
     */
    storage_nvs_close(nvs);
    nvs = 0;

    /* Now it is safe for battery_load_profile() to open NVS. */
    if (!battery_load_profile(&sys_state.battery_profile))
    {
        ESP_LOGW("BAT_PROFILE",
                 "Failed to load battery profile, using defaults");
        load_error = true;
    }
    else
    {
        ESP_LOGI(NVS_LOADING_TAG,
                 "Battery profile restored from NVS: type=%u voltage_system=%u capacity_ah=%.1f",
                 (unsigned)sys_state.battery_profile.profile_id,
                 (unsigned)sys_state.battery_profile.nominal_voltage,
                 (double)sys_state.battery_profile.capacity_ah);
    }

    if (txn_trusted && sys_state.battery_profile.profile_id < BATTERY_TYPE_COUNT)
    {
        battery_profile_t *bp = &sys_state.battery_profile;
        const float margin_v = 0.3f; /* same margin as validate_and_clamp_settings() */
        if (saved_cutoff_v >= bp->cutoff_voltage_min_v &&
            saved_cutoff_v <= bp->high_battery_voltage_v &&
            saved_cutoff_v < bp->recharge_voltage_v - margin_v)
        {
            if (saved_cutoff_v != bp->cutoff_voltage_v)
            {
                ESP_LOGI(NVS_LOADING_TAG,
                         "Restoring saved battery cutoff %.2fV (profile default %.2fV)",
                         saved_cutoff_v, bp->cutoff_voltage_v);
            }
            bp->cutoff_voltage_v = saved_cutoff_v;
        }
    }

    sync_battery_voltage_state();
    sync_battery_protection_thresholds();

    /* Cross-field / range validation. */
    if (validate_and_clamp_settings())
    {
        ESP_LOGW(NVS_LOADING_TAG,
                 "One or more loaded settings were out of range and were corrected");

        load_error = true;
    }

    sync_battery_voltage_state();
    sync_battery_protection_thresholds();

    ESP_LOGI(NVS_LOADING_TAG,
             "Final settings after validation: battery_type=%u voltage_system=%u capacity_ah=%.1f transaction_trusted=%d load_error=%d",
             (unsigned)sys_state.battery_profile.profile_id,
             (unsigned)sys_state.battery_profile.nominal_voltage,
             (double)sys_state.battery_profile.capacity_ah,
             txn_trusted ? 1 : 0, load_error ? 1 : 0);

    if (load_error)
    {
        ESP_LOGW(NVS_LOADING_TAG,
                 "Settings loaded with one or more defaults/corrections");

        atomic_store(&s_settings_persistence_pending, true);

        ESP_LOGI(NVS_LOADING_TAG,
                 "Validated settings recovery complete; persistence deferred");

        return false;
    }

    ESP_LOGI(NVS_LOADING_TAG, "Settings loaded successfully");

    return true;
}

bool save_settings()
{
    /* s_save_mutex is created in init_menu_system() before any task that
     * could call save_settings() is started.  A NULL handle here means
     * init_menu_system() was never called, which is a firmware logic error. */
    if (!s_save_mutex)
    {
        ESP_LOGE("NVS_SAVE", "save_settings() called before init_menu_system(); aborting");
        return false;
    }
    /* 4-second timeout: generous for any concurrent NVS write to finish,
     * but still far inside the 15-second TWDT window.
     * This serialises button_task (foreground save) against
     * settings_persistence_task (deferred boot-time save) so both never
     * enter save_settings_locked() at the same time and race for the
     * NVS manager lock, which would cause a 3-second timeout and
     * a false "Save Failed" result. */
    ESP_LOGI("NVS_SAVE", "Settings save requested");
    if (xSemaphoreTake(s_save_mutex, pdMS_TO_TICKS(4000)) != pdTRUE)
    {
        ESP_LOGE("NVS_SAVE",
                 "Timed out waiting for save serialisation lock (concurrent save in progress)");
        return false;
    }
    ESP_LOGI("NVS_SAVE", "Save lock acquired");
    const bool result = save_settings_locked();
    xSemaphoreGive(s_save_mutex);
    ESP_LOGI("NVS_SAVE", "Save lock released; result=%s", result ? "OK" : "FAIL");
    return result;
}

/*
 * Foreground editor persistence
 *
 * A menu edit can change more than one runtime/canonical field (for example,
 * voltage threshold also updates output-voltage state, and battery selection
 * regenerates a complete battery profile).  The settings transaction CRC is
 * calculated from the complete settings table, so saving only one key can
 * create a CRC mismatch on the next boot and make a valid edit appear to
 * have been reverted.
 *
 * Therefore foreground ENTER uses the same atomic, full-table transaction as
 * the other authoritative settings-save paths.  Keep this wrapper so the
 * editor has one clearly named persistence entry point.
 */
static bool save_settings_locked(void);

static bool save_current_setting(size_t setting_index)
{
    (void)setting_index;

    if (!s_save_mutex)
    {
        ESP_LOGE("NVS_SAVE",
                 "save_current_setting() called before init_menu_system(); aborting");
        return false;
    }

    if (xSemaphoreTake(s_save_mutex, pdMS_TO_TICKS(4000)) != pdTRUE)
    {
        ESP_LOGE("NVS_SAVE",
                 "Timed out waiting for settings save serialisation lock");
        return false;
    }

    const bool result = save_settings_locked();
    xSemaphoreGive(s_save_mutex);

    ESP_LOGI("NVS_SAVE",
             "Foreground settings transaction %s",
             result ? "COMMITTED" : "FAILED");
    return result;
}

static bool save_settings_locked(void)
{
    esp_err_t err;
    if (!storage_nvs_is_ready())
    {
        err = storage_nvs_init();
        if (err != ESP_OK)
        {
            ESP_LOGE("NVS_SAVE", "Cannot save settings: NVS initialization failed: %s (0x%x)",
                     esp_err_to_name(err), err);
            return false;
        }
    }
    nvs_handle_t nvs;
    settings_value_snapshot_t expected[NVS_SETTINGS_COUNT];
    const char *NVS_SAVE_TAG = "NVS_SAVE";

    err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READWRITE, &nvs);
    if (err != ESP_OK)
    {
        ESP_LOGE(NVS_SAVE_TAG, "Failed to open NVS for writing: %s", esp_err_to_name(err));
        return false;
    }

    /* The caller holds s_save_mutex, and the NVS lock is now held by this
     * handle.  Capture the authoritative settings exactly once, here: the
     * stored values, the transaction CRC and the read-back verification are
     * all derived from this one snapshot.  Previously each of them re-read
     * live memory at a different time, so a runtime change in between (for
     * example inverter_active) produced a CRC that did not match the stored
     * values (next boot: "checksum invalid; restoring validated defaults")
     * or a false read-back mismatch ("Save Failed"). */
    settings_snapshot_capture(expected);

    ESP_LOGI(NVS_SAVE_TAG, "SETTINGS_TRANSACTION: writing %u keys",
             (unsigned)NVS_SETTINGS_COUNT);
    err = nvs_save_snapshot(nvs, expected);
    if (err != ESP_OK)
    {
        ESP_LOGE(NVS_SAVE_TAG, "Settings transaction write failed: %s", esp_err_to_name(err));
        storage_nvs_close(nvs);
        return false;
    }

    uint32_t generation = 0U;
    err = nvs_get_u32(nvs, NVS_SETTINGS_TXN_GEN_KEY, &generation);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND)
    {
        ESP_LOGE(NVS_SAVE_TAG,
                 "Failed to read namespace='%s' key='%s': %s (0x%x)",
                 NVS_NS_SYSTEM, NVS_SETTINGS_TXN_GEN_KEY,
                 esp_err_to_name(err), err);
        storage_nvs_close(nvs);
        return false;
    }
    err = ESP_OK;
    err = nvs_set_u8(nvs, NVS_SETTINGS_TXN_VALID_KEY, 0U);
    if (err == ESP_OK)
    {
        err = nvs_set_u32(nvs, NVS_SETTINGS_TXN_GEN_KEY, generation + 1U);
    }
    if (err == ESP_OK)
    {
        err = nvs_set_u32(nvs, NVS_SETTINGS_TXN_CRC_KEY,
                          settings_fingerprint_from_snapshot(expected));
    }
    if (err == ESP_OK)
    {
        err = nvs_set_u8(nvs, NVS_SETTINGS_TXN_VALID_KEY,
                         NVS_SETTINGS_TXN_VERSION);
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(NVS_SAVE_TAG, "Failed to stage transaction metadata: %s",
                 esp_err_to_name(err));
        storage_nvs_close(nvs);
        return false;
    }

    ESP_LOGI(NVS_SAVE_TAG, "SETTINGS_COMMIT: calling nvs_commit");
    err = nvs_commit(nvs);
    if (err != ESP_OK)
    {
        ESP_LOGE(NVS_SAVE_TAG, "SETTINGS_COMMIT: FAILED error=%s (0x%x)",
                 esp_err_to_name(err), err);
    }
    else
    {
        ESP_LOGI(NVS_SAVE_TAG, "SETTINGS_COMMIT: OK");
    }
    storage_nvs_close(nvs);
    if (err != ESP_OK)
    {
        return false;
    }

    /* A successful commit means the flash transaction completed. Reopen the
     * namespace read-only and verify every canonical setting representation so
     * the UI never reports success for a partial or incompatible write. */
    nvs_handle_t verify_handle;
    ESP_LOGI(NVS_SAVE_TAG, "SETTINGS_READBACK: opening NVS for verification");
    err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READONLY, &verify_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(NVS_SAVE_TAG, "SETTINGS_READBACK: failed to open: %s (0x%x)",
                 esp_err_to_name(err), err);
        return false;
    }
    err = nvs_verify_settings(verify_handle, expected);
    storage_nvs_close(verify_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(NVS_SAVE_TAG, "SETTINGS_READBACK: verification FAILED: %s (0x%x)",
                 esp_err_to_name(err), err);
        return false;
    }
    ESP_LOGI(NVS_SAVE_TAG, "SETTINGS_TRANSACTION: SUCCESS (all keys, gen=%lu)",
             (unsigned long)(generation + 1U));
    return true;
}

const char *get_error_string(uint32_t flags)
{
    // Check critical errors FIRST (highest priority)
    if (flags & ERR_SHORT_CIRCUIT)
        return "Short Circuit   ";
    if (flags & ERR_SYSTEM_FAILURE)
        return "System Failure  ";
    if (flags & ERR_OVER_TEMP)
        return "Overtemperature ";
    if (flags & ERR_UNDER_VOLTAGE)
        return "Under Voltage   ";
    if (flags & ERR_OVER_VOLTAGE)
        return "Over Voltage    ";
    if (flags & ERR_OVERLOAD)
        return "Overload        ";
    if (flags & ERR_LOW_BAT)
        return "Low Battery     ";
    if (flags & ERR_HIGH_BAT)
        return "High Battery    ";
    if (flags & ERR_FAN_FAIL)
        return "Fan Failure     ";
    if (flags & ERR_AC_FAULT)
        return "AC Fault        ";
    if (flags & ERR_INVERTER_VOLTAGE)
        return "Inverter Fault  ";
    if (flags & ERR_BATTERY_VOLTAGE)
        return "Battery Fault   ";
    if (flags & ERR_OVER_UNDER_VOLTAGE)
        return "Voltage Fault   ";
    if (flags & ERR_EEPROM)
        return "EEPROM Error    ";

    return "Unknown Error   ";
}

bool detect_critical_error()
{
    const TickType_t ERROR_WINDOW = pdMS_TO_TICKS(10000); // 10 seconds
    const int ERROR_THRESHOLD = 5;
    const UBaseType_t STACK_THRESHOLD = 128;

    static int consecutive_errors = 0;
    static TickType_t first_error_tick = 0;
    static uint32_t last_error_code = 0;

#define REPORT_ERROR(tag, code)                                 \
    do                                                          \
    {                                                           \
        const char *err_str = get_error_string(code);           \
        log_error_to_nvs(code);                                 \
        ESP_LOGE(tag, "[%s] Critical error occurred", err_str); \
        lcd_show_fault(err_str, "System Halted   ");            \
        return true;                                            \
    } while (0)

    uint32_t current_error_code = ERR_NONE;

    // 1. Scan critical hardware error flags
    uint32_t flags = sys_state.error.error_flags;

    if (flags & ERR_OVER_TEMP)
        current_error_code = ERR_OVER_TEMP;
    else if (flags & ERR_SHORT_CIRCUIT)
        current_error_code = ERR_SHORT_CIRCUIT;
    else if (flags & ERR_FAN_FAIL)
        current_error_code = ERR_FAN_FAIL;
    else if (flags & ERR_SYSTEM_FAILURE)
        current_error_code = ERR_SYSTEM_FAILURE;
    else if (flags & ERR_UNDER_VOLTAGE)
        current_error_code = ERR_UNDER_VOLTAGE;
    else if (flags & ERR_OVER_VOLTAGE)
        current_error_code = ERR_OVER_VOLTAGE;
    else if (flags & ERR_INVERTER_VOLTAGE)
        current_error_code = ERR_INVERTER_VOLTAGE;
    else if (flags & ERR_AC_FAULT)
        current_error_code = ERR_AC_FAULT;

    // 2. ADC sanity check (optional)
    /*
    if (sys_state.inverter.battery_voltage < 0.5f) {
        current_error_code = ERR_BATTERY_VOLTAGE;
    }
    */

    // 3. Application watchdog health. ESP-IDF esp_task_wdt_status() reports
    // subscription state, not timeout state; timeout handling belongs to the
    // TWDT panic path while liveness polling belongs to this health API.
    if (!task_watchdog_all_healthy((uint32_t)(esp_timer_get_time() / 1000ULL)))
        current_error_code = ERR_SYSTEM_FAILURE;

    // 4. Stack overflow
    if (uxTaskGetStackHighWaterMark(NULL) < STACK_THRESHOLD)
        current_error_code = ERR_SYSTEM_FAILURE;

    // 5. No error
    if (current_error_code == ERR_NONE)
    {
        consecutive_errors = 0;
        last_error_code = ERR_NONE;
        first_error_tick = 0;
        return false;
    }

    // 6. Consecutive error logic
    TickType_t now = xTaskGetTickCount();

    if (current_error_code == last_error_code)
    {
        if (first_error_tick == 0 || (now - first_error_tick < ERROR_WINDOW))
        {
            consecutive_errors++;
        }
        else
        {
            consecutive_errors = 1;
            first_error_tick = now;
        }
    }
    else
    {
        consecutive_errors = 1;
        first_error_tick = now;
        last_error_code = current_error_code;
    }

    // 7. Trigger report
    if (consecutive_errors >= ERROR_THRESHOLD)
    {
        REPORT_ERROR(TAG_ERROR, current_error_code);
    }

    return false;
}

void power_task(void *arg)
{
    if (!task_watchdog_register("power_task"))
    {
        /* A TWDT task must not continue unprotected. */
        vTaskDelete(NULL);
        return;
    }
    static bool last_relay_state = false;
    static TickType_t last_state_change = 0;
    const TickType_t DEBOUNCE_TIME = pdMS_TO_TICKS(2000);

    while (1)
    {

        task_watchdog_feed();
        // Update activity tracking
        if (sys_state.inverter.inverter_active || sys_state.inverter.connected)
            sys_state.flags.last_power_event = xTaskGetTickCount();

        // Check for inactivity timeout
        if ((xTaskGetTickCount() - sys_state.flags.last_power_event) >
            pdMS_TO_TICKS(30 * 60 * 1000))
        {
            ESP_LOGI("POWER_TASK", "Entering deep sleep");
            enter_deep_sleep(3600);
            // Never returns from here
        }

        // ✅ CRITICAL TEMP CHECK - Separate from relay logic
        // Note: This is for later version of the code
        // Reason: No temperature sensor currently, but when implemented, we want to ensure that the relay control logic is not nested inside the temperature check. This allows the system to still switch to battery mode if AC fails, even if the temperature is high (but not critical). The critical temp check will only trigger a shutdown if it exceeds the threshold, but won't prevent relay switching in non-critical conditions.
        // if (sys_state.inverter.temperature > 90.0f)
        // {
        //     ESP_LOGE("POWER_TASK", "CRITICAL TEMP: %.1f°C - SHUTTING DOWN!",
        //              sys_state.inverter.temperature);
        //     lcd_show_fault("Critical Temp!  ", "Shutting Down...");
        //     vTaskDelay(pdMS_TO_TICKS(3000));
        //     perform_system_restart(false);
        //     // Execution never reaches here
        // }

        // ✅ RELAY CONTROL - Now at correct level (NOT nested in temp check)
        bool new_relay_state;
        if (sys_state.inverter.connected &&
            !(sys_state.error.error_flags & ERR_AC_FAULT))
        {
            new_relay_state = true; // AC source available
        }
        else
        {
            if (!(sys_state.error.error_flags &
                  (ERR_OVER_TEMP | ERR_OVERLOAD | ERR_LOW_BAT | ERR_HIGH_BAT |
                   ERR_BATTERY_VOLTAGE)))
            {
                new_relay_state = false; // Use inverter (no errors)
            }
            else
            {
                new_relay_state = last_relay_state; // Keep current state
            }
        }

        // Toggle relay if state changed
        if (new_relay_state != last_relay_state)
        {
            TickType_t now = xTaskGetTickCount();
            if ((now - last_state_change) > DEBOUNCE_TIME)
            {
                gpio_set_level(GPIO_POWER_RELAY, new_relay_state ? 1 : 0);
                sys_state.inverter.inverter_active = !new_relay_state;
                last_relay_state = new_relay_state;
                last_state_change = now;

                ESP_LOGI("POWER_TASK", "Relay: %s (%s)",
                         new_relay_state ? "AC" : "INVERTER",
                         new_relay_state ? "Grid connected" : "Battery mode");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void check_protections(void)
{
    uint32_t now_ms =
        xTaskGetTickCount() * portTICK_PERIOD_MS;

    sys_state.error.error_flags &=
        (ERR_EEPROM | ERR_FAN_FAIL);

    if (!lcd_is_startup_active() && sys_state.adc_data_valid)
    {
        protection_update(
            PROT_QUANTITY_BATTERY_VOLTAGE,
            sys_state.inverter.battery.voltage,
            now_ms);

        /* The AC input cannot be judged until its scaling can express the
         * trip window. Judging it anyway reads as a permanent under-voltage
         * and shut the output down after every boot. */
        if (protection_range_covers(PROT_QUANTITY_AC_VOLTAGE,
                                    adc_manager_ac_full_scale_v()))
        {
            protection_update(
                PROT_QUANTITY_AC_VOLTAGE,
                sys_state.inverter.over_under_voltage,
                now_ms);
        }
        else
        {
            static bool ac_skip_reported = false;
            if (!ac_skip_reported)
            {
                ac_skip_reported = true;
                ESP_LOGW("PROTECTION", "AC voltage protection inactive: input full scale "
                                       "%.1f V cannot reach the trip thresholds",
                         adc_manager_ac_full_scale_v());
            }
        }

        protection_update(
            PROT_QUANTITY_OUTPUT_CURRENT,
            sys_state.inverter.output_current,
            now_ms);

        protection_update(
            PROT_QUANTITY_TEMPERATURE,
            sys_state.inverter.temperature,
            now_ms);
    }

    static uint32_t last_battery_update_ms = 0;
    if (last_battery_update_ms == 0)
    {
        last_battery_update_ms = now_ms;
    }
    float battery_dt_seconds = (now_ms - last_battery_update_ms) / 1000.0f;
    last_battery_update_ms = now_ms;

    if (battery_dt_seconds > 0.0f)
    {
        battery_estimator_update(
            &bat_estimate,
            sys_state.inverter.battery.voltage,
            sys_state.inverter.output_current,
            battery_dt_seconds);
    }

    uint32_t fan_rpm = post_fan_get_rpm();
    sys_state.fan.speed = (float)fan_rpm;
    sys_state.fan.connected = (fan_rpm >= (uint32_t)FAN_SPEED_THRESHOLD_RPM);

    if (sys_state.fan.connected == false)
    {
        // negate system not ready
        sys_state.error.error_flags |= ERR_FAN_FAIL;
    }

    if (sys_state.inverter.temperature > 70.0f &&
        !sys_state.fan.connected)
    {
        sys_state.error.error_flags |=
            ERR_FAN_FAIL;
    }
    else
    {
        sys_state.error.error_flags &=
            ~ERR_FAN_FAIL;
    }
}

void update_led_status()
{
    // Status LED (green) – indicate whether inverter is active or AC connected
    if (sys_state.inverter.inverter_active)
    {
        update_led(LED_STATUS, 100); // Green: Inverter active
    }
    else if (sys_state.inverter.connected)
    {
        update_led(LED_STATUS, 100); // Green: AC connected
    }
    else
    {
        update_led(LED_STATUS, 0); // Off: Neither active
    }

    // Error LEDs

    // Temperature or Fan Failure Error LED (Yellow/Orange)
    if (sys_state.error.error_flags & (ERR_OVER_TEMP | ERR_FAN_FAIL | ERR_SYSTEM_FAILURE))
    {
        blink_led(LED_ERROR, 200, 200, 2); // Blink twice: Temp or Fan error
    }
    else
    {
        update_led(LED_ERROR, 0); // Off
    }

    // Battery Voltage Error LED (Blue)
    if (sys_state.error.error_flags & (ERR_LOW_BAT | ERR_HIGH_BAT | ERR_BATTERY_VOLTAGE))
    {
        blink_led(LED_ERROR, 200, 200, 2); // Blink twice: Battery error
    }
    else
    {
        update_led(LED_ERROR, 0); // Off
    }

    // Optional: Blinking or flashing logic for critical errors
    // E.g., if temperature is too high, blink TEMP LED
    if (sys_state.error.error_flags & (ERR_OVER_TEMP | ERR_FAN_FAIL | ERR_SYSTEM_FAILURE))
    {
        static uint32_t last_blink_time = 0;
        if ((xTaskGetTickCount() - last_blink_time) > pdMS_TO_TICKS(500))
        {
            blink_led(LED_ERROR, 200, 200, 2); // Blink twice for active error
            last_blink_time = xTaskGetTickCount();
        }
    }
}

/**
 * @brief Initialize click detection system
 */
void click_detection_init()
{
    for (int i = 0; i < BUTTON_MAX_CLICK_COUNT; i++)
    {
        g_click_detectors[i].click_count = 0;
        g_click_detectors[i].first_click_time = 0;
        g_click_detectors[i].last_release_time = 0;
        g_click_detectors[i].waiting_for_timeout = false;
        g_click_detectors[i].button_id = (button_id_t)i;
    }
    printf("Click detection system initialized\n");
}
// Timing constants for click detection
#define CLICK_TIMEOUT_MS 400 // Max time between clicks for multi-click detection

// Update menu screen header for 16x2 LCD - MAIN UPDATE FUNCTION
/**
 * @brief Update 16x2 LCD with current menu and selection
 */
/* ── lcd_update_menu_screen() ───────────────────────────────────────────── */
void lcd_update_menu_screen(void)
{
    show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
}

void update_lcd_activity_state(void)
{
    xSemaphoreTake(sys_state_mutex, portMAX_DELAY);

    /* Copy activity state to LCD render state */
    sys_lcd.last_user_activity = sys_state.flags.last_user_activity;
    sys_lcd.inverter_active = sys_state.inverter.inverter_active;
    sys_lcd.inverter_connected = sys_state.inverter.connected;

    /* Determine if we should cycle sub-pages */
    bool on_main_screen = (sys_lcd.screen == LCD_SCREEN_MAIN);
    bool inverter_idle = !sys_state.inverter.inverter_active &&
                         !sys_state.inverter.connected;

    TickType_t now_ticks = xTaskGetTickCount();
    uint32_t idle_time_ms = (now_ticks - sys_state.flags.last_user_activity) *
                            portTICK_PERIOD_MS;
    bool user_idle = (idle_time_ms > 5000);

    sys_lcd.should_cycle_subpages = on_main_screen && inverter_idle && user_idle;

    xSemaphoreGive(sys_state_mutex);

    /* Keep the physical status LED aligned with the authoritative inverter
     * state even after transient event patterns or display updates. */
    led_set_inverter_active(sys_lcd.inverter_active);
}

// Special characters for 16x2 LCD
#define CHAR_SELECTED 0x3E // >

// Get menu items for current state
void lcd_show_monitoring_detail(const char *label, float value,
                                const char *unit)
{
    char l[LCD_LINE_SIZE], v[LCD_LINE_SIZE];
    snprintf(l, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, label ? label : "");
    snprintf(v, LCD_LINE_SIZE, "%.2f %-6.6s", value, unit ? unit : "");
    lcd_show_monitor_detail(l, v);
}

void menu_navigate_down(void)
{
    int num_items = 0;
    const menu_item_t *items = get_menu_items(sys_state.menu_state, &num_items);
    if (!items || num_items == 0)
        return;

    sys_state.menu_selection = (sys_state.menu_selection + 1) % num_items;
    if (sys_state.menu_selection >= num_items)
        sys_state.menu_selection = 0;
    sys_state.last_activity_time = esp_timer_get_time() / 1000;
}

/*==============================================================================
  CONVENIENCE: switch to menu screen with freshly-built rows
==============================================================================*/
void menu_navigate_up(void)
{
    int num_items = 0;
    const menu_item_t *items = get_menu_items(sys_state.menu_state, &num_items);
    if (!items || num_items == 0)
        return;

    sys_state.menu_selection = (sys_state.menu_selection - 1 + num_items) % num_items;
    sys_state.last_activity_time = esp_timer_get_time() / 1000;
}

void menu_go_back(void)
{
    switch (sys_state.menu_state)
    {
    case MENU_NONE:
        // Already at main screen, nothing to do
        break;
    case MENU_SETTINGS:
    case MENU_MONITORING:
    case MENU_DIAGNOSTIC:
    case MENU_WIFI_CONFIG:
    case MENU_OTA:
    {
        int main_menu_count = 0;
        (void)get_menu_items(MAIN_MENU, &main_menu_count);
        sys_state.menu_state = MAIN_MENU;
        sys_state.menu_selection = 0;
        sys_state.max_menu_items = (uint8_t)main_menu_count;
        break;
    }
    default:
        sys_state.menu_state = MENU_NONE;
        break;
    }
    printf("Menu back to: %d\n", sys_state.menu_state);
}

float esp_cpu_get_usage_percent()
{
    // Do the mathematics here
    // return CPU usage percentage
    return 42.0f; // Placeholder value
}

void diagnostic_update_task(void *pv)
{
    if (!task_watchdog_register("diagnostic_update_task"))
    {
        /* A TWDT task must not continue unprotected. */
        vTaskDelete(NULL);
        return;
    }
    while (1)
    {
        task_watchdog_feed();
        diag_data.uptime_seconds++;
        diag_data.cpu_load = esp_cpu_get_usage_percent(); // If you have CPU metrics
        diag_data.temperature = sys_state.inverter.temperature;
        const size_t heap_total = heap_caps_get_total_size(MALLOC_CAP_8BIT);
        const size_t heap_free = heap_caps_get_free_size(MALLOC_CAP_8BIT);
        diag_data.ram_usage = heap_total > 0U
                                  ? ((double)(heap_total - (heap_free > heap_total ? heap_total : heap_free)) *
                                     100.0 / (double)heap_total)
                                  : 0.0;
        diag_data.system_ok = (diag_data.temperature < 75.0);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void reload_default_settings(void)
{
    const char *TAG = "Default_config";
    sys_state.inverter.output_voltage = 230.0f;
    sys_state.inverter.output_frequency = 50.0f;
    sys_state.current_limit = 10.0f;
    sys_state.temperature_limit = 70.0f;
    sys_state.system_timeout = 60;

    sys_state.wifi.enabled = false;
    sys_state.wifi.auto_reconnect = true;
    sys_state.wifi.auto_enable = false;
    sys_state.wifi.ssid[0] = '\0';
    sys_state.wifi.password[0] = '\0';

    ESP_LOGI(TAG, "Default configuration loaded into RAM.");
}

#define LOG_TAG "LOG_MANAGER"
#define MAX_ERROR_LOG_ENTRIES 10

static error_log_entry_t error_log_ring[MAX_ERROR_LOG_ENTRIES];
static uint8_t error_log_head = 0;  // next write index (wraps)
static uint8_t error_log_count = 0; // total entries (capped at MAX_ERROR_LOG_ENTRIES)

/**
 * @brief Record a fault in the ring buffer and update the singleton description.
 *
 * Call this wherever log_error_to_nvs() is called so the in-RAM log stays
 * in sync with NVS. Overwrites the oldest entry once the buffer is full.
 *
 * @param code        system_errors_t cast to uint8_t
 * @param description Short human-readable string (truncated to 31 chars)
 */
void error_log_record(uint8_t code, const char *description)
{
    // Write into ring buffer
    error_log_entry_t *slot = &error_log_ring[error_log_head];
    slot->error_code = code;
    slot->timestamp_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    strncpy(slot->description, description ? description : "?", sizeof(slot->description) - 1);
    slot->description[sizeof(slot->description) - 1] = '\0';

    error_log_head = (error_log_head + 1) % MAX_ERROR_LOG_ENTRIES;
    if (error_log_count < MAX_ERROR_LOG_ENTRIES)
        error_log_count++;

    // Mirror into singleton for quick access
    strncpy(sys_state.error.last_error_msg, slot->description,
            sizeof(sys_state.error.last_error_msg) - 1);
    sys_state.error.last_error_msg[sizeof(sys_state.error.last_error_msg) - 1] = '\0';

    /* Keep the legacy error_record() call sites connected to the same
     * persistent history consumed by the diagnostic LCD. */
    fault_log_add(FAULT_SEV_FAULT, FAULT_SRC_OTHER, (float)code,
                  description ? description : "Unspecified error");
}

/**
 * @brief Get the most recent log entry, or NULL if none exist.
 */
const error_log_entry_t *error_log_get_latest(void)
{
    if (error_log_count == 0)
        return NULL;

    // head points to the NEXT write slot, so latest = head - 1 (wrapped)
    uint8_t latest = (error_log_head + MAX_ERROR_LOG_ENTRIES - 1) % MAX_ERROR_LOG_ENTRIES;
    return &error_log_ring[latest];
}

/**
 * @brief Clear all log entries (call from erase_all_logs()).
 */
void error_log_clear(void)
{
    memset(error_log_ring, 0, sizeof(error_log_ring));
    error_log_head = 0;
    memset(sys_state.error.last_error_msg, 0, sizeof(sys_state.error.last_error_msg));
    strncpy(sys_state.error.last_error_msg, "No logs",
            sizeof(sys_state.error.last_error_msg) - 1);
    (void)fault_log_clear();
}

/* ── calibration_reset() ────────────────────────────────────────────────── */
void calibration_reset(void)
{
    ESP_LOGI(TAG_SYS, "Resetting ADC calibration to defaults");

    atomic_store(&sys_lcd.factory_reset.phase, FACTORY_PHASE_PROGRESS);
    atomic_store(&sys_lcd.factory_reset.progress_pct, 0);

    /* Step 1: reset in-RAM calibration values (fast, no I/O) */
    for (int i = 0; i < ADC_CHANNEL_USE; i++)
    {
        adc_calibration[i].calibration_values[0] = 0.0f; // Offset
        adc_calibration[i].calibration_values[1] = 1.0f; // Gain
        adc_calibration[i].calibrated = false;
        adc_calibration[i].calibration_mode = false;
    }
    atomic_store(&sys_lcd.factory_reset.progress_pct, 40);
    vTaskDelay(pdMS_TO_TICKS(150));

    /* Step 2: persist the reset calibration blob to NVS.
     * Uses the same "adc_cal" key under NVS_NS_SYSTEM as save_calibration(),
     * so this does not touch settings or battery profile keys stored in
     * the same namespace. */
    nvs_handle_t h;
    esp_err_t err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READWRITE, &h);
    if (err == ESP_OK)
    {
        err = nvs_set_blob(h, "adc_cal", adc_calibration, sizeof(adc_calibration));
        if (err == ESP_OK)
        {
            err = nvs_commit(h);
        }
        storage_nvs_close(h);

        if (err != ESP_OK)
        {
            ESP_LOGE(TAG_SYS, "Failed to save reset calibration: %s", esp_err_to_name(err));
            atomic_store(&sys_lcd.factory_reset.phase, FACTORY_PHASE_CONFIRM);
            lcd_flash_info("Reset Failed!   ", "                ", 1500);
            return;
        }
    }
    else
    {
        ESP_LOGW(TAG_SYS, "Failed to open NVS for calibration reset: %s", esp_err_to_name(err));
        atomic_store(&sys_lcd.factory_reset.phase, FACTORY_PHASE_CONFIRM);
        lcd_flash_info("Reset Failed!   ", "                ", 1500);
        return;
    }
    atomic_store(&sys_lcd.factory_reset.progress_pct, 100);
    vTaskDelay(pdMS_TO_TICKS(200));

    update_buzzer(1000, 50);
    vTaskDelay(pdMS_TO_TICKS(150));
    buzzer_off();

    sys_state.power_button_sequence_count = 0;
    /* Only the calling task decides DONE, and only after the work above
     * has actually completed — not the draw path. */
    atomic_store(&sys_lcd.factory_reset.phase, FACTORY_PHASE_DONE);
    ESP_LOGI(TAG_SYS, "ADC calibration reset to defaults");
}

typedef struct
{
    int last_selection;
    int visible_start;
    uint32_t last_scroll_time;
    uint32_t last_anim_time;
    uint8_t text_offset[LCD_ROWS];
} lcd_menu_render_t;

static inline uint32_t time_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

#define MENU_INDICATOR_MIN_ITEMS 3 // show "cur/total" only when 3+ items
#define MENU_INDICATOR_MAX_LEN 6   // max chars for indicator e.g. "10/10\0"
#define MENU_ARROW '>'
#define MENU_INDENT ' '

/**
 * @brief Draw current and next menu item on a 16×2 LCD with position indicator.
 *
 * Layout (16 chars per row):
 *   Row 0: ">Label__________"   (selected item, left-justified, arrow prefix)
 *   Row 1: " Label______2/5 "   (next item + position counter when ≥3 items)
 *
 * @param menu_state  Active menu whose item list will be looked up.
 * @param selection   Index of the currently highlighted item (0-based).
 *                    Clamped internally if out of range.
 */
/* ── lcd_draw_menu_scroll() ─────────────────────────────────────────────── */
/* All callers of lcd_draw_menu_scroll() replaced by show_menu_screen().    */
/* This wrapper keeps any remaining direct calls compiling.                  */
void lcd_draw_menu_scroll(menu_state_t menu_st, int selection)
{
    show_menu_screen(menu_st, selection);
}

// == == == == == == == == == == == == == == == == == == == == == == == == == == == == == == == == == == == == == ==
// VALUE EDIT MODE DISPLAY
// ============================================================================

/* Geometry-aware value-edit label helper is defined with the other display helpers below. */
static const char *value_edit_display_label(const value_edit_context_t *config);

// Display value edit mode screen while editing
/* ── lcd_show_value_edit_screen() ──────────────────────────────────────── */
void lcd_show_value_edit_screen(void)
{
    value_edit_context_t *config = get_current_value_config();
    if (!config)
    {
        lcd_show_value_edit("Error: No param ", "                ", false);
        return;
    }

    char v[LCD_LINE_SIZE];
    switch (config->edit_type)
    {
    case VALUE_EDIT_NUMERIC:
        snprintf(v, LCD_LINE_SIZE, "%.*f %-11.11s", config->decimal_places,
                 config->current_value, config->unit ? config->unit : "");
        break;
    case VALUE_EDIT_BOOL:
        snprintf(v, LCD_LINE_SIZE, "%-*s", LCD_COLS, config->current_value != 0.0f ? "ON" : "OFF");
        break;
    case VALUE_EDIT_SELECT:
        snprintf(v, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS,
                 config->options[config->selection_index]);
        break;
    default:
        snprintf(v, LCD_LINE_SIZE, "%-*s", LCD_COLS, "");
        break;
    }
    lcd_show_value_edit(value_edit_display_label(config),
                        v, sys_state.pending_confirmation);
}

/* ── lcd_show_bt_connecting_screen() ───────────────────────────────────── */
void lcd_show_bt_connecting_screen(const char *device_name)
{
    char r1[LCD_LINE_SIZE];
    snprintf(r1, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, device_name ? device_name : "");
    lcd_show_wifi_connecting(device_name ? device_name : "", -127);
    /* reuse wifi_connecting screen — same layout */
}

/* ── lcd_show_factory_reset_screen() ───────────────────────────────────── */
void lcd_show_factory_reset_screen(void)
{
    lcd_show_factory_confirm();

    button_event_info_t ev;
    bool waiting = true;
    int64_t entry = esp_timer_get_time() / 1000;

    while (waiting)
    {
        if (xQueueReceive(button_event_queue, &ev, pdMS_TO_TICKS(50)) == pdTRUE)
        {
            if (ev.event == BUTTON_EVENT_CLICK)
            {
                switch (ev.button_id)
                {
                case BTN_ENTER:
                    lcd_show_factory_progress(0);
                    perform_factory_reset();
                    lcd_show_factory_done();
                    vTaskDelay(pdMS_TO_TICKS(1000));
                    sys_state.menu_state = MAIN_MENU;
                    show_menu_screen(MAIN_MENU, 0);
                    waiting = false;
                    break;
                case BTN_BACK:
                    lcd_flash_info("Cancelled       ", "                ", 800);
                    sys_state.menu_state = MAIN_MENU;
                    show_menu_screen(MAIN_MENU, 0);
                    waiting = false;
                    break;
                default:
                    break;
                }
            }
        }
        if ((esp_timer_get_time() / 1000 - entry) > 15000)
        {
            lcd_flash_info("Timeout         ", "                ", 800);
            sys_state.menu_state = MAIN_MENU;
            show_menu_screen(MAIN_MENU, 0);
            waiting = false;
        }
    }
}

/* ── lcd_show_bt_edit_screen() ──────────────────────────────────────────── */
void lcd_show_bt_edit_screen(const char *label, const char *value)
{
    char l[LCD_LINE_SIZE], v[LCD_LINE_SIZE];
    snprintf(l, LCD_LINE_SIZE, "%s:", label ? label : "");
    if (value && strlen(value) > LCD_COLS)
    {
        snprintf(v, LCD_LINE_SIZE, "%-15.15s>", value);
    }
    else
    {
        snprintf(v, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, value ? value : "");
    }
    lcd_show_value_edit(l, v, false);
}

/* ── lcd_show_value_saved_screen() ─────────────────────────────────────── */
void lcd_show_value_saved_screen(void)
{
    /* The caller has already committed the value and refreshed its parent
     * menu; avoid covering that live state with a redundant success flash. */
}

/* ── lcd_show_value_canceled_screen() ──────────────────────────────────── */
void lcd_show_value_canceled_screen(void)
{
    lcd_flash_cancelled();
}

// ============================================================================
// COMPLETE MENU REFRESH (Call this from button handlers)
// ============================================================================

// Enter detail view (call when showing monitoring/diagnostic details)
void enter_detail_view(menu_state_t parent_menu, int parent_selection)
{
    /* Snapshot the real inverter state now, before enter_diagnostic_mode()
     * or anything else overwrites it with INVERTER_DIAGNOSTIC. */
    sys_state.pre_detail_inverter_state = sys_state.inverter.inverter_state;

    sys_state.in_detail_view = true;
    sys_state.detail_parent_menu = parent_menu;
    sys_state.detail_parent_selection = parent_selection;

    ets_printf("enter_detail_view: menu=%d sel=%d saved_inv=%d\n",
               parent_menu, parent_selection,
               sys_state.pre_detail_inverter_state);
}

/* ── exit_detail_view() ─────────────────────────────────────────────────── */
void exit_detail_view(void)
{
    if (!sys_state.in_detail_view)
        return;

    sys_state.in_detail_view = false;
    sys_state.inverter.inverter_state = sys_state.pre_detail_inverter_state;
    sys_state.menu_state = sys_state.detail_parent_menu;
    sys_state.menu_selection = sys_state.detail_parent_selection;

    show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
}

/* ── enter_submenu() ────────────────────────────────────────────────────── */
void enter_submenu(menu_state_t new_state)
{
    push_menu_history(sys_state.menu_state, sys_state.menu_selection);
    sys_state.menu_state = new_state;
    sys_state.menu_selection = 0;
    show_menu_screen(new_state, 0);
}

// Helper functions for menu history management
/* ── inverter_power_on() ────────────────────────────────────────────────── */
static const char *INV_TAG = "INVERTER";

void post_button_click_event(void)
{
    system_event_t evt = {0};
    evt.category = EVENT_CATEGORY_BUTTON;
    evt.action = EVENT_ACTION_PRESSED;
    evt.source = EVENT_SOURCE_BUTTON;
    evt.priority = EVENT_PRIORITY_LOW;
    evt.timestamp = xTaskGetTickCount();

    if (!system_event_post(&evt))
    {
        ESP_LOGW(APP_TAG, "Failed to post button press event to dispatcher");
    }
    else
    {
        ESP_LOGD(APP_TAG, "Button press event posted to dispatcher");
    }
}

static void post_inverter_power_event(bool powered_on)
{
    system_event_t evt = {0};
    evt.category = EVENT_CATEGORY_SYSTEM;
    evt.action = powered_on ? EVENT_ACTION_ON : EVENT_ACTION_OFF;
    evt.source = EVENT_SOURCE_SYSTEM;
    evt.priority = EVENT_PRIORITY_NORMAL;
    evt.timestamp = xTaskGetTickCount();
    system_event_post(&evt);
}

static void post_inverter_fault_event(void)
{
    system_event_t evt = {0};
    evt.category = EVENT_CATEGORY_SYSTEM;
    evt.action = EVENT_ACTION_ERROR;
    evt.source = EVENT_SOURCE_SYSTEM;
    evt.priority = EVENT_PRIORITY_CRITICAL;
    evt.timestamp = xTaskGetTickCount();
    system_event_post(&evt);
}

static void post_inverter_success_event(void)
{
    system_event_t evt = {0};
    evt.category = EVENT_CATEGORY_SYSTEM;
    evt.action = EVENT_ACTION_SUCCESS;
    evt.source = EVENT_SOURCE_SYSTEM;
    evt.priority = EVENT_PRIORITY_NORMAL;
    evt.timestamp = xTaskGetTickCount();
    system_event_post(&evt);
}

static void post_factory_reset_event(bool success)
{
    system_event_t evt = {0};
    evt.category = EVENT_CATEGORY_FACTORY_RESET;
    evt.action = success ? EVENT_ACTION_SUCCESS : EVENT_ACTION_ERROR;
    evt.source = EVENT_SOURCE_SYSTEM;
    evt.priority = success ? EVENT_PRIORITY_NORMAL : EVENT_PRIORITY_CRITICAL;
    evt.timestamp = xTaskGetTickCount();
    system_event_post(&evt);
}

void inverter_emergency_disable(fault_source_t source, float value,
                                const char *reason)
{
    ESP_LOGE(INV_TAG, "Emergency output disable: %s", reason ? reason : "unknown");
    inverter_set_current_limit(0.0f);
    inverter_set_output_voltage(0.0f);
    const esp_err_t relay_err = gpio_set_level(GPIO_POWER_RELAY, 0);
    if (relay_err != ESP_OK)
    {
        ESP_LOGE(INV_TAG, "Emergency relay open failed: %s",
                 esp_err_to_name(relay_err));
    }
    sys_state.output_enabled = false;
    sys_state.inverter.inverter_active = false;
    sys_state.inverter.inverter_state = INVERTER_FAULT;
    /* Only the generic flag here: the protection engine already raised the
     * flag that belongs to the quantity which tripped. */
    sys_state.error.error_flags |= ERR_SYSTEM_FAILURE;
    led_set_inverter_active(false);
    fault_log_add(FAULT_SEV_CRITICAL, source, value,
                  reason ? reason : "Emergency output disable");
    system_diagnostics_record_fault(
        (uint32_t)sys_state.error.error_flags,
        sys_state.inverter.battery.voltage,
        (uint32_t)(esp_timer_get_time() / 1000ULL));
    post_inverter_fault_event();
}

void inverter_power_on(void)
{
    set_last_start_error(INVERTER_START_ERROR_NONE, "No start error");
    if (!check_safety_conditions())
    {
        sys_state.inverter.inverter_state = INVERTER_FAULT;
        sys_state.inverter.inverter_active = false;
        sys_state.output_enabled = false;
        led_set_inverter_active(false);
        inverter_show_last_start_error();
        post_buzzer_event(false);
        post_inverter_fault_event();
        ESP_LOGW(INV_TAG, "Inverter start blocked: E%03X - %s",
                 (unsigned)inverter_get_last_start_error_code() & 0x0FFFU,
                 inverter_get_last_start_error_reason());
        return;
    }

    sys_state.inverter.inverter_state = INVERTER_STARTING;
    sys_state.inverter.inverter_active = false;
    sys_state.output_enabled = false;

    inverter_set_output_voltage(220);
    vTaskDelay(pdMS_TO_TICKS(300));
    inverter_set_output_frequency(sys_state.inverter.output_frequency);
    vTaskDelay(pdMS_TO_TICKS(300));

    /* Show startup sequence via lcd_writer */
    for (int i = 0; i <= 100; i += 10)
    {
        lcd_show_startup_progress((uint8_t)i);
        vTaskDelay(pdMS_TO_TICKS(INVERTER_STARTUP_STEP_DELAY_MS));
    }

    inverter_set_current_limit(sys_state.current_limit);

    esp_err_t err = gpio_set_level(GPIO_POWER_RELAY, 1);
    if (err != ESP_OK)
    {
        ESP_LOGE(INV_TAG, "Relay set failed: %s", esp_err_to_name(err));
        sys_state.inverter.inverter_state = INVERTER_FAULT;
        sys_state.inverter.inverter_active = false;
        led_set_inverter_active(false);
        sys_state.error.error_flags |= ERR_SYSTEM_FAILURE;
        set_last_start_error(INVERTER_START_ERROR_RELAY,
                             "Power relay control failed");
        inverter_show_last_start_error();
        post_buzzer_event(false);
        post_inverter_fault_event();
        return;
    }

    sys_state.inverter.inverter_state = INVERTER_ON;
    sys_state.inverter.inverter_active = true;
    sys_state.output_enabled = true;
    led_set_inverter_active(true);
    sys_state.menu_state = MENU_NONE;
    go_to_main_screen();
    post_inverter_power_event(true);
    ESP_LOGI(INV_TAG, "Inverter powered on");
}

/* ── shutdown_inverter() ────────────────────────────────────────────────── */
void shutdown_inverter(void)
{
    if (sys_state.inverter.inverter_state == INVERTER_OFF)
    {
        ESP_LOGI(INV_TAG, "shutdown_inverter() called but inverter already off, ignoring");
        return;
    }

    lcd_show_shutdown_progress(100, false, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(500));

    if (sys_state.inverter.actual_current > 0.5f)
    {
        lcd_show_shutdown_progress(100, true,
                                   sys_state.inverter.actual_current);
        vTaskDelay(pdMS_TO_TICKS(1500));
    }

    /* Ramp down */
    for (int i = 100; i >= 0; i -= 10)
    {
        lcd_show_shutdown_progress((uint8_t)i, false, 0.0f);
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    inverter_set_output_voltage(0);
    vTaskDelay(pdMS_TO_TICKS(200));

    esp_err_t err = gpio_set_level(GPIO_POWER_RELAY, 0);
    if (err != ESP_OK)
    {
        post_inverter_fault_event();
        ESP_LOGE(INV_TAG, "Relay open failed: %s", esp_err_to_name(err));
        lcd_show_fault("** RELAY FAULT  ", "Restarting...   ");
        vTaskDelay(pdMS_TO_TICKS(1500));
        perform_system_restart(false);
        return;
    }

    post_inverter_power_event(false);
    sys_state.inverter.inverter_state = INVERTER_OFF;
    sys_state.inverter.inverter_active = false;
    led_set_inverter_active(false);
    sys_state.menu_state = MENU_NONE;
    sys_state.error.error_flags &= ~ERR_SYSTEM_FAILURE;
    go_to_main_screen();
    ESP_LOGI(INV_TAG, "Inverter powered off");
}

// Helper functions to apply settings
static void apply_voltage_threshold(float v)
{
    sys_state.settings.voltage_threshold = v;
    inverter_set_output_voltage(v);
}
static void apply_frequency(float v)
{
    sys_state.settings.frequency_range = v;
    inverter_set_output_frequency(v);
}
static void apply_current_limit(float v)
{
    sys_state.settings.current_limit = v;
    sys_state.current_limit = v;
    inverter_set_current_limit(v);
}
static void apply_temperature_limit(float v)
{
    sys_state.settings.temperature_alarm = v;
    sys_state.temperature_limit = v;
    thermal_protection_set_limit(v);
}
static void apply_battery_cutoff(float v)
{
    /* Keep the persistent source of truth and the live protection monitor
     * synchronized. */
    sys_state.battery_profile.cutoff_voltage_v = v;
    sys_state.battery_cutoff = v;
    battery_monitor_set_cutoff(v);
    sync_battery_protection_thresholds();
}
static void apply_wifi(float v)
{
    const esp_err_t err = app_services_set_wifi_enabled(v != 0.0f);
    if (err != ESP_OK)
    {
        ESP_LOGW(APP_TAG, "Wi-Fi preference applied with error: %s", esp_err_to_name(err));
    }
}
static void apply_wifi_auto_rec(float v)
{
    sys_state.wifi.auto_reconnect = (v != 0.0f);
}
/* Preference only: takes effect on the next boot, as the master switch of the
 * boot policy (Wi-Fi comes up only if this is ON and the user last left Wi-Fi
 * ON). The radio itself is still switched by app_services, which owns the
 * Wi-Fi ON/OFF transition and the saved user choice. */
static void apply_wifi_auto_on(float v)
{
    sys_state.wifi.auto_enable = (v != 0.0f);
}
static void apply_bluetooth(float v) { sys_state.bluetooth.enabled = (bool)v; } /* adjust to your actual field */
static void apply_auto_shutdown(float v) { sys_state.display.auto_shutdown_enabled = (uint8_t)v; }
static void apply_scroll_enable(float v) { sys_state.display.scroll_enabled = (uint8_t)v; }

static void apply_sound_enable(float v)
{
    sys_state.sound_enabled = (v != 0.0f);
    if (!sys_state.sound_enabled)
    {
        buzzer_off();
    }
}

static void apply_sound_volume(float v)
{
    if (v < 0.0f)
        v = 0.0f;
    if (v > 100.0f)
        v = 100.0f;
    sys_state.buzzer_volume = (uint8_t)lroundf(v);
}

static void apply_quiet_hours_enable(float v)
{
    sys_state.quiet_hours_enabled = (v != 0.0f);
}

static void apply_quiet_hours_start(float v) { sys_state.quiet_hours_start = (uint8_t)v; }
static void apply_quiet_hours_end(float v) { sys_state.quiet_hours_end = (uint8_t)v; }
static void apply_utc_offset(float v) { sys_state.utc_offset_hours = (int8_t)v; }

/* Both hour and minute are entered as separate menu steps, but each one
 * re-applies the full HH:MM together from whatever's currently in
 * sys_state, so the order the user enters them in doesn't matter --
 * confirming either one sets the clock to (current hour, current
 * minute), not just the field that was just edited. */
static void apply_set_time_hour(float v)
{
    sys_state.manual_time_hour = (uint8_t)v;
    sys_state.time_manually_set = true;
    quiet_hours_set_manual_time(sys_state.manual_time_hour, sys_state.manual_time_minute);
}

static void apply_set_time_minute(float v)
{
    sys_state.manual_time_minute = (uint8_t)v;
    sys_state.time_manually_set = true;
    quiet_hours_set_manual_time(sys_state.manual_time_hour, sys_state.manual_time_minute);
}
static void apply_scroll_speed(float v) { sys_state.display.scroll_speed = (uint8_t)v; }
static void apply_system_timeout(float v)
{
    sys_state.settings.system_timeout = (int32_t)v;
    set_system_timeout((uint32_t)v);
}

/* Battery type change regenerates the active profile at the currently
 * configured voltage/capacity — it must not just overwrite profile_id
 * and leave every derived voltage/current field stale. */
/* Derive protection.c's graduated BATTERY_VOLTAGE thresholds from the
 * active battery profile, which is already scaled for the currently
 * configured chemistry and voltage system (12/24/48V). Without this,
 * protection.c's own load_defaults() leaves BATTERY_VOLTAGE pinned at
 * its hardcoded 24V-class numbers (22.5/21.5/20.5V) regardless of what
 * the inverter is actually configured for. Call this any time
 * sys_state.battery_profile changes: after battery_load_profile() at
 * boot, and after apply_battery_type()/apply_battery_voltage_system()
 * regenerate the profile at runtime. */
static void sync_battery_voltage_state(void)
{
    const uint8_t voltage = (uint8_t)sys_state.battery_profile.nominal_voltage;
    sys_state.inverter.battery_voltage_system = voltage;
    sys_state.battery_voltage_system = voltage;
    sys_state.battery_cutoff = sys_state.battery_profile.cutoff_voltage_v;
}

/* A limit above the ADC's full scale can never trip, so a saturated reading
 * counts as over-voltage (this affects NiMH). */
static float battery_overvoltage_limit_v(const battery_profile_t *p)
{
    return fminf(p->overvoltage_protection_v,
                 adc_manager_battery_saturation_v((float)p->nominal_voltage));
}

static void sync_battery_protection_thresholds(void)
{
    const battery_profile_t *p = &sys_state.battery_profile;
    const float overvoltage_v = battery_overvoltage_limit_v(p);
    protection_thresholds_t t = {
        .warning_high = fminf(p->high_battery_voltage_v, overvoltage_v),
        .derate_high = fminf(p->high_battery_voltage_v, overvoltage_v),
        .fault_high = overvoltage_v,
        .hysteresis_high = 0.5f,
        .warning_low = p->low_voltage_warning_v,
        .derate_low = p->low_voltage_alarm_v,
        .fault_low = p->cutoff_voltage_v,
        .hysteresis_low = 0.5f,
        .has_low_bound = true,
    };
    protection_set_thresholds(PROT_QUANTITY_BATTERY_VOLTAGE, &t);
}

static void apply_battery_type(float v)
{
    if (v < 0.0f || v >= (float)BATTERY_TYPE_COUNT)
    {
        ESP_LOGW("BAT_PROFILE", "Rejected battery type value %.2f", (double)v);
        return;
    }
    const battery_type_t new_type = (battery_type_t)lroundf(v);
    battery_profile_t regenerated;
    if (battery_generate_profile(new_type,
                                 (voltage_system_t)sys_state.battery_profile.nominal_voltage,
                                 sys_state.battery_profile.capacity_ah,
                                 &regenerated))
    {
        regenerated.profile_id = new_type;
        sys_state.battery_profile = regenerated;
        sys_state.inverter.battery_voltage_system =
            (uint8_t)sys_state.battery_profile.nominal_voltage;
        sys_state.battery_voltage_system =
            (uint8_t)sys_state.battery_profile.nominal_voltage;
        sync_battery_estimator_configuration();
        sync_battery_protection_thresholds();
        ESP_LOGI("BAT_PROFILE", "Applied battery type=%u capacity_ah=%.0f voltage=%uV",
                 (unsigned)new_type, (double)sys_state.battery_profile.capacity_ah,
                 (unsigned)sys_state.battery_profile.nominal_voltage);
    }
}



/* Voltage system change regenerates the active profile at the currently
 * configured battery type/capacity, scaled to the new nominal voltage.
 * 'v' is the select's 0..N-1 index, not the raw voltage -- must go
 * through voltage_system_values[] rather than being cast directly. */
static void sync_battery_estimator_configuration(void)
{
    const battery_profile_t *p = &sys_state.battery_profile;
    battery_estimator_reconfigure(&bat_estimate,
                                  p->chemistry,
                                  (float)p->nominal_voltage,
                                  p->capacity_ah);
}

static void apply_battery_capacity(float v)
{
    if (!isfinite(v) ||
        v < (float)BATTERY_CAPACITY_MIN_AH ||
        v > (float)BATTERY_CAPACITY_MAX_AH)
    {
        ESP_LOGW("BAT_PROFILE", "Rejected invalid capacity edit: %.2fAh", (double)v);
        return;
    }

    const battery_type_t type = (battery_type_t)sys_state.battery_profile.profile_id;
    const voltage_system_t voltage =
        (voltage_system_t)sys_state.battery_profile.nominal_voltage;
    const float previous_cutoff = sys_state.battery_profile.cutoff_voltage_v;
    const uint16_t capacity = (uint16_t)lroundf(v);
    battery_profile_t regenerated;

    if (!battery_generate_profile(type, voltage, capacity, &regenerated))
    {
        ESP_LOGE("BAT_PROFILE", "Could not regenerate profile for capacity=%uAh",
                 (unsigned)capacity);
        return;
    }

    /* Preserve the user's cutoff only if it remains safe for this profile. */
    const float cutoff_max = regenerated.recharge_voltage_v - 0.3f;
    if (previous_cutoff >= regenerated.cutoff_voltage_min_v &&
        previous_cutoff <= cutoff_max &&
        previous_cutoff <= regenerated.high_battery_voltage_v)
    {
        regenerated.cutoff_voltage_v = previous_cutoff;
    }

    sys_state.battery_profile = regenerated;
    sync_battery_voltage_state();
    sync_battery_estimator_configuration();
    sync_battery_protection_thresholds();
    ESP_LOGI("BAT_PROFILE", "Battery capacity applied: %uAh",
             (unsigned)capacity);
}

static void apply_battery_voltage_system(float v)
{
    int index = (int)v;
    if (index < 0 || index >= BATTERY_VOLTAGE_SYSTEM_OPTION_COUNT)
        return;

    voltage_system_t new_voltage = voltage_system_values[index];
    battery_profile_t regenerated;
    if (battery_generate_profile((battery_type_t)sys_state.battery_profile.profile_id,
                                 new_voltage,
                                 sys_state.battery_profile.capacity_ah,
                                 &regenerated))
    {
        sys_state.battery_profile = regenerated;
        sys_state.battery_profile.nominal_voltage = new_voltage;
        sys_state.inverter.battery_voltage_system = (uint8_t)new_voltage;
        sys_state.battery_voltage_system = (uint8_t)new_voltage;
        sync_battery_estimator_configuration();
        sync_battery_protection_thresholds();
    }
}

/* ── enter_diagnostic_mode() ────────────────────────────────────────────── */
void enter_diagnostic_mode(void)
{
    xSemaphoreTake(sys_state_mutex, pdMS_TO_TICKS(SYS_STATE_MUTEX_TIMEOUT_MS));
    sys_state.inverter.previous_inverter_state = sys_state.inverter.inverter_state;
    sys_state.inverter.inverter_state = INVERTER_DIAGNOSTIC;
    sys_state.menu_state = MENU_DIAGNOSTIC;
    sys_state.menu_selection = 0;
    xSemaphoreGive(sys_state_mutex);

    /* Entry animation via flash messages */
    lcd_flash_info("Entering Diag.  ", "Please wait.    ", 500);
    vTaskDelay(pdMS_TO_TICKS(500));
    lcd_flash_info("Entering Diag.  ", "Please wait..   ", 500);
    vTaskDelay(pdMS_TO_TICKS(500));
    lcd_flash_info("Entering Diag.  ", "Please wait...  ", 500);
    vTaskDelay(pdMS_TO_TICKS(500));

    show_menu_screen(MENU_DIAGNOSTIC, 0);
}

/* ── exit_diagnostic_mode() ─────────────────────────────────────────────── */
void exit_diagnostic_mode(void)
{
    lcd_flash_info(" Exiting Diag.. ", "                ", 1500);
    vTaskDelay(pdMS_TO_TICKS(1500));

    xSemaphoreTake(sys_state_mutex, pdMS_TO_TICKS(SYS_STATE_MUTEX_TIMEOUT_MS));
    sys_state.inverter.inverter_state = sys_state.inverter.previous_inverter_state;
    sys_state.menu_state = MENU_NONE;
    sys_state.menu_selection = 0;
    sys_state.value_edit_mode = false;
    xSemaphoreGive(sys_state_mutex);

    go_to_main_screen();
    ESP_LOGI(INV_TAG, "Diagnostic mode exited");
}

/* ── lcd_draw_diagnostics_screen() ─────────────────────────────────────── */
void lcd_draw_diagnostics_screen(uint8_t index)
{
    int item_count = 0;
    const menu_item_t *items = get_menu_items(MENU_DIAGNOSTIC, &item_count);
    if (!items || item_count == 0 || index >= (uint8_t)item_count)
    {
        lcd_show_diagnostic_detail("  Diag Error    ", "Bad item index  ");
        return;
    }

    const char *label = items[index].label ? items[index].label : "(no label)";
    char row0[LCD_LINE_SIZE], row1[LCD_LINE_SIZE];
    snprintf(row0, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, label);

    switch (index)
    {
    case 0: /* System Status */
    {
        /*
         * Row 1 layout (16 chars):
         *   "OK  HB:12345    "   <- system ok,  heartbeat count
         *   "FLT HB:12345   !"   <- fault,      heartbeat count
         */
        uint32_t hb = lcd_watchdog_get_heartbeat();
        uint32_t last_ms = lcd_watchdog_last_feed_ms();
        uint32_t now_ms_val = (uint32_t)(esp_timer_get_time() / 1000);
        uint32_t age_ms = (last_ms > 0) ? (now_ms_val - last_ms) : 0;

        bool lcd_alive = (age_ms < LCD_HEARTBEAT_TIMEOUT_MS);

        snprintf(row1, LCD_LINE_SIZE, "%s HB:%-6lu%s",
                 (diag_data.system_ok && lcd_alive) ? "OK " : "FLT",
                 (unsigned long)(hb % 999999),
                 lcd_alive ? " " : "!");
        break;
    }

    case 1: /* Latest Error from the shared persistent log */
    {
        fault_log_entry_t latest = {0};
        if (fault_log_get_entries(&latest, 1U) == 0U)
        {
            snprintf(row1, LCD_LINE_SIZE, "%-*.*s",
                     LCD_COLS, LCD_COLS, "No errors logged");
        }
        else
        {
            const char *description = latest.message[0] != '\0'
                                          ? latest.message
                                          : fault_log_source_name(latest.source);
            snprintf(row1, LCD_LINE_SIZE, "%-*.*s",
                     LCD_COLS, LCD_COLS, description);
        }
        break;
    }

    case 2: /* CPU Load */
        snprintf(row1, LCD_LINE_SIZE, "Load:%6.1f%%    ", diag_data.cpu_load);
        break;

    case 3: /* Device Info: hardware revision and software version */
        if (lcd_geometry_is_20x4())
        {
            char software_row[LCD_LINE_SIZE];
            snprintf(row1, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, "C-01 Rev A");
            snprintf(software_row, LCD_LINE_SIZE, "SW: %.*s",
                     LCD_COLS - 4, FIRMWARE_VERSION);
            lcd_show_diagnostic_detail_rows(row0, row1, software_row, "");
            return;
        }
        /* 16x2 has one value row: keep the revision and add the version. */
        snprintf(row1, LCD_LINE_SIZE, "C-01A %.*s", LCD_COLS - 6, FIRMWARE_VERSION);
        break;

    case 4: /* Uptime */
    {
        unsigned long s = (unsigned long)diag_data.uptime_seconds;
        unsigned long d = s / 86400UL;
        unsigned long h = (s % 86400UL) / 3600UL;
        unsigned long m = (s % 3600UL) / 60UL;
        unsigned long sec = s % 60UL;

        if (d > 0)
            snprintf(row1, LCD_LINE_SIZE, "%lud %02lu:%02lu:%02lu ", d, h, m, sec);
        else
            snprintf(row1, LCD_LINE_SIZE, "   %02lu:%02lu:%02lu    ", h, m, sec);
        break;
    }

    case 5: /* Live RAM usage */
    {
        const size_t heap_total = heap_caps_get_total_size(MALLOC_CAP_8BIT);
        const size_t heap_free_raw = heap_caps_get_free_size(MALLOC_CAP_8BIT);
        const size_t heap_free = heap_free_raw > heap_total ? heap_total : heap_free_raw;
        const size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
        const unsigned used_percent_raw = heap_total > 0U
                                              ? (unsigned)(((heap_total - heap_free) * 100U) /
                                                           heap_total)
                                              : 0U;
        const unsigned used_percent = used_percent_raw > 100U
                                          ? 100U
                                          : used_percent_raw;

        if (lcd_geometry_is_20x4())
        {
            const size_t free_kb_raw = heap_free / 1024U;
            const size_t largest_kb_raw = largest / 1024U;
            const unsigned free_kb = free_kb_raw > 9999U
                                         ? 9999U
                                         : (unsigned)free_kb_raw;
            const unsigned largest_kb = largest_kb_raw > 9999U
                                            ? 9999U
                                            : (unsigned)largest_kb_raw;
            char detailed_row[48];
            const int detailed_len = snprintf(
                detailed_row, sizeof(detailed_row),
                "F:%uK M:%uK RAM:%u%%", free_kb, largest_kb, used_percent);

            /* Include RAM usage at the end of row 2 whenever the free and
             * largest-block figures fit. If the values are too wide, retain
             * free memory and RAM percentage in a guaranteed 20-column row. */
            if (detailed_len >= 0 && detailed_len <= LCD_COLS)
            {
                snprintf(row1, LCD_LINE_SIZE, "%.*s", LCD_COLS, detailed_row);
            }
            else
            {
                snprintf(row1, LCD_LINE_SIZE, "Free:%uK RAM:%u%%",
                         free_kb, used_percent);
            }
        }
        else
        {
            /* On 16x2 the full RAM label takes priority over the abbreviated
             * U: indicator while keeping the free-memory value visible. */
            const size_t free_kb_raw = heap_free / 1024U;
            const unsigned free_kb = free_kb_raw > 999U
                                         ? 999U
                                         : (unsigned)free_kb_raw;
            snprintf(row1, LCD_LINE_SIZE, "RAM:%u%% F:%uK",
                     used_percent, free_kb);
        }
        break;
    }

    default:
        snprintf(row1, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, "Unknown item");
        break;
    }

    lcd_show_diagnostic_detail(row0, row1);
}

/* Geometry-aware display labels. The 16×2 strings remain unchanged;
 * the 20×4 build uses the available width to show the full setting name. */
static const char *settings_display_label(const nvs_setting_t *setting)
{
    if (setting == NULL || setting->label == NULL || !lcd_geometry_is_20x4())
    {
        return setting != NULL && setting->label != NULL ? setting->label : "(unnamed)";
    }

    if (strcmp(setting->key, BATTERY_VOLTAGE_SYSTEM_KEY) == 0)
        return "Battery Voltage Sys.";
    if (strcmp(setting->key, "bat_charge_cur") == 0)
        return "Max Charge Current";
    if (strcmp(setting->key, "bat_disc_cur") == 0)
        return "Discharge Current";
    if (strcmp(setting->key, "bat_full_volt") == 0)
        return "Battery Full Voltage";
    if (strcmp(setting->key, "bat_cutoff_volt") == 0)
        return "Cutoff Voltage";
    if (strcmp(setting->key, "bat_rech_volt") == 0)
        return "Recharge Voltage";
    if (strcmp(setting->key, "backlight_time") == 0)
        return "Backlight Timeout";
    if (strcmp(setting->key, "out_freq") == 0)
        return "Output Frequency";
    if (strcmp(setting->key, "volt_threshold") == 0)
        return "Voltage Threshold";
    if (strcmp(setting->key, "temp_alarm") == 0)
        return "Temperature Alarm";
    if (strcmp(setting->key, "frequency_range") == 0)
        return "Frequency Range";
    if (strcmp(setting->key, "system_timeout") == 0)
        return "System Timeout";
    if (strcmp(setting->key, "security_en") == 0)
        return "Security Enable";
    return setting->label;
}

/* 20×4 value-edit labels can use the full physical width. */
static const char *value_edit_display_label(const value_edit_context_t *config)
{
    if (config == NULL || config->label == NULL || !lcd_geometry_is_20x4())
    {
        return config != NULL && config->label != NULL ? config->label : "Param";
    }
    if (strcmp(config->label, "Frequency") == 0)
        return "Frequency Range";
    if (strcmp(config->label, "Temperature Limit") == 0)
        return "Temperature Alarm";
    return config->label;
}

/* ── lcd_draw_settings_view_screen() ─────────────────────────────────────
 * Renders g_settings[index] as "Label" / "value" for the View Settings
 * screen. Generic over the whole table -- adding a new NVS-backed
 * setting to g_settings[] with a label automatically shows up here,
 * nothing else to wire. */
static const char *settings_view_unit_for(const char *label)
{
    if (label == NULL)
        return "";

    /* Use the units of the underlying setting, not a broad substring rule:
     * system_timeout is milliseconds, while backlight_time is seconds. */
    if (strcmp(label, "Sys Timeout") == 0)
        return "ms";
    if (strcmp(label, "Backlight Time") == 0)
        return "s";
    if (strcmp(label, "Battery Cutoff") == 0)
        return "V";
    if (strcmp(label, "UTC Offset") == 0)
        return "h";
    if (strcmp(label, "Quiet Start") == 0 ||
        strcmp(label, "Quiet End") == 0 ||
        strcmp(label, "Set Hour") == 0)
        return "h";
    if (strcmp(label, "Set Minute") == 0)
        return "min";
    if (strstr(label, "Volt"))
        return "V";
    if (strstr(label, "Cur"))
        return "A";
    if (strstr(label, "Freq"))
        return "Hz";
    if (strstr(label, "Temp"))
        return "C";
    if (strstr(label, "Timeout"))
        return "ms";
    if (strstr(label, "Time"))
        return "s";
    if (strstr(label, "Capacity"))
        return "Ah";
    if (strstr(label, "Brightness") || strstr(label, "Volume"))
        return "%";
    return "";
}

/* View Settings lists the settings A-Z by the label that is actually shown.
 * g_settings[] itself must keep its order (NVS save/load, the transaction
 * checksum and read-back all walk it), so display order is a separate index
 * permutation: s_settings_view_order[position] = index into g_settings[].
 * Built on first use (labels differ between the 16x2 and 20x4 geometries);
 * only the button task draws this screen, so no locking is needed. */
static uint8_t s_settings_view_order[NVS_SETTINGS_COUNT];
static bool s_settings_view_order_ready = false;

static int settings_view_label_compare(const char *a, const char *b)
{
    for (;; ++a, ++b)
    {
        int ca = (unsigned char)*a;
        int cb = (unsigned char)*b;
        if (ca >= 'A' && ca <= 'Z')
            ca += 'a' - 'A';
        if (cb >= 'A' && cb <= 'Z')
            cb += 'a' - 'A';
        if (ca != cb)
            return ca - cb;
        if (ca == 0)
            return 0;
    }
}

static void settings_view_order_build(void)
{
    for (size_t i = 0U; i < NVS_SETTINGS_COUNT; ++i)
    {
        s_settings_view_order[i] = (uint8_t)i;
    }
    /* Stable insertion sort on the displayed label. */
    for (size_t i = 1U; i < NVS_SETTINGS_COUNT; ++i)
    {
        const uint8_t key = s_settings_view_order[i];
        const char *key_label = settings_display_label(&g_settings[key]);
        size_t j = i;
        while (j > 0U &&
               settings_view_label_compare(
                   settings_display_label(&g_settings[s_settings_view_order[j - 1U]]),
                   key_label) > 0)
        {
            s_settings_view_order[j] = s_settings_view_order[j - 1U];
            --j;
        }
        s_settings_view_order[j] = key;
    }
    s_settings_view_order_ready = true;
}

void lcd_draw_settings_view_screen(uint8_t index)
{
    if (index >= (uint8_t)NVS_SETTINGS_COUNT)
    {
        lcd_show_settings_view_detail("Settings Error  ", "Bad item index  ");
        return;
    }

    if (!s_settings_view_order_ready)
    {
        settings_view_order_build();
    }

    /* index is the position in the A-Z list; the counter shows that
     * position, while the data comes from the matching g_settings[] entry. */
    const nvs_setting_t *s = &g_settings[s_settings_view_order[index]];
    char row0[LCD_LINE_SIZE] = {0};
    char row1[LCD_LINE_SIZE] = {0};
    char value_text[LCD_LINE_SIZE] = {0};
    char counter[8] = {0};

    (void)snprintf(counter, sizeof(counter), "%02u/%02u",
                   (unsigned)(index + 1U), (unsigned)NVS_SETTINGS_COUNT);
    const char *display_label = settings_display_label(s);

    /* A float-backed setting is not necessarily stored as a scaled integer.
     * Battery capacity is a native float, while is_scaled_float describes
     * float fields encoded as an integer in NVS. Both must be read as float. */
    if (s->is_scaled_float)
    {
        const float value = *(const float *)s->field;
        (void)snprintf(value_text, sizeof(value_text), "%.2f %s",
                       (double)value, settings_view_unit_for(s->label));
    }
    else if (strcmp(s->key, BATTERY_CAPACITY_KEY) == 0)
    {
        /* Battery capacity is the one native float in this table that is not
         * marked is_scaled_float. Do not infer a C type from sizeof alone:
         * int32 settings have the same size as float. */
        const float value = *(const float *)s->field;
        (void)snprintf(value_text, sizeof(value_text), "%.0f %s",
                       (double)value, settings_view_unit_for(s->label));
    }
    else if (strcmp(s->key, BATTERY_TYPE_KEY) == 0)
    {
        const uint8_t value = *(const uint8_t *)s->field;
        if (value < BATTERY_TYPE_COUNT)
        {
            (void)snprintf(value_text, sizeof(value_text), "%s",
                           battery_type_names[value]);
        }
        else
        {
            (void)snprintf(value_text, sizeof(value_text), "Unknown (%u)",
                           (unsigned)value);
        }
    }
    else if (s->is_signed_8)
    {
        const int8_t value = *(const int8_t *)s->field;
        if (strcmp(s->key, "utc_offset") == 0)
        {
            (void)snprintf(value_text, sizeof(value_text), "%+d h",
                           (int)value);
        }
        else
        {
            (void)snprintf(value_text, sizeof(value_text), "%d %s",
                           (int)value, settings_view_unit_for(s->label));
        }
    }
    else if (s->size == sizeof(uint8_t) || s->is_bool)
    {
        const uint8_t value = *(const uint8_t *)s->field;
        if (s->is_bool || strcmp(s->key, "inverter_active") == 0)
        {
            (void)snprintf(value_text, sizeof(value_text), "%s",
                           value != 0U ? "ON" : "OFF");
        }
        else
        {
            (void)snprintf(value_text, sizeof(value_text), "%u %s",
                           (unsigned)value, settings_view_unit_for(s->label));
        }
    }
    else
    {
        const int32_t value = *(const int32_t *)s->field;
        (void)snprintf(value_text, sizeof(value_text), "%ld %s",
                       (long)value, settings_view_unit_for(s->label));
    }

    if (lcd_geometry_is_20x4())
    {
        /* Keep the complete setting name on row 0 and put the index beside
         * its actual runtime value on row 1. This also works for long labels. */
        (void)snprintf(row0, sizeof(row0), "%-*.*s",
                       LCD_COLS, LCD_COLS, display_label);
        (void)snprintf(row1, sizeof(row1), "%.5s %.14s", counter, value_text);
    }
    else
    {
        (void)snprintf(row0, sizeof(row0), "%-11.11s%5.5s",
                       display_label, counter);
        (void)snprintf(row1, sizeof(row1), "%.*s",
                       LCD_COLS, value_text);
    }

    lcd_show_settings_view_detail(row0, row1);
}

/* ── perform_factory_reset() ────────────────────────────────────────────── */
void perform_factory_reset(void)
{
    sys_state.inverter.inverter_state = INVERTER_FACTORY_RESET;

    lcd_show_factory_progress();

    /* Reset runtime values */
    sys_state.inverter.output_voltage = 220.0f;
    sys_state.inverter.output_frequency = 50.0f;
    sys_state.current_limit = 20.0f;
    sys_state.temperature_limit = 70.0f;
    sys_state.cutoff_voltage = 11.5f;
    sys_state.display.scroll_speed = DEFAULT_SCROLL_SPEED;

    error_log_clear();
    calibration_reset();

    post_factory_reset_event(true);

    sys_state.menu_state = MENU_NONE;
    sys_state.power_button_sequence_count = 0;

    lcd_show_factory_done();
    vTaskDelay(pdMS_TO_TICKS(2000));

    /* Perform NVS erase, reinitialize, update progress and restart */
    factory_reset();
}

static inverter_start_error_code_t s_last_start_error_code =
    INVERTER_START_ERROR_NONE;
static char s_last_start_error_reason[64] = "No start error";

static void set_last_start_error(inverter_start_error_code_t code,
                                 const char *reason)
{
    s_last_start_error_code = code;
    snprintf(s_last_start_error_reason, sizeof(s_last_start_error_reason),
             "%s", reason != NULL ? reason : "Inverter start failed");
}

inverter_start_error_code_t inverter_get_last_start_error_code(void)
{
    return s_last_start_error_code;
}

const char *inverter_get_last_start_error_reason(void)
{
    return s_last_start_error_reason;
}

void inverter_show_last_start_error(void)
{
    lcd_show_inverter_start_error(s_last_start_error_code,
                                  s_last_start_error_reason);
}

bool check_safety_conditions(void)
{
    /* A hardware fault caught by POST at boot shouldn't be forgotten by
     * the time someone actually tries to power on. */
    post_result_t post_result = post_get_last_result();
    if (!post_result.all_passed)
    {
        printf("SAFETY CHECK FAILED: POST did not pass (lcd=%d adc=%d fan=%d)\n",
               post_result.lcd_ok, post_result.adc_ok, post_result.fan_ok);
        set_last_start_error(INVERTER_START_ERROR_POST,
                             "Power-on self-test failed");
        return false;
    }

    const uint32_t safety_now_ms =
        (uint32_t)(esp_timer_get_time() / 1000ULL);
    if (!sys_state.adc_data_valid ||
        !telemetry_health_required_ready(safety_now_ms,
                                         TELEMETRY_STALE_TIMEOUT_MS))
    {
        ESP_LOGE(INV_TAG,
                 "SAFETY CHECK FAILED: required battery telemetry invalid or stale");
        sys_state.error.error_flags |= ERR_BATTERY_VOLTAGE;
        set_last_start_error(INVERTER_START_ERROR_TELEMETRY,
                             "Battery telemetry invalid or stale");
        return false;
    }

    /* Use the live, already-scaled active profile and a real ADC

     * reading -- this used to check hardcoded simulated numbers
     * (12.0V/10.2A/3.0C) against the profile every single time,
     * regardless of the inverter's actual state. */
    const battery_profile_t *battery = &sys_state.battery_profile;
    float measured_voltage = sys_state.inverter.battery.voltage;

    printf("Battery: %s\n", battery->name_prefix);
    printf("Measured: %.2fV\n\n", measured_voltage);

    bool all_checks_passed = true;

    /* NOTE: current and temperature safety checks removed here -- there
     * is no current or temperature sensor ADC channel wired up
     * anywhere in this firmware yet (sys_state.inverter.actual_current
     * is never assigned, and sys_state.inverter.temperature is pinned
     * at its 25.0C init value for the whole program), so checking them
     * would just be comparing the profile against more fake numbers.
     * Add real checks here once those sensors exist. */

    // Check overvoltage
    const float overvoltage_v = battery_overvoltage_limit_v(battery);
    if (measured_voltage > overvoltage_v)
    {
        printf("❌ OVERVOLTAGE! %.2fV > %.2fV\n",
               measured_voltage, battery->overvoltage_protection_v);
        set_last_start_error(INVERTER_START_ERROR_BATTERY_OVERVOLTAGE,
                             "Battery voltage too high");
        all_checks_passed = false;
    }
    else
    {
        printf("✓ Voltage OK (%.2fV <= %.2fV)\n",
               measured_voltage, battery->overvoltage_protection_v);
    }

    // Check undervoltage
    if (measured_voltage < battery->undervoltage_protection_v)
    {
        printf("❌ UNDERVOLTAGE! %.2fV < %.2fV\n",
               measured_voltage, battery->undervoltage_protection_v);
        set_last_start_error(INVERTER_START_ERROR_BATTERY_UNDERVOLTAGE,
                             "Battery voltage too low");
        all_checks_passed = false;
    }
    else
    {
        printf("✓ Voltage above minimum (%.2fV >= %.2fV)\n",
               measured_voltage, battery->undervoltage_protection_v);
    }

    // Check low battery warning
    if (measured_voltage < battery->low_voltage_warning_v)
    {
        printf("⚠️  LOW BATTERY WARNING! %.2fV < %.2fV\n",
               measured_voltage, battery->low_voltage_warning_v);
    }

// Check grid voltage (if grid-tied or hybrid)
#ifdef GRID_TIED_MODE
    if (sys_state.grid_voltage < GRID_VOLTAGE_MIN ||
        sys_state.grid_voltage > GRID_VOLTAGE_MAX)
    {
        printf("ERROR: Grid voltage out of range: %.2fV\n", sys_state.grid_voltage);
        set_last_start_error(INVERTER_START_ERROR_GRID_VOLTAGE,
                             "Grid voltage out of range");
        return false;
    }

    // Check grid frequency
    if (sys_state.grid_frequency < GRID_FREQ_MIN ||
        sys_state.grid_frequency > GRID_FREQ_MAX)
    {
        printf("ERROR: Grid frequency out of range: %.2fHz\n", sys_state.grid_frequency);
        set_last_start_error(INVERTER_START_ERROR_GRID_FREQUENCY,
                             "Grid frequency out of range");
        return false;
    }
#endif

    // ============ CURRENT CHECKS ============

    // Check DC input current
    if (sys_state.dc_input_current > DC_CURRENT_MAX)
    {
        printf("ERROR: DC input current too high: %.2fA (max: %.2fA)\n",
               sys_state.dc_input_current, DC_CURRENT_MAX);
        set_last_start_error(INVERTER_START_ERROR_DC_OVER_CURRENT,
                             "DC input current too high");
        return false;
    }

    // Check AC output current
    if (sys_state.ac_output_current > AC_CURRENT_MAX)
    {
        printf("ERROR: AC output current exceeds limit: %.2fA (max: %.2fA)\n",
               sys_state.ac_output_current, AC_CURRENT_MAX);
        set_last_start_error(INVERTER_START_ERROR_AC_OVER_CURRENT,
                             "AC output current too high");
        return false;
    }

    // Check for overcurrent condition
    if (sys_state.fault_flags & FAULT_OVERCURRENT)
    {
        printf("ERROR: Overcurrent protection triggered!\n");
        set_last_start_error(INVERTER_START_ERROR_OVERCURRENT,
                             "Overcurrent protection active");
        return false;
    }

    // ============ TEMPERATURE CHECKS ============

    // Check heatsink/MOSFET temperature
    if (sys_state.heatsink_temperature > HEATSINK_TEMP_MAX)
    {
        printf("ERROR: Heatsink temperature too high: %.1f°C (max: %.1f°C)\n",
               sys_state.heatsink_temperature, HEATSINK_TEMP_MAX);
        set_last_start_error(INVERTER_START_ERROR_HEATSINK_TEMPERATURE,
                             "Heatsink temperature too high");
        return false;
    }

    // Check transformer temperature
    if (sys_state.transformer_temperature > TRANSFORMER_TEMP_MAX)
    {
        printf("ERROR: Transformer temperature too high: %.1f°C (max: %.1f°C)\n",
               sys_state.transformer_temperature, TRANSFORMER_TEMP_MAX);
        set_last_start_error(INVERTER_START_ERROR_TRANSFORMER_TEMPERATURE,
                             "Transformer temperature too high");
        return false;
    }

    // Check ambient temperature
    if (sys_state.ambient_temperature > AMBIENT_TEMP_MAX ||
        sys_state.ambient_temperature < AMBIENT_TEMP_MIN)
    {
        printf("ERROR: Ambient temperature out of range: %.1f°C\n",
               sys_state.ambient_temperature);
        set_last_start_error(INVERTER_START_ERROR_AMBIENT_TEMPERATURE,
                             "Ambient temperature out of range");
        return false;
    }

    // Check if cooling fan is operational (if temperature requires it)
    if (sys_state.heatsink_temperature > FAN_START_TEMP && !sys_state.fan_running)
    {
        printf("WARNING: Fan should be running at this temperature!\n");
        // Depending on design, this could be a warning or error
    }

    // ============ PROTECTION CHECKS ============

    // Check for short circuit
    if (sys_state.fault_flags & FAULT_SHORT_CIRCUIT)
    {
        printf("ERROR: Short circuit detected!\n");
        set_last_start_error(INVERTER_START_ERROR_SHORT_CIRCUIT,
                             "Short circuit detected");
        return false;
    }

    // Check for ground fault (GFCI)
    if (sys_state.fault_flags & FAULT_GROUND_FAULT)
    {
        printf("ERROR: Ground fault detected!\n");
        set_last_start_error(INVERTER_START_ERROR_GROUND_FAULT,
                             "Ground fault detected");
        return false;
    }

    // ============ COMPONENT STATUS CHECKS ============

    // Check gate drivers
    if (sys_state.fault_flags & FAULT_GATE_DRIVER)
    {
        printf("ERROR: Gate driver fault detected!\n");
        set_last_start_error(INVERTER_START_ERROR_GATE_DRIVER,
                             "Gate driver fault detected");
        return false;
    }

    // Check DC bus capacitor voltage balance
    if (fabs(sys_state.dc_bus_positive - sys_state.dc_bus_negative) > DC_BUS_IMBALANCE_MAX)
    {
        printf("ERROR: DC bus voltage imbalance detected!\n");
        set_last_start_error(INVERTER_START_ERROR_DC_BUS_IMBALANCE,
                             "DC bus voltage imbalance");
        return false;
    }

    // Check pre-charge circuit (if applicable)
    if (sys_state.inverter.inverter_state == INVERTER_STANDBY && !sys_state.precharge_complete)
    {
        printf("ERROR: Pre-charge not complete!\n");
        set_last_start_error(INVERTER_START_ERROR_PRECHARGE,
                             "Pre-charge not complete");
        return false;
    }

    // ============ LOAD CHECKS ============

    // Check if load is connected (optional, depends on design)
    if (sys_state.load_connected && sys_state.ac_output_current < 0.1f)
    {
        // This might indicate a problem with load sensing
        printf("WARNING: Load indicated but no current detected\n");
    }

    // ============ BATTERY CHECKS (for battery-backed systems) ============

#ifdef BATTERY_BACKED
    // Check battery state of charge
    if (sys_state.battery_soc < BATTERY_SOC_MIN)
    {
        printf("ERROR: Battery SOC too low: %.1f%% (min: %.1f%%)\n",
               sys_state.battery_soc, BATTERY_SOC_MIN);
        set_last_start_error(INVERTER_START_ERROR_BATTERY_SOC,
                             "Battery charge level too low");
        return false;
    }

    // Check battery health
    if (sys_state.battery_health < BATTERY_HEALTH_MIN)
    {
        printf("WARNING: Battery health degraded: %.1f%%\n", sys_state.battery_health);
        // Warning, not necessarily a blocker
    }

    // Check for reverse polarity
    if (sys_state.fault_flags & FAULT_REVERSE_POLARITY)
    {
        printf("ERROR: Battery reverse polarity detected!\n");
        set_last_start_error(INVERTER_START_ERROR_REVERSE_POLARITY,
                             "Battery reverse polarity");
        return false;
    }
#endif

    // ============ TIMING AND SEQUENCING ============

    // Check minimum off-time before restart (prevents rapid cycling)
    float time_since_last_off = esp_timer_get_time() / 1000 - sys_state.last_power_off_time;
    if (time_since_last_off < MIN_OFF_TIME_MS)
    {
        printf("ERROR: Minimum off-time not met (%.0fms remaining)\n",
               MIN_OFF_TIME_MS - time_since_last_off);
        set_last_start_error(INVERTER_START_ERROR_MINIMUM_OFF_TIME,
                             "Minimum off-time not met");
        return false;
    }

    // Check emergency stop status
    if (sys_state.emergency_stop_active)
    {
        printf("ERROR: Emergency stop is active!\n");
        set_last_start_error(INVERTER_START_ERROR_EMERGENCY_STOP,
                             "Emergency stop is active");
        return false;
    }

// Check door/enclosure interlock (if applicable)
#ifdef ENCLOSURE_INTERLOCK
    if (!sys_state.enclosure_closed)
    {
        printf("ERROR: Enclosure door open!\n");
        set_last_start_error(INVERTER_START_ERROR_ENCLOSURE,
                             "Enclosure door is open");
        return false;
    }
#endif

    // ============ FIRMWARE AND CALIBRATION ============

    // Check watchdog status
    if (sys_state.fault_flags & FAULT_WATCHDOG)
    {
        printf("ERROR: Watchdog timeout detected!\n");
        set_last_start_error(INVERTER_START_ERROR_WATCHDOG,
                             "Watchdog timeout detected");
        return false;
    }

    // ============ FINAL CONSOLIDATED CHECK ============

    // Check overall safety flag (if you're still using it)
    if (!all_checks_passed)
    {
        printf("ERROR: One or more safety checks failed!\n");
        if (s_last_start_error_code == INVERTER_START_ERROR_NONE)
        {
            set_last_start_error(INVERTER_START_ERROR_SAFETY,
                                 "Safety checks failed");
        }
        return false;
    }

    // All checks passed
    printf("INFO: All safety checks passed. System ready for startup.\n");
    return true;
}

/* ── handle_menu_timeout() ──────────────────────────────────────────────── */
void handle_menu_timeout(void)
{
    const int64_t now = esp_timer_get_time() / 1000;
    if (sys_state.menu_state == MENU_NONE ||
        now - sys_state.last_activity_time <= MENU_TIMEOUT_MS)
    {
        return;
    }

    /* Do not eject the user while Wi-Fi is scanning, associating, toggling,
     * disconnecting, or committing its persistent state. */
    if (app_services_wifi_operation_in_progress() ||
        sys_lcd.screen == LCD_SCREEN_WIFI_CONNECTING ||
        (sys_lcd.screen == LCD_SCREEN_WIFI_SCAN &&
         app_services_wifi_scan_is_active()))
    {
        sys_state.last_activity_time = now;
        return;
    }

    /* Never interrupt a factory-reset erase/format operation merely because
     * the user cannot press a key while the operation is running. */
    if (atomic_load(&sys_lcd.factory_reset.phase) == FACTORY_PHASE_PROGRESS)
    {
        return;
    }

    /* An inactivity exit is a full UI reset.  Discard any pending edit,
     * confirmation, detail view, Wi-Fi child screen, or factory-reset PIN
     * session before returning to the home UI. */
    if (sys_state.value_edit_mode)
    {
        (void)exit_value_edit_mode(false);
    }
    sys_state.in_confirmation_screen = false;
    sys_state.in_info_screen = false;
    sys_state.in_detail_view = false;

    if (sys_state.menu_state == MENU_FACTORY_RESET)
    {
        factory_reset_cancel(&sys_lcd.factory_reset);
    }

    sys_state.menu_state = MENU_NONE;
    sys_state.menu_selection = 0;
    clear_menu_history();
    sys_state.last_activity_time = now;
    go_to_main_screen();
}

/*------------------------------------------------------------------------------
  DISPLAY SCREEN TYPES
------------------------------------------------------------------------------*/
/*------------------------------------------------------------------------------
  HELPER FUNCTIONS
------------------------------------------------------------------------------*/

static inline float clamp_float(float value, float min, float max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

typedef struct
{
    float display_voltage;
    float display_load;
    uint32_t startup_start_time;
    bool startup_complete;
    bool first_update;
} lcd_animation_state_t;

static lcd_animation_state_t lcd_anim = {
    .display_voltage = 0.0f,
    .display_load = 0.0f,
    .startup_start_time = 0,
    .startup_complete = false,
    .first_update = true};

/*------------------------------------------------------------------------------
  RESET ANIMATION (Call when system restarts)
------------------------------------------------------------------------------*/
void lcd_animation_reset(void)
{
    lcd_anim.display_voltage = 0.0f;
    lcd_anim.display_load = 0.0f;
    lcd_anim.startup_start_time = 0;
    lcd_anim.startup_complete = false;
    lcd_anim.first_update = true;
}

/* ── lcd_display_confirmation_screen() ──────────────────────────────────── */
void lcd_display_confirmation_screen(void)
{
    lcd_show_confirm("Save Changes?   ", "Confirm change? ");
}

// Advanced value adjustment implementation — handles all edit_type variants
void increase_value(bool fast_mode, bool precision_mode)
{
    if (!sys_state.value_edit_mode)
        return;
    value_edit_context_t *ctx = get_current_value_config();
    if (!ctx)
        return;

    switch (ctx->edit_type)
    {
    case VALUE_EDIT_NUMERIC:
    {
        float *current_value = get_current_value_pointer();
        if (!current_value)
            return;

        ESP_LOGI("Current-Value", "Current value: %.3f", *current_value);

        float increment = calculate_increment(fast_mode, precision_mode);

        // Apply acceleration based on repeat count
        if (sys_state.repeat_count > 10)
            increment *= 3;
        else if (sys_state.repeat_count > 5)
            increment *= 2;

        float new_value = *current_value + increment;

        ESP_LOGI("NEW_VALUE", "Attempting to increase value: %.3f -> %.3f (increment: %.3f)",
                 *current_value, new_value, increment);

        if (validate_value_range(new_value))
        {
            *current_value = new_value;
            sys_state.value_changed = true;

            if (ctx->live_update && !ctx->is_critical)
            {
                ESP_LOGI("NEW_VALUE", "Applying live update: %.3f", new_value);
                update_system_parameter(ctx, new_value);
            }
            if (ctx->is_critical)
                sys_state.pending_confirmation = true;

            ESP_LOGI("NEW_VALUE", "Value increased to: %.3f %s", new_value, ctx->unit);
        }
        else
        {
            ESP_LOGI("NEW_VALUE", "Value at maximum limit: %.3f %s", ctx->max_value, ctx->unit);
            post_buzzer_limit_event();
        }
        break;
    }
    case VALUE_EDIT_BOOL:
        ctx->current_value = (ctx->current_value != 0.0f) ? 0.0f : 1.0f;
        sys_state.value_changed = true;

        if (ctx->live_update && !ctx->is_critical)
            update_system_parameter(ctx, ctx->current_value);
        if (ctx->is_critical)
            sys_state.pending_confirmation = true;

        ESP_LOGI("NEW_VALUE", "%s toggled to: %s", ctx->label,
                 ctx->current_value != 0.0f ? "ON" : "OFF");
        break;

    case VALUE_EDIT_SELECT:
        if (ctx->max_selection > 0)
        {
            ctx->selection_index = (ctx->selection_index + 1) % ctx->max_selection;
            sys_state.value_changed = true;

            if (ctx->live_update && !ctx->is_critical)
                update_system_parameter(ctx, (float)ctx->selection_index);
            if (ctx->is_critical)
                sys_state.pending_confirmation = true;

            ESP_LOGI("NEW_VALUE", "%s selection: %d (%s)", ctx->label,
                     ctx->selection_index, ctx->options[ctx->selection_index]);
        }
        break;

    case VALUE_EDIT_LIST:
        if (ctx->list_size > 0)
        {
            ctx->list_index = (ctx->list_index + 1) % ctx->list_size;
            sys_state.value_changed = true;

            if (ctx->live_update && !ctx->is_critical)
                update_system_parameter(ctx, (float)ctx->list_index);
            if (ctx->is_critical)
                sys_state.pending_confirmation = true;

            ESP_LOGI("NEW_VALUE", "%s list index: %d", ctx->label, ctx->list_index);
        }
        break;

    default:
        break;
    }
}

void decrease_value(bool fast_mode, bool precision_mode)
{
    if (!sys_state.value_edit_mode)
        return;
    value_edit_context_t *ctx = get_current_value_config();
    if (!ctx)
        return;

    switch (ctx->edit_type)
    {
    case VALUE_EDIT_NUMERIC:
    {
        float *current_value = get_current_value_pointer();
        if (!current_value)
            return;

        float increment = calculate_increment(fast_mode, precision_mode);

        if (sys_state.repeat_count > 10)
            increment *= 3;
        else if (sys_state.repeat_count > 5)
            increment *= 2;

        float new_value = *current_value - increment;

        if (validate_value_range(new_value))
        {
            ESP_LOGI("NEW_VALUE", "Value change valid: %.3f -> %.3f", *current_value, new_value);
            *current_value = new_value;
            sys_state.value_changed = true;

            if (ctx->live_update && !ctx->is_critical)
            {
                ESP_LOGI("NEW_VALUE", "Applying live update: %.3f", new_value);
                update_system_parameter(ctx, new_value);
            }
            if (ctx->is_critical)
                sys_state.pending_confirmation = true;

            ESP_LOGI("NEW_VALUE", "Value decreased to: %.3f %s", new_value, ctx->unit);
        }
        else
        {
            ESP_LOGI("NEW_VALUE", "Value at minimum limit: %.3f %s", ctx->min_value, ctx->unit);
            post_buzzer_limit_event();
        }
        break;
    }

    case VALUE_EDIT_BOOL:
        /* Toggle is symmetric — Up and Down both flip it. */
        ctx->current_value = (ctx->current_value != 0.0f) ? 0.0f : 1.0f;
        sys_state.value_changed = true;

        if (ctx->live_update && !ctx->is_critical)
            update_system_parameter(ctx, ctx->current_value);
        if (ctx->is_critical)
            sys_state.pending_confirmation = true;

        ESP_LOGI("NEW_VALUE", "%s toggled to: %s", ctx->label,
                 ctx->current_value != 0.0f ? "ON" : "OFF");
        break;

    case VALUE_EDIT_SELECT:
        if (ctx->max_selection > 0)
        {
            ctx->selection_index = (ctx->selection_index > 0)
                                       ? ctx->selection_index - 1
                                       : ctx->max_selection - 1;
            sys_state.value_changed = true;

            if (ctx->live_update && !ctx->is_critical)
                update_system_parameter(ctx, (float)ctx->selection_index);
            if (ctx->is_critical)
                sys_state.pending_confirmation = true;

            ESP_LOGI("NEW_VALUE", "%s selection: %d (%s)", ctx->label,
                     ctx->selection_index, ctx->options[ctx->selection_index]);
        }
        break;

    case VALUE_EDIT_LIST:
        if (ctx->list_size > 0)
        {
            ctx->list_index = (ctx->list_index > 0)
                                  ? ctx->list_index - 1
                                  : ctx->list_size - 1;
            sys_state.value_changed = true;

            if (ctx->live_update && !ctx->is_critical)
                update_system_parameter(ctx, (float)ctx->list_index);
            if (ctx->is_critical)
                sys_state.pending_confirmation = true;

            ESP_LOGI("NEW_VALUE", "%s list index: %d", ctx->label, ctx->list_index);
        }
        break;

    default:
        break;
    }
}

void enter_value_edit_mode(value_edit_context_t *value_type)
{
    if (sys_state.value_edit_mode)
        return;

    sys_state.current_value_type = value_type;
    sys_state.value_edit_mode = true;
    sys_state.value_changed = false;
    sys_state.pending_confirmation = false;
    sys_state.repeat_count = 0;
    s_edit_setting_index = settings_index_for_editor(value_type);
    s_edit_snapshot_valid = (s_edit_setting_index < NVS_SETTINGS_COUNT);
    if (s_edit_snapshot_valid)
    {
        s_edit_snapshot[s_edit_setting_index].value =
            settings_encoded_value(&g_settings[s_edit_setting_index]);
    }
    settings_runtime_snapshot_capture();

    // Backup current value
    float *current_value = get_current_value_pointer();
    if (current_value)
    {
        sys_state.edit_backup_value = *current_value;
    }

    value_edit_context_t *ctx = get_current_value_config();
    printf("Entering edit mode for %s (%.3f %s)\n",
           ctx->label, *current_value, ctx->unit);
    printf("Use UP/DOWN to adjust, ENTER to save, BACK to cancel\n");
}

bool exit_value_edit_mode(bool save_changes)
{
    bool saved = true;
    if (!sys_state.value_edit_mode)
    {
        /* Clear stale operation state even if a caller is recovering from an
         * interrupted or already-dismissed edit session. */
        sys_state.current_value_type = NULL;
        sys_state.value_changed = false;
        sys_state.pending_confirmation = false;
        sys_state.repeat_count = 0;
        sys_state.fast_increment_active = false;
        sys_state.hold_start_time = 0;
        return saved;
    }

    value_edit_context_t *ctx = get_current_value_config();
    float *current_value = get_current_value_pointer();

    if (!ctx || !current_value)
    {
        sys_state.value_edit_mode = false;
        sys_state.current_value_type = NULL;
        sys_state.value_changed = false;
        sys_state.pending_confirmation = false;
        sys_state.repeat_count = 0;
        sys_state.fast_increment_active = false;
        sys_state.hold_start_time = 0;
        return false;
    }

    if (save_changes && sys_state.value_changed)
    {
        const int32_t edit_old_value =
            (s_edit_snapshot_valid && s_edit_setting_index < NVS_SETTINGS_COUNT)
                ? s_edit_snapshot[s_edit_setting_index].value
                : 0;
        apply_value_change();
        if (s_edit_setting_index < NVS_SETTINGS_COUNT)
        {
            ESP_LOGI("SETTINGS_EDIT", "idx=%u key=%s old=%ld new=%ld",
                     (unsigned)s_edit_setting_index,
                     g_settings[s_edit_setting_index].key,
                     (long)edit_old_value,
                     (long)settings_encoded_value(&g_settings[s_edit_setting_index]));
        }
        /*
         * Foreground ENTER commits the complete settings table as one
         * transaction (see save_current_setting()).
         * Wi-Fi is different: app_services owns its asynchronous radio
         * transition and APP_WIFI_ENABLED_KEY persistence, so do not perform
         * a second generic NVS transaction here.
         */
        const bool wifi_async_save = (ctx == &value_edit[VALUE_TYPE_WIFI]);
        if (wifi_async_save)
        {
            saved = true;
        }
        else if (s_edit_setting_index != (size_t)-1)
        {
            saved = save_current_setting(s_edit_setting_index);
        }
        else
        {
            ESP_LOGE("VALUE_EDIT",
                     "No canonical NVS setting mapped for '%s'", ctx->label);
            saved = false;
        }

        if (saved)
        {
            ESP_LOGI("SETTINGS_APPLY", "committed %s", ctx->label);
            printf("Value saved successfully\n");

            if (ctx == &value_edit[VALUE_TYPE_WIFI_AUTO_REC])
            {
                wifi_controller_set_auto_connect(sys_state.wifi.auto_reconnect);
                if (sys_state.wifi.auto_reconnect &&
                    sys_state.wifi.enabled &&
                    !wifi_controller_is_connected() &&
                    wifi_controller_get_state() != WIFI_CONTROLLER_CONNECTING)
                {
                    const esp_err_t connect_err = app_services_wifi_reconnect();
                    if (connect_err != ESP_OK && connect_err != ESP_ERR_WIFI_CONN)
                    {
                        ESP_LOGW(APP_TAG,
                                 "Auto-reconnect preference saved but immediate connect failed: %s",
                                 esp_err_to_name(connect_err));
                    }
                }
            }
        }
        else
        {
            if (s_edit_snapshot_valid)
            {
                settings_restore_current_snapshot();
            }
            else
            {
                reset_value_to_backup();
            }
            ESP_LOGE("VALUE_EDIT", "Failed to persist setting; restored previous value");
        }
    }
    else if (!save_changes && sys_state.value_changed)
    {
        reset_value_to_backup();
        printf("Changes cancelled, value restored\n");
    }

    sys_state.value_edit_mode = false;
    sys_state.current_value_type = NULL;
    sys_state.value_changed = false;
    sys_state.pending_confirmation = false;
    sys_state.repeat_count = 0;
    sys_state.fast_increment_active = false;
    sys_state.hold_start_time = 0;
    sys_state.edit_backup_value = 0.0f;
    s_edit_snapshot_valid = false;
    s_edit_runtime_snapshot_valid = false;
    s_edit_setting_index = (size_t)-1;
    return saved;
}

void apply_value_change(void)
{
    if (!sys_state.value_edit_mode || !sys_state.value_changed)
        return;

    value_edit_context_t *ctx = get_current_value_config();
    float *current_value = get_current_value_pointer();

    if (!ctx || !current_value)
        return;

    float value = *current_value;
    if (ctx->edit_type == VALUE_EDIT_SELECT)
        value = (float)ctx->selection_index;
    else if (ctx->edit_type == VALUE_EDIT_LIST)
        value = (float)ctx->list_index;

    update_system_parameter(ctx, value);
    sys_state.pending_confirmation = false;
    printf("Applied %s: %.*f %s\n",
           ctx->label, ctx->decimal_places,
           value, ctx->unit ? ctx->unit : "");
}

void reset_value_to_backup(void)
{
    if (!sys_state.value_edit_mode)
        return;

    float *current_value = get_current_value_pointer();
    value_edit_context_t *ctx = get_current_value_config();

    if (current_value && ctx)
    {
        *current_value = sys_state.edit_backup_value;
        ctx->current_value = sys_state.edit_backup_value;
        if (ctx->edit_type == VALUE_EDIT_SELECT)
            ctx->selection_index = (int)sys_state.edit_backup_value;
        else if (ctx->edit_type == VALUE_EDIT_LIST)
            ctx->list_index = (int)sys_state.edit_backup_value;
        /* Live updates are applied while navigating. Re-apply the backup on
         * cancellation so runtime hardware/state matches the saved value. */
        if (ctx->live_update && ctx->apply)
            ctx->apply(sys_state.edit_backup_value);
        sys_state.value_changed = false;
        sys_state.pending_confirmation = false;

        printf("Value reset to: %.*f %s\n",
               ctx->decimal_places, sys_state.edit_backup_value,
               ctx->unit ? ctx->unit : "");
    }
}

float *get_current_value_pointer(void)
{
    value_edit_context_t *ctx = get_current_value_config();
    if (ctx)
    {
        return &ctx->current_value;
    }
    return NULL;
}

value_edit_context_t *get_current_value_config(void)
{
    if (!sys_state.value_edit_mode || !sys_state.current_value_type)
        return NULL;
    if (sys_state.current_value_type->label == NULL)
        return NULL;
    return sys_state.current_value_type;
}

float calculate_increment(bool fast_mode, bool precision_mode)
{
    value_edit_context_t *ctx = get_current_value_config();
    if (!ctx)
        return 0.0f;

    if (precision_mode)
    {
        return ctx->increment_precision;
    }
    else if (fast_mode)
    {
        return ctx->increment_large;
    }
    else
    {
        return ctx->increment_small;
    }
}

bool validate_value_range(float new_value)
{
    value_edit_context_t *ctx = get_current_value_config();
    if (!ctx)
    {
        ESP_LOGI("VALIDATE", "Invalid value configuration");
        return false;
    }
    ESP_LOGI("VALIDATE", "Validating new value: %.3f (min: %.3f, max: %.3f)",
             new_value, ctx->min_value, ctx->max_value);
    return (new_value >= ctx->min_value && new_value <= ctx->max_value);
}

void handle_value_confirmation(void)
{
    if (!sys_state.value_edit_mode || !sys_state.pending_confirmation)
        return;

    value_edit_context_t *ctx = get_current_value_config();
    void *current_value_ptr = get_current_value_pointer();

    if (!ctx || !current_value_ptr)
    {
        printf("Error: Invalid value configuration\n");
        return;
    }

    int64_t current_time = esp_timer_get_time() / 1000; // ms
    if (current_time - sys_state.last_activity_time > VALUE_CONFIRM_TIMEOUT_MS)
    {
        printf("Confirmation timeout - reverting to original value\n");
        reset_value_to_backup();
        exit_value_edit_mode(false);
        return;
    }

    bool safety_check_passed = true;

    /* ======== Validate based on edit type ========
     * NOTE: do NOT call update_system_parameter() here.
     * exit_value_edit_mode(true) -> apply_value_change() already calls it
     * exactly once via ctx->apply(value). Calling it here too fires the
     * apply callback TWICE: for WiFi that hits the atomic admission lock
     * on the second call; for other settings it double-applies hardware
     * changes. Validation only in this block; application happens in
     * exit_value_edit_mode below. */
    switch (ctx->edit_type)
    {
    case VALUE_EDIT_NUMERIC:
    {
        float *current_value = (float *)current_value_ptr;

        /* Category-based safety range checks (validation only). */
        if (strstr(ctx->label, "Voltage"))
        {
            if (*current_value < 10.0f || *current_value > 260.0f)
            {
                printf("Voltage out of safe range: %.2fV\n", *current_value);
                safety_check_passed = false;
            }
        }
        else if (strstr(ctx->label, "Current"))
        {
            if (*current_value < 0.1f || *current_value > 50.0f)
            {
                printf("Current limit unsafe: %.1fA\n", *current_value);
                safety_check_passed = false;
            }
        }
        else if (strstr(ctx->label, "Temperature"))
        {
            if (*current_value < 20.0f || *current_value > 80.0f)
            {
                printf("Temperature alarm outside reasonable range: %.1f C\n", *current_value);
                safety_check_passed = false;
            }
        }
        else if (strstr(ctx->label, "Timeout"))
        {
            if (*current_value < 1000.0f || *current_value > 600000.0f)
            {
                printf("System timeout invalid (%.0f ms)\n", *current_value);
                safety_check_passed = false;
            }
        }

        if (safety_check_passed)
        {
            ESP_LOGI("SETTINGS_EDIT", "type=NUMERIC label=%s old=%.3f new=%.3f %s",
                     ctx->label, sys_state.edit_backup_value, *current_value,
                     ctx->unit ? ctx->unit : "");
        }
        break;
    }

    case VALUE_EDIT_SELECT:
    {
        if (safety_check_passed)
        {
            ESP_LOGI("SETTINGS_EDIT", "type=SELECT label=%s index=%d option=%s",
                     ctx->label, ctx->selection_index,
                     ctx->options ? ctx->options[ctx->selection_index] : "?");
        }
        break;
    }

    case VALUE_EDIT_BOOL:
    {
        if (safety_check_passed)
        {
            bool state = (*(float *)current_value_ptr != 0.0f);
            ESP_LOGI("SETTINGS_EDIT", "type=BOOL label=%s old=%s new=%s",
                     ctx->label,
                     sys_state.edit_backup_value != 0.0f ? "ON" : "OFF",
                     state ? "ON" : "OFF");
        }
        break;
    }

    case VALUE_EDIT_LIST:
    {
        if (safety_check_passed)
        {
            ESP_LOGI("SETTINGS_EDIT", "type=LIST label=%s index=%d",
                     ctx->label, ctx->list_index);
        }
        break;
    }

    default:
        ESP_LOGE("SETTINGS_VALIDATE", "Unknown edit type for %s", ctx->label);
        safety_check_passed = false;
        break;
    }

    /* ======== Post-confirmation: apply + persist ========
     * exit_value_edit_mode(true) calls apply_value_change() (which calls
     * ctx->apply() exactly once) and then save_settings().  The return
     * value is false only on a real NVS persistence failure; a snapshot
     * restore is performed inside exit_value_edit_mode on failure. */
    if (safety_check_passed)
    {
        ESP_LOGI("SETTINGS_APPLY", "Applying and persisting %s", ctx->label);

        /* Capture exactly what the user confirmed so the post-save LCD shows
         * the same value that was committed, rather than a stale editor value
         * or a generic success message. */
        char saved_value[LCD_LINE_SIZE];
        memset(saved_value, ' ', sizeof(saved_value));
        saved_value[sizeof(saved_value) - 1] = '\0';
        switch (ctx->edit_type)
        {
        case VALUE_EDIT_NUMERIC:
            snprintf(saved_value, sizeof(saved_value), "%.*f %s",
                     ctx->decimal_places, ctx->current_value,
                     ctx->unit ? ctx->unit : "");
            break;
        case VALUE_EDIT_BOOL:
            snprintf(saved_value, sizeof(saved_value), "%s",
                     ctx->current_value != 0.0f ? "ON" : "OFF");
            break;
        case VALUE_EDIT_SELECT:
            snprintf(saved_value, sizeof(saved_value), "%s",
                     (ctx->options && ctx->selection_index >= 0 &&
                      ctx->selection_index < ctx->max_selection)
                         ? ctx->options[ctx->selection_index]
                         : "");
            break;
        case VALUE_EDIT_LIST:
            snprintf(saved_value, sizeof(saved_value), "%s",
                     (ctx->list && ctx->list_index >= 0 &&
                      ctx->list_index < ctx->list_size)
                         ? ctx->list[ctx->list_index]
                         : "");
            break;
        default:
            break;
        }

        const bool wifi_async_save = (ctx == &value_edit[VALUE_TYPE_WIFI]);
        const bool saved = exit_value_edit_mode(true);

        /* The menu is rebuilt from the canonical runtime state only after
         * the transaction result is known. */
        show_menu_screen(sys_state.menu_state, sys_state.menu_selection);

        /* Wi-Fi persistence is completed by app_services' worker. Its final
         * ON/OFF result is the authoritative LCD feedback. */
        if (wifi_async_save)
        {
            sys_state.pending_confirmation = false;
            return;
        }

        if (saved)
        {
            ESP_LOGI("SETTINGS_TRANSACTION", "SUCCESS label=%s value=%s",
                     ctx->label, saved_value);
            /* The menu has already been restored. Overlay a timed confirmation
             * only after the full NVS transaction and read-back verification
             * succeeded; the flash queue restores the menu when it expires. */
            lcd_flash_saved(ctx->label != NULL ? ctx->label : "Setting",
                            saved_value);
            printf("AUDIT: Parameter changed - %s\n", ctx->label);
        }
        else
        {
            ESP_LOGE("SETTINGS_TRANSACTION", "ROLLBACK label=%s", ctx->label);
            post_buzzer_event(false);
            lcd_flash_info_to("Save Failed     ", "Previous restored", 1200, LCD_SCREEN_MENU);
        }
    }
    else
    {
        reset_value_to_backup();
        sys_state.value_changed = false;
        exit_value_edit_mode(false);

        show_menu_screen(sys_state.menu_state, sys_state.menu_selection);
        lcd_flash_info_to("Change Rejected ", "                ", 1000, LCD_SCREEN_MENU);
    }
    sys_state.pending_confirmation = false;
}

void update_system_parameter(value_edit_context_t *ctx, float value)
{
    if (!ctx->apply)
    {
        printf("System: '%s' has no live-apply handler\n", ctx->label);
        return;
    }
    ctx->apply(value);
}

/**
 * @brief Set the inverter AC output voltage
 * @param voltage_setpoint Desired output voltage (RMS) in volts
 * @return true if successful, false otherwise
 */

// this is a mock implementation - replace with actual hardware using digit
bool inverter_set_output_voltage(float voltage_setpoint)
{
    if (voltage_setpoint != 0.0f &&
        (voltage_setpoint < 100.0f || voltage_setpoint > 240.0f))
    {
        printf("ERROR: Voltage setpoint out of range: %.1f V\n", voltage_setpoint);
        return false;
    }
    printf("HAL: Setting output voltage to %.1f V\n", voltage_setpoint);
    // Update the sys_state output voltage. The descriptor may not exist during
    // an early fault, but the hardware-safe output state must still be recorded.
    if (sys_state.current_value_type != NULL)
    {
        sys_state.current_value_type->current_value = voltage_setpoint;
    }
    sys_state.inverter.output_voltage = voltage_setpoint;
    return true;
}

/**
 * @brief Set the inverter AC output frequency
 * @param frequency_setpoint Desired output frequency in Hz
 * @return true if successful, false otherwise
 */
bool inverter_set_output_frequency(float frequency_setpoint)
{
    if (frequency_setpoint < 45.0f || frequency_setpoint > 65.0f)
    {
        printf("ERROR: Frequency setpoint out of range: %.2f Hz\n", frequency_setpoint);
        return false;
    }

    printf("HAL: Setting output frequency to %.2f Hz\n", frequency_setpoint);

    // Update the sys_state output frequency
    sys_state.inverter.output_frequency = frequency_setpoint;
    return true;
}

/**
 * @brief Set the current limit for overcurrent protection
 * @param current_limit_amps Maximum allowed current in Amps
 * @return true if successful, false otherwise
 */
bool inverter_set_current_limit(float current_limit_amps)
{
    if (current_limit_amps != 0.0f &&
        (current_limit_amps < 1.0f || current_limit_amps > 50.0f))
    {
        printf("ERROR: Current limit out of range: %.1f A\n", current_limit_amps);
        return false;
    }

    printf("HAL: Setting current limit to %.1f A\n", current_limit_amps);

    // Use the idea of ohms law to set current limit
    // Assuming a fixed resistance placeholder for load
    float load_resistance = 10.0f; // Ohms
    float voltage_setpoint = sys_state.inverter.output_voltage;
    float required_voltage = current_limit_amps * load_resistance;
    if (required_voltage > voltage_setpoint)
    {
        printf("WARNING: Current limit too high for current voltage, adjusting voltage\n");
        voltage_setpoint = required_voltage;
        inverter_set_output_voltage(voltage_setpoint);
    }
    sys_state.current_limit = current_limit_amps;

    return true;
}

/**
 * @brief Set the thermal protection temperature limit
 * @param temperature_limit_celsius Maximum allowed temperature in °C
 * @return true if successful, false otherwise
 */
bool thermal_protection_set_limit(float temperature_limit_celsius)
{
    if (temperature_limit_celsius < 40.0f || temperature_limit_celsius > 85.0f)
    {
        printf("ERROR: Temperature limit out of range: %.1f °C\n", temperature_limit_celsius);
        return false;
    }

    printf("HAL: Setting temperature limit to %.1f °C\n", temperature_limit_celsius);
    sys_state.temperature_limit = temperature_limit_celsius;

    return true;
}

/**
 * @brief Set the battery low voltage cutoff threshold
 * @param cutoff_voltage Battery voltage threshold for shutdown in Volts
 * @return true if successful, false otherwise
 */
bool battery_monitor_set_cutoff(float cutoff_voltage)
{
    battery_profile_t *profile = &sys_state.battery_profile;
    if (cutoff_voltage < profile->cutoff_voltage_min_v ||
        cutoff_voltage >= profile->recharge_voltage_v ||
        cutoff_voltage > profile->high_battery_voltage_v)
    {
        printf("ERROR: Battery cutoff voltage out of range: %.2f V\n", cutoff_voltage);
        return false;
    }
    printf("HAL: Setting battery cutoff voltage to %.2f V\n", cutoff_voltage);
    profile->cutoff_voltage_v = cutoff_voltage;
    sys_state.battery_cutoff = cutoff_voltage;
    sys_state.cutoff_voltage = cutoff_voltage;

    return true;
}

// ============================================================================
// MONITORING AND PROTECTION TASKS
// ============================================================================

/**
 * @brief Thermal monitoring task - runs periodically to check temperature
 */
void thermal_monitoring_task(void *pvParameters)
{
    if (!task_watchdog_register("thermal_monitoring_task"))
    {
        /* A TWDT task must not continue unprotected. */
        vTaskDelete(NULL);
        return;
    }
    const TickType_t xFrequency = pdMS_TO_TICKS(500); // Check every 500ms
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (1)
    {

        task_watchdog_feed();
        // Read temperature from ADC
        // uint16_t adc_value = adc1_get_raw(ADC1_CHANNEL_3);

        // Convert ADC to temperature
        // float voltage = (adc_value / 4095.0f) * 3.3f;
        // Calculate temperature using Steinhart-Hart equation

        // Check against threshold
        // if (temperature > g_system.temperature_limit) {
        //     printf("THERMAL SHUTDOWN: %.1f °C\n", temperature);
        //     g_hw_state.overtemp_flag = true;
        //     shutdown_inverter();
        // }

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void set_system_timeout(uint32_t timeout_ms)
{
    sys_state.system_timeout = timeout_ms;
    printf("System timeout set to %lu ms\n", timeout_ms);
}

/**
 * @brief Battery monitoring task - checks battery voltage continuously
 */
void battery_monitoring_task(void *pvParameters)
{
    if (!task_watchdog_register("battery_monitoring_task"))
    {
        /* A TWDT task must not continue unprotected. */
        vTaskDelete(NULL);
        return;
    }
    const TickType_t xFrequency = pdMS_TO_TICKS(1000); // Check every 1 second
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (1)
    {

        task_watchdog_feed();
        /* adc_task() owns the battery ADC channel and publishes the
         * system-scaled pack voltage. This task must not overwrite it with
         * a fixed dummy count or a 12 V-only divider formula. */
        const float voltage = sys_state.inverter.battery.voltage;
        const float cutoff = sys_state.battery_profile.cutoff_voltage_v;

        // Check against the active profile's scaled cutoff threshold.
        if (voltage > 0.0f && voltage < cutoff &&
            sys_state.inverter.inverter_state == INVERTER_ON)
        {
            // Generate error flag and shutdown
            printf("BATTERY LOW: %.2f V - SHUTTING DOWN\n", voltage);
            shutdown_inverter();
        }

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

/**
 * @brief Emergency shutdown - immediately disable all outputs
 */
void inverter_emergency_shutdown(void)
{
    gpio_set_level(GPIO_POWER_RELAY, 0);
    sys_state.inverter.inverter_state = INVERTER_OFF;
    sys_state.inverter.inverter_active = false;
    sys_state.system_ready = false;
    lcd_show_fault("EMERGENCY HALT  ", "All outputs off ");
}

/*
 * =============================================================================
 * STEP 5: MAIN APPLICATION ENTRY POINT
 * =============================================================================
 */

/**
 * @brief Main application task
 */

/*
 * =============================================================================
 * STEP 6: RUNTIME EXAMPLE AND TESTING FUNCTIONS
 * =============================================================================
 */

void log_all_error_flags(uint32_t flags)
{
    if (flags == 0)
    {
        ESP_LOGI("ERROR_FLAGS", "No errors set");
        return;
    }

    ESP_LOGW("ERROR_FLAGS", "Active error flags: 0x%02X", (unsigned int)flags);

    if (flags & ERR_OVER_TEMP)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_OVER_TEMP (0x01)");
    if (flags & ERR_OVERLOAD)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_OVERLOAD (0x02)");
    if (flags & ERR_BATTERY_VOLTAGE)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_BATTERY_VOLTAGE (0x100)");
    if (flags & ERR_LOW_BAT)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_LOW_BAT (0x04)");
    if (flags & ERR_UNDER_VOLTAGE)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_UNDER_VOLTAGE (0x200)");
    if (flags & ERR_OVER_VOLTAGE)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_OVER_VOLTAGE (0x400)");
    if (flags & ERR_INVERTER_VOLTAGE)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_INVERTER_VOLTAGE (0x800)");
    if (flags & ERR_AC_FAULT)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_AC_FAULT (0x08)");
    if (flags & ERR_FAN_FAIL)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_FAN_FAIL (0x10)");
    if (flags & ERR_EEPROM)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_EEPROM (0x20)");
    if (flags & ERR_HIGH_BAT)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_HIGH_BAT (0x40)");
    if (flags & ERR_SHORT_CIRCUIT)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_SHORT_CIRCUIT (0x80)");
    if (flags & ERR_SYSTEM_FAILURE)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_SYSTEM_FAILURE (0x1000)");
    if (flags & ERR_OVER_UNDER_VOLTAGE)
        ESP_LOGW("ERROR_FLAGS", "  ✓ ERR_OVER_UNDER_VOLTAGE (0x2000)");
}

// ================== UNIFIED MENU INPUT HANDLER ==================

// Helper functions for menu handling
void toggle_display()
{
    sys_state.display.display_on = !sys_state.display.display_on;
    LCD_power(sys_state.display.display_on);
    update_led(LED_STATUS, sys_state.display.display_on ? 100 : 0);
}

/* ── navigate_to_menu() ─────────────────────────────────────────────────── */
void navigate_to_menu(menu_state_t menu)
{
    sys_state.display.current_menu = menu;
    show_menu_screen(menu, 0);
}

// battery sub menu voltage setting
#define MAIN_MENU_ITEM_COUNT 3 // Type, Voltage, Cutoff

static int voltage_levels[VOLTAGE_TYPE_COUNT] = {12, 24, 48}; // Supported voltage levels

int get_voltage_index(int voltage)
{
    // Find the index of the given voltage in the voltage_levels array
    // Returns 0 for 12V, 1 for 24V, 2 for 48V, or defaults to 0 if not found
    if (voltage < 12 || voltage > 48)
    {
        return 0; // default to 12V if out of range
    }
    // Check for code to match each voltage level
    // Recall that the voltage levels might differ with some values e.g. 12V, 24V, 48V
    for (int i = 0; i < VOLTAGE_TYPE_COUNT; i++)
    {
        if (voltage_levels[i] == voltage)
        {
            return i; // Return the index of the matching voltage
        }
    }
    return 0; // default to 12V
}

/**
 * @brief Validate and clamp settings after loading from NVS.
 *
 * Runs range checks that a single nvs_get_* success/failure can't catch —
 * a value can be technically present in flash and still be dangerous
 * (wrong order relative to another setting, or corrupted into an
 * out-of-range number without being an ESP_ERR_NVS_NOT_FOUND).
 *
 * @return true if every value needed a value changed from what was loaded
 *         (caller should persist the corrected values back to NVS).
 */
static bool validate_and_clamp_settings(void)
{
    bool corrected = false;

    if (sys_state.buzzer_volume > 100U)
    {
        ESP_LOGW(TAG_SYS, "Invalid buzzer volume %u loaded; clamping to 100%%",
                 (unsigned)sys_state.buzzer_volume);
        sys_state.buzzer_volume = 100U;
        corrected = true;
    }

    if (sys_state.battery_profile.nominal_voltage != VOLTAGE_SYSTEM_12V &&
        sys_state.battery_profile.nominal_voltage != VOLTAGE_SYSTEM_24V &&
        sys_state.battery_profile.nominal_voltage != VOLTAGE_SYSTEM_48V)
    {
        ESP_LOGE(TAG_SYS, "Invalid battery voltage system %d loaded — resetting profile to 12V",
                 sys_state.battery_profile.nominal_voltage);
        battery_profile_t regenerated;
        battery_type_t type = sys_state.battery_profile.profile_id < BATTERY_TYPE_COUNT
                                  ? (battery_type_t)sys_state.battery_profile.profile_id
                                  : BATTERY_AGM;
        const float configured_capacity = sys_state.battery_profile.capacity_ah;
        const uint16_t capacity =
            isfinite(configured_capacity) &&
                    configured_capacity >= (float)BATTERY_CAPACITY_MIN_AH &&
                    configured_capacity <= (float)BATTERY_CAPACITY_MAX_AH
                ? (uint16_t)lroundf(configured_capacity)
                : (uint16_t)BATTERY_CAPACITY_DEFAULT_AH;
        if (battery_generate_profile(type, VOLTAGE_SYSTEM_12V, capacity,
                                     &regenerated))
        {
            sys_state.battery_profile = regenerated;
            sync_battery_estimator_configuration();
        }
        corrected = true;
    }

    if (sys_state.battery_profile.profile_id >= BATTERY_TYPE_COUNT)
    {
        ESP_LOGE(TAG_SYS, "Invalid battery type %d loaded — resetting to AGM",
                 sys_state.battery_profile.profile_id);
        battery_profile_t regenerated;
        battery_generate_profile(BATTERY_AGM, VOLTAGE_SYSTEM_12V,
                                 (uint16_t)BATTERY_CAPACITY_DEFAULT_AH,
                                 &regenerated);
        sys_state.battery_profile = regenerated;
        sys_state.battery_profile.profile_id = BATTERY_AGM;
        corrected = true;
    }

    /* ---- Battery capacity ---- */
    if (!isfinite(sys_state.battery_profile.capacity_ah) ||
        sys_state.battery_profile.capacity_ah < (float)BATTERY_CAPACITY_MIN_AH ||
        sys_state.battery_profile.capacity_ah > (float)BATTERY_CAPACITY_MAX_AH)
    {
        ESP_LOGW(TAG_SYS,
                 "Battery capacity %.2fAh outside %u..%uAh; restoring %uAh",
                 (double)sys_state.battery_profile.capacity_ah,
                 (unsigned)BATTERY_CAPACITY_MIN_AH,
                 (unsigned)BATTERY_CAPACITY_MAX_AH,
                 (unsigned)BATTERY_CAPACITY_DEFAULT_AH);
        const battery_type_t type =
            sys_state.battery_profile.profile_id < BATTERY_TYPE_COUNT
                ? (battery_type_t)sys_state.battery_profile.profile_id
                : BATTERY_AGM;
        const voltage_system_t voltage =
            (sys_state.battery_profile.nominal_voltage == VOLTAGE_SYSTEM_12V ||
             sys_state.battery_profile.nominal_voltage == VOLTAGE_SYSTEM_24V ||
             sys_state.battery_profile.nominal_voltage == VOLTAGE_SYSTEM_48V)
                ? (voltage_system_t)sys_state.battery_profile.nominal_voltage
                : VOLTAGE_SYSTEM_12V;
        battery_profile_t regenerated;
        if (battery_generate_profile(type, voltage,
                                     (uint16_t)BATTERY_CAPACITY_DEFAULT_AH,
                                     &regenerated))
        {
            sys_state.battery_profile = regenerated;
            sync_battery_estimator_configuration();
            corrected = true;
        }
    }

    /* ---- Battery cutoff voltage ---- */
    float cutoff_floor = sys_state.battery_profile.cutoff_voltage_min_v;
    if (sys_state.battery_profile.cutoff_voltage_v < cutoff_floor)
    {
        ESP_LOGW(TAG_SYS, "Cutoff %.2fV below hw floor %.2fV — clamping",
                 sys_state.battery_profile.cutoff_voltage_v, cutoff_floor);
        sys_state.battery_profile.cutoff_voltage_v = cutoff_floor;
        corrected = true;
    }

    /* ---- Battery recharge voltage vs its own ceiling ---- */
    float recharge_ceiling = sys_state.battery_profile.high_battery_voltage_v;
    if (sys_state.battery_profile.recharge_voltage_v > recharge_ceiling)
    {
        ESP_LOGW(TAG_SYS, "Recharge %.2fV above hw ceiling %.2fV — clamping",
                 sys_state.battery_profile.recharge_voltage_v, recharge_ceiling);
        sys_state.battery_profile.recharge_voltage_v = recharge_ceiling;
        corrected = true;
    }

    /* ---- Cross-check: cutoff must stay below recharge by a safety
     * margin, otherwise the system could oscillate between "shut down,
     * low battery" and "resume, still low battery" every few seconds. ---- */
    const float CUTOFF_RECHARGE_MARGIN_V = 0.3f;
    if (sys_state.battery_profile.cutoff_voltage_v >=
        sys_state.battery_profile.recharge_voltage_v - CUTOFF_RECHARGE_MARGIN_V)
    {
        ESP_LOGE(TAG_SYS,
                 "Cutoff (%.2fV) too close to/above recharge (%.2fV) — "
                 "forcing recharge = cutoff + %.1fV",
                 sys_state.battery_profile.cutoff_voltage_v,
                 sys_state.battery_profile.recharge_voltage_v,
                 CUTOFF_RECHARGE_MARGIN_V);
        sys_state.battery_profile.recharge_voltage_v =
            sys_state.battery_profile.cutoff_voltage_v + CUTOFF_RECHARGE_MARGIN_V;

        if (sys_state.battery_profile.recharge_voltage_v > recharge_ceiling)
        {
            sys_state.battery_profile.recharge_voltage_v = recharge_ceiling;
            sys_state.battery_profile.cutoff_voltage_v =
                recharge_ceiling - CUTOFF_RECHARGE_MARGIN_V;
        }
        corrected = true;
    }

    /* ---- Current Limit---- */
    if (sys_state.current_limit < 1.0f || sys_state.current_limit > 50.0f)
    {
        ESP_LOGW(TAG_SYS, "Current limit %.1fA out of range — clamping",
                 sys_state.current_limit);
        sys_state.current_limit = clamp_float(sys_state.current_limit, 1.0f, 50.0f);
        corrected = true;
    }

    /* ---- Temperature alarm ---- */
    if (sys_state.temperature_limit < 40.0f || sys_state.temperature_limit > HEATSINK_TEMP_MAX)
    {
        ESP_LOGW(TAG_SYS, "Temp alarm %.1fC out of range — clamping",
                 sys_state.temperature_limit);
        sys_state.temperature_limit = clamp_float(sys_state.temperature_limit, 40.0f, HEATSINK_TEMP_MAX);
        corrected = true;
    }

    /* ---- Output voltage / voltage threshold ---- */
    if (sys_state.inverter.output_voltage < 100.0f || sys_state.inverter.output_voltage > 240.0f)
    {
        ESP_LOGW(TAG_SYS, "Output voltage %.1fV out of range — clamping",
                 sys_state.inverter.output_voltage);
        sys_state.inverter.output_voltage = clamp_float(sys_state.inverter.output_voltage, 100.0f, 240.0f);
        corrected = true;
    }
    if (sys_state.settings.voltage_threshold < 100.0f || sys_state.settings.voltage_threshold > 240.0f)
    {
        sys_state.settings.voltage_threshold = clamp_float(sys_state.settings.voltage_threshold, 100.0f, 240.0f);
        corrected = true;
    }

    /* ---- Output frequency ---- */
    if (sys_state.inverter.output_frequency < 45.0f || sys_state.inverter.output_frequency > 65.0f)
    {
        ESP_LOGW(TAG_SYS, "Output frequency %.2fHz out of range — clamping",
                 sys_state.inverter.output_frequency);
        sys_state.inverter.output_frequency = clamp_float(sys_state.inverter.output_frequency, 45.0f, 65.0f);
        corrected = true;
    }
    if (sys_state.settings.frequency_range < MIN_FREQUENCY || sys_state.settings.frequency_range > MAX_FREQUENCY)
    {
        sys_state.settings.frequency_range = (sys_state.settings.frequency_range < MIN_FREQUENCY)
                                                 ? MIN_FREQUENCY
                                                 : MAX_FREQUENCY;
        corrected = true;
    }

    /* ---- System timeout: floor matches MIN_OFF_TIME_MS (rapid-cycle
     * protection already used elsewhere in the file); ceiling is a
     * sane upper bound so a corrupted value can't leave the menu open
     * "forever". ---- */
    if (sys_state.system_timeout < MIN_OFF_TIME_MS || sys_state.system_timeout > 600000)
    {
        ESP_LOGW(TAG_SYS, "System timeout %lu ms out of range — clamping",
                 (unsigned long)sys_state.system_timeout);
        sys_state.system_timeout = (sys_state.system_timeout < MIN_OFF_TIME_MS)
                                       ? MIN_OFF_TIME_MS
                                       : 600000;
        sys_state.settings.system_timeout = (int32_t)sys_state.system_timeout;
        corrected = true;
    }

    /* ---- Scroll speed / enable ---- */
    if (sys_state.display.scroll_speed < 1 || sys_state.display.scroll_speed > 10)
    {
        sys_state.display.scroll_speed = DEFAULT_SCROLL_SPEED;
        corrected = true;
    }
    if (sys_state.display.scroll_enabled && sys_state.display.scroll_speed == 0)
    {
        sys_state.display.scroll_speed = DEFAULT_SCROLL_SPEED;
        corrected = true;
    }
    sys_state.display.scroll_enabled = sys_state.display.scroll_enabled ? 1 : 0;
    sys_state.display.auto_shutdown_enabled = sys_state.display.auto_shutdown_enabled ? 1 : 0;

    /* ---- Backlight timeout: 0 is a valid "never dim" sentinel, but
     * 1–4 seconds is almost certainly a corrupted/garbage value rather
     * than an intentional setting. ---- */
    if (sys_state.display.backlight_timeout > 0 && sys_state.display.backlight_timeout < 5)
    {
        sys_state.display.backlight_timeout = 5;
        corrected = true;
    }

    /* ---- Brightness ---- */
    if (sys_state.display.brightness < 0 || sys_state.display.brightness > 255)
    {
        sys_state.display.brightness = clamp_float(sys_state.display.brightness, 0, 255);
        corrected = true;
    }

    sync_battery_voltage_state();
    sync_battery_protection_thresholds();
    return corrected;
}

/* ── menu_exit() ────────────────────────────────────────────────────────── */
void menu_exit(void)
{
    lcd_flash_info("Exiting menu... ", "                ", 1000);
    sys_state.display.current_menu = MAIN_MENU;
}

#define MAX_PROFILES 3

/* ── show_profile_on_lcd() ──────────────────────────────────────────────── */
void show_profile_on_lcd(battery_profile_t *profile)
{
    char l[LCD_LINE_SIZE], v[LCD_LINE_SIZE];
    snprintf(l, LCD_LINE_SIZE, "Battery:%4.1fV  ",
             profile->nominal_voltage_actual_v);
    snprintf(v, LCD_LINE_SIZE, "Cutoff:%5.1fV   ",
             profile->cutoff_voltage_v);
    lcd_show_monitor_detail(l, v);
}

// Assume that these are the possible frequency options or ranges
#define MIN_FREQUENCY 50  // Minimum frequency in Hz
#define MAX_FREQUENCY 200 // Maximum frequency in Hz
#define FREQUENCY_STEP 1  // Frequency step size (1 Hz)

// Function to save the frequency setting to NVS
void save_frequency_to_nvs(int frequency)
{
    nvs_handle_t nvs_handler;
    esp_err_t err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READWRITE, &nvs_handler);
    if (err == ESP_OK)
    {
        err = nvs_set_i32(nvs_handler, FREQUENCY_SETTING_KEY, frequency);
        if (err == ESP_OK)
        {
            err = storage_nvs_commit_close(nvs_handler);
        }
        else
        {
            storage_nvs_close(nvs_handler);
        }
        if (err != ESP_OK)
        {
            ESP_LOGE("NVS", "frequency save failed: %s", esp_err_to_name(err));
        }
    }
}

// ================== INITIALIZATION ==================
// =============== INITIALIZE MENU SYSTEM ===============
esp_err_t init_menu_system()
{
    esp_err_t init_err = ESP_OK;
    /* Create the save-serialisation mutex with static backing storage so it
     * is available before load_settings() runs.  Using a static semaphore
     * avoids a heap allocation and, crucially, eliminates the race where two
     * concurrent first-callers both see s_save_mutex == NULL and each create
     * their own private mutex, rendering the serialisation useless. */
    if (!s_save_mutex)
    {
        s_save_mutex = xSemaphoreCreateMutexStatic(&s_save_mutex_storage);
        if (!s_save_mutex)
        {
            ESP_LOGE(TAG_SYS, "FATAL: could not create settings save mutex");
            return ESP_ERR_NO_MEM;
        }
    }

    /* Keep controls inhibited until settings, battery profile, and security
     * policy have been loaded and validated. */
    sys_state.menu_state = MENU_NONE;
    sys_state.system_ready = false;
    sys_state.inverter.inverter_state = INVERTER_OFF;
    sys_state.menu_selection = 0;
    sys_state.pending_confirmation = false;
    // lcd_display_state
    sys_state.lcd_state.blink_state = false;
    sys_state.lcd_boot_state.boot_screen_timestamp_ms = 0;
    sys_state.inverter.battery.battery_last_update_tick = 0;
    // Clear any previous menu editing context
    memset(&menu_edit, 0, sizeof(menu_edit));
    battery_profile_t *profile = &sys_state.battery_profile;
    battery_system_init(profile);
    printf("Loading battery profile from NVS...\n");
    if (!load_settings())
    {
        init_err = ESP_ERR_INVALID_STATE;
        ESP_LOGW(TAG_SYS, "Settings were missing or corrected; retaining validated defaults");
        if (profile->capacity_ah <= 0.0f || profile->nominal_voltage == 0)
        {
            battery_generate_profile(DEFAULT_BATTERY_PROFILE,
                                     VOLTAGE_SYSTEM_12V,
                                     200,
                                     profile);
        }
    }
    quiet_hours_restore_manual_time();
    sys_state.system_ready = true;
    printf("System initialization complete. Ready for operation.\n");
    return init_err;
}

// ================== RESTORE STATE ON WAKE =================
esp_err_t restore_from_deep_sleep()
{
    // RTC restore is now handled in init_system_state()
    // This function can be called for additional setup if needed
    ESP_LOGI("RTC", "RTC memory magic: 0x%08lX", rtc_mem.magic_flag);
    ESP_LOGI("RTC", "Wake count: %lu", rtc_mem.wake_count);
    return ESP_OK;
}

/* ── enter_deep_sleep() ──────────────────────────────────────────────────── */
void enter_deep_sleep(uint32_t sleep_seconds)
{
    rtc_mem.magic_flag = RTC_MAGIC_FLAG;
    rtc_mem.last_sleep_time = xTaskGetTickCount();
    rtc_mem.was_inverter_active = sys_state.inverter.inverter_active;
    rtc_mem.ac_was_connected = sys_state.inverter.connected;
    rtc_mem.last_error = (uint32_t)sys_state.error.error_flags;

    char v[LCD_LINE_SIZE];
    snprintf(v, LCD_LINE_SIZE, "Wake in: %lus   ", sleep_seconds);
    lcd_flash_info("Entering Sleep  ", v, 2000);

    save_settings();
    post_buzzer_event(true);
    update_led(LED_STATUS, 0);
    gpio_set_level(GPIO_POWER_RELAY, 0);

    esp_err_t err = esp_sleep_enable_timer_wakeup(sleep_seconds * 1000000ULL);
    if (err != ESP_OK)
    {
        ESP_LOGE("RTC", "Failed to configure timer wakeup: %s", esp_err_to_name(err));
        return;
    }

    err = esp_sleep_enable_ext1_wakeup(wakeup_pin_mask,
                                       ESP_EXT1_WAKEUP_ALL_LOW);
    if (err != ESP_OK)
    {
        ESP_LOGE("RTC", "Failed to configure GPIO wakeup: %s", esp_err_to_name(err));
        return;
    }
    gpio_reset_pin(GPIO_PWR_BTN);
    gpio_reset_pin(GPIO_BUZZER);
    gpio_reset_pin(GPIO_STATUS_LED);
    gpio_reset_pin(GPIO_ERROR_LED);
    gpio_reset_pin(GPIO_POWER_RELAY);
    gpio_reset_pin(GPIO_BTN_UP);
    gpio_reset_pin(GPIO_BTN_DOWN);
    gpio_reset_pin(GPIO_BTN_ENTER);
    gpio_reset_pin(GPIO_BTN_BACK);
    gpio_reset_pin(GPIO_NEPA_INPUT);

    vTaskDelay(pdMS_TO_TICKS(2000));
    esp_deep_sleep_start();
}

// ================== DEEP SLEEP INITIALIZATION ==================
void init_deep_sleep(uint64_t wakeup_pin_mask, int wakeup_time_sec)
{
    // Configure wakeup sources
    if (wakeup_pin_mask != 0)
    {
        esp_sleep_enable_ext0_wakeup(wakeup_pin_mask, ESP_EXT1_WAKEUP_ALL_LOW); // Configure specific pin
        // OR for multiple pins:
        // esp_sleep_enable_ext1_wakeup(wakeup_pin_mask, ESP_EXT1_WAKEUP_ANY_HIGH);
    }

    if (wakeup_time_sec > 0)
    {
        esp_sleep_enable_timer_wakeup(wakeup_time_sec * 1000000); // Convert seconds to microseconds
    }

    // Configure power domains
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_AUTO);
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_SLOW_MEM, ESP_PD_OPTION_ON);
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_FAST_MEM, ESP_PD_OPTION_OFF);
    esp_sleep_pd_config(ESP_PD_DOMAIN_XTAL, ESP_PD_OPTION_OFF);
    // Isolate GPIO pins to reduce power consumption
    for (int i = 0; i < GPIO_PIN_COUNT; i++)
    {
        if ((wakeup_pin_mask & (1ULL << i)) == 0)
        {
            rtc_gpio_isolate(GPIO_NUM_0 + (i));
        };
    }

// Optional: Disable brownout detector for lower power consumption
#ifdef CONFIG_ESP32_BROWNOUT_DET
    disable_brownout();
#endif
};

void handle_wakeup(void)
{
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    const char *r0;
    switch (cause)
    {
    case ESP_SLEEP_WAKEUP_TIMER:
        r0 = "Woke by Timer   ";
        break;
    case ESP_SLEEP_WAKEUP_EXT0:
        r0 = "Woke by Button  ";
        break;
    default:
        r0 = "Cold Boot       ";
        break;
    }

    char r1[LCD_LINE_SIZE] = "                ";
    if (rtc_mem.last_sleep_time > 0)
    {
        uint32_t dur =
            (xTaskGetTickCount() - rtc_mem.last_sleep_time) / 1000;
        snprintf(r1, LCD_LINE_SIZE, "Slept %lds", (long)dur);
    }
    if (rtc_mem.last_error)
    {
        snprintf(r1, LCD_LINE_SIZE, "Recovered err   ");
        sys_state.error.error_flags |= rtc_mem.last_error;
    }

    lcd_flash_info(r0, r1, 3000);
    vTaskDelay(pdMS_TO_TICKS(3000));
}

/* ── adjust_calibration_setting() ───────────────────────────────────────── */
void adjust_calibration_setting(button_event_info_t btn)
{
    static uint8_t calib_step = 0;
    button_id_t button_id = gpio_to_button_id(btn.button_id);

    switch (calib_step)
    {
    case 0:
        lcd_show_menu("Calibration Menu", "1.Bat 2.Current ");
        if (button_id == BTN_ENTER)
        {
            calib_step = (sys_state.display.menu_position == 8)
                             ? 10
                             : sys_state.display.menu_position + 1;
        }
        if (button_id == BTN_BACK)
        {
            sys_state.display.current_menu = MAIN_MENU;
            calib_step = 0;
        }
        break;
    case 1:
    {
        const float known = (sys_state.battery_profile.nominal_voltage >= 11.0f)
                                ? sys_state.battery_profile.nominal_voltage
                                : 12.0f;
        char calibration_prompt[LCD_LINE_SIZE];
        snprintf(calibration_prompt, sizeof(calibration_prompt),
                 "Connect known%uV", (unsigned)known);
        lcd_show_menu("Bat Calibration ", calibration_prompt);
        if (button_id == BTN_ENTER)
        {
            sys_state.inverter.battery_voltage_calibration =
                known - sys_state.inverter.battery.voltage;
            sys_state.inverter.battery.voltage +=
                sys_state.inverter.battery_voltage_calibration;
            save_settings();
            lcd_flash_info("Calibration Done", "                ", 1000);
            post_inverter_success_event();
            calib_step = 0;
            sys_state.display.current_menu = MAIN_MENU;
        }
        if (button_id == BTN_BACK)
        {
            calib_step = 0;
            sys_state.display.current_menu = MAIN_MENU;
            show_menu_screen(MAIN_MENU, 0);
        }
        break;
    }
    case 10:
        perform_factory_reset();
        calib_step = 0;
        sys_state.display.current_menu = MAIN_MENU;
        show_menu_screen(MAIN_MENU, 0);
        break;
    }
}

// ================== UPDATED INPUT HANDLER ==================
void update_activity()
{
    const TickType_t now = xTaskGetTickCount();
    sys_state.flags.last_user_activity = now;
    sys_state.flags.last_power_event = now;
    sys_state.last_activity_time = esp_timer_get_time() / 1000;

    /* Any user activity wakes the physical display if it was previously
     * blanked by an older display-power path. */
    if (!sys_state.display.display_on)
    {
        sys_state.display.display_on = true;
        LCD_power(true);
        update_led(LED_STATUS, 100);
    }
}

static bool ui_standby_allowed(void)
{
    if (sys_state.menu_state != MENU_NONE ||
        sys_state.value_edit_mode ||
        sys_state.in_confirmation_screen ||
        sys_state.in_info_screen ||
        sys_state.in_detail_view)
    {
        return false;
    }

    if (sys_lcd.screen != LCD_SCREEN_MAIN ||
        lcd_is_startup_active())
    {
        return false;
    }

    /* Never replace an active startup transition with the idle saver. */
    if (sys_state.inverter.inverter_state == INVERTER_STARTING)
    {
        return false;
    }

    return true;
}

// ================== UI TIMEOUT / STANDBY TASK ==================
/* Called by the existing app_main loop instead of creating a dedicated
 * 2 KiB Display Timeout task. Menu timeout handling already runs in app_main;
 * this tick retains the original one-second cadence for display standby. */
void display_timeout_tick(void)
{
    static int64_t last_check_ms = 0;
    const int64_t now_ms = esp_timer_get_time() / 1000;

    if (last_check_ms != 0 && (now_ms - last_check_ms) < 1000)
    {
        return;
    }
    last_check_ms = now_ms;

    /* Display-only standby saver; never changes inverter electrical state. */
    if (ui_standby_allowed() &&
        now_ms - sys_state.last_activity_time >= UI_STANDBY_TIMEOUT_MS)
    {
        const uint8_t soc = (uint8_t)fmaxf(0.0f,
                                           fminf(100.0f, battery_estimator_get_soc(&bat_estimate)));
        const bool ac_connected = sys_state.inverter.connected;
        lcd_show_standby(sys_state.inverter.battery.voltage,
                         soc, ac_connected);
    }
}

// Initialize LCD power control (call once at startup)
esp_err_t lcd_power_init()
{
    // Configure power control GPIO
    gpio_config_t pwr_conf = {
        .pin_bit_mask = (1ULL << GPIO_LCD_POWER),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE};
    esp_err_t err = gpio_config(&pwr_conf);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG_SYS, "LCD power GPIO configuration failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    // Configure PWM backlight
    ledc_timer_config_t timer_conf = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LCD_PWM_RES,
        .timer_num = LCD_BACKLIGHT_LEDC_TIMER,
        .freq_hz = LCD_PWM_FREQ};
    err = ledc_timer_config(&timer_conf);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG_SYS, "LCD backlight timer configuration failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    ledc_channel_config_t ch_conf = {
        .gpio_num = GPIO_LCD_BACKLIGHT,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LCD_BACKLIGHT_LEDC_CHANNEL,
        .timer_sel = LCD_BACKLIGHT_LEDC_TIMER};
    err = ledc_channel_config(&ch_conf);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG_SYS, "LCD backlight channel configuration failed: %s",
                 esp_err_to_name(err));
    }
    return err;
}

// Control LCD power (true = on, false = off)
void LCD_power(bool enable)
{
    if (enable)
    {
        // Power sequence: Enable LCD first, then backlight
        gpio_set_level(GPIO_LCD_POWER, 1);
        vTaskDelay(pdMS_TO_TICKS(10));                                       // Short delay for LCD to stabilize
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LCD_BACKLIGHT_LEDC_CHANNEL, 128); // 50% brightness
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LCD_BACKLIGHT_LEDC_CHANNEL);
    }
    else
    {
        // Power sequence: Disable backlight first, then LCD
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LCD_BACKLIGHT_LEDC_CHANNEL, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LCD_BACKLIGHT_LEDC_CHANNEL);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(GPIO_LCD_POWER, 0);
    }
}

// Optional: Set backlight brightness (0-255)
void lcd_set_brightness(uint8_t brightness)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LCD_BACKLIGHT_LEDC_CHANNEL, brightness);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LCD_BACKLIGHT_LEDC_CHANNEL);
}

static bool is_valid_error_code(uint32_t error)
{
    switch ((system_errors_t)error)
    {
    case ERR_NONE:
    case ERR_OVER_TEMP:
    case ERR_OVERLOAD:
    case ERR_BATTERY_VOLTAGE:
    case ERR_LOW_BAT:
    case ERR_UNDER_VOLTAGE:
    case ERR_OVER_VOLTAGE:
    case ERR_INVERTER_VOLTAGE:
    case ERR_AC_FAULT:
    case ERR_FAN_FAIL:
    case ERR_EEPROM:
    case ERR_HIGH_BAT:
    case ERR_SHORT_CIRCUIT:
    case ERR_SYSTEM_FAILURE:
    case ERR_OVER_UNDER_VOLTAGE:
        return true;

    default:
        return false;
    }
}

esp_err_t init_system_state()
{
    esp_err_t init_err = ESP_OK;

    // ✅ STEP 1: Clear system state
    memset(&sys_state, 0, sizeof(sys_state));

    // ✅ STEP 1.5: Bring up the graduated protection state machine before
    // anything else touches sys_state.error.error_flags. Thresholds get
    // re-synced to the actual battery profile once it's loaded below.
    if (!protection_init())
    {
        ESP_LOGE(TAG_SYS, "FATAL: protection_init failed");
        init_err = ESP_ERR_INVALID_STATE;
    }

    // ✅ STEP 2: Initialize safe defaults
    sys_state.inverter.temperature = 25.0f; // Safe room temperature
    sys_state.inverter.inverter_active = false;
    sys_state.inverter.connected = false;

    /* System flags */
    sys_state.system_ready = false;
    sys_state.system_active = false;
    sys_state.output_enabled = false;
    sys_state.calibration_valid = false;
    sys_state.adc_ready = false;
    sys_state.hold_start_time = 0;

    /* Battery defaults */
    sys_state.battery_voltage_system = (uint8_t)VOLTAGE_SYSTEM_12V;
    sys_state.inverter.battery_voltage_system = (uint8_t)VOLTAGE_SYSTEM_12V;
    sys_state.battery_cutoff = 11.05f;
    sys_state.sound_enabled = true;
    sys_state.quiet_hours_enabled = false;
    sys_state.quiet_hours_start = 22;
    sys_state.quiet_hours_end = 6;
    sys_state.utc_offset_hours = 0;
    sys_state.low_battery = false;

    // Initialize system parameters with default values
    sys_state.inverter.battery.voltage = 0.0f;
    sys_state.inverter.output_voltage = 230.0f;
    sys_state.inverter.inverter_output_voltage = 0.0f;
    sys_state.inverter.fan_voltage = 0;
    sys_state.inverter.output_frequency = 50.0f;
    sys_state.inverter.over_under_voltage = 0.0f;
    sys_state.temperature_limit = 60.0f;
    sys_state.current_limit = 30.0f;
    sys_state.temperature_limit = 70.0f;
    sys_state.cutoff_voltage = 48.0f;

    // Initialize value adjustment context
    sys_state.current_value_type = NULL;
    sys_state.value_edit_mode = false;
    sys_state.value_changed = false;
    sys_state.pending_confirmation = false;
    sys_state.repeat_count = 0;
    sys_state.fast_increment_active = false;

    /* UI / menu */
    sys_state.menu_state = MAIN_MENU;
    sys_state.menu_selection = 0;
    sys_state.in_detail_view = false;
    sys_state.safety_conditions_met = true; // Set based on actual conditions
    sys_state.last_activity_time = 0;
    sys_state.power_button_sequence_count = 0;

    /* Error handling - SAFE initialization */
    sys_state.error.error_flags = 0; // Clear all flags
    sys_state.fault_flags = 0;
    sys_state.error_count = 0;

    /* Timing */
    sys_state.last_activity_time = esp_timer_get_time() / 1000;
    sys_state.flags.last_user_activity = xTaskGetTickCount();
    sys_state.flags.last_power_event = xTaskGetTickCount();

    /* Display */
    sys_state.display.display_on = true;
    sys_state.display.scroll_enabled = false;
    sys_state.display.scroll_speed = DEFAULT_SCROLL_SPEED;

    /* Output voltage and current */
    sys_state.inverter.output_voltage = 230.0f;
    sys_state.inverter.output_current = 0.0f;

    // ✅ STEP 0: CHECK IF COLD BOOT AND CLEAR RTC FIRST
    esp_sleep_wakeup_cause_t wakeup_cause = esp_sleep_get_wakeup_cause();

    ESP_LOGI(TAG_SYS, "Wakeup cause: %d", wakeup_cause);
    if (wakeup_cause != ESP_SLEEP_WAKEUP_UNDEFINED &&
        is_valid_error_code(rtc_mem.last_error))
    {
        ESP_LOGW(TAG_SYS, "⚠️ Restoring error from RTC: 0x%02X", rtc_mem.last_error);
        sys_state.error.error_flags = (system_errors_t)rtc_mem.last_error;
    }
    else
    {
        // Wake from sleep
        ESP_LOGI(TAG_SYS, "🔵 Wake from sleep (cause: %d)", wakeup_cause);
        rtc_mem.wake_count++;
    }

    // ✅ FINAL: Only keep persistent error flags if any
    sys_state.error.error_flags &= (ERR_EEPROM | ERR_FAN_FAIL);
    return init_err;
}

/* ── handle_critical_error() ─────────────────────────────────────────────── */
void handle_critical_error(void)
{
    ESP_LOGE(TAG_ERROR, "Critical Error: 0x%02X", sys_state.error.error_flags);
    log_error_to_nvs(sys_state.error.error_flags);
    post_buzzer_event(false);
    blink_led(LED_ERROR, 200, 200, 2);

    char l0[LCD_LINE_SIZE], l1[LCD_LINE_SIZE];
    if (sys_state.error.error_flags & ERR_OVER_TEMP)
    {
        snprintf(l0, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, lcd_geometry_is_20x4() ? "Error: Over Temperature" : "Error: Over Temp");
        snprintf(l1, LCD_LINE_SIZE, "%.1fC Max:%.1fC  ",
                 sys_state.inverter.temperature, MAX_TEMPERATURE);
    }
    else if (sys_state.error.error_flags & ERR_OVERLOAD)
    {
        snprintf(l0, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, "Error: Overload");
        snprintf(l1, LCD_LINE_SIZE, "%.1fA Max:%.1fA  ",
                 sys_state.inverter.output_current, MAX_CURRENT);
    }
    else if (sys_state.error.error_flags & ERR_UNDER_VOLTAGE)
    {
        snprintf(l0, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, "Critical Error");
        snprintf(l1, LCD_LINE_SIZE, "Code: 0x%02X      ",
                 sys_state.error.error_flags);
    }
    else
    {
        snprintf(l0, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, "Unknown Error");
        snprintf(l1, LCD_LINE_SIZE, "Code: 0x%02X      ",
                 sys_state.error.error_flags);
    }
    lcd_show_fault(l0, l1);

    rtc_mem.last_error = sys_state.error.error_flags;
    save_settings();
    vTaskDelay(pdMS_TO_TICKS(5000));
}

/* ── display_battery_settings() ─────────────────────────────────────────── */
void display_battery_settings(void)
{
    char l[LCD_LINE_SIZE], v[LCD_LINE_SIZE];
    snprintf(l, LCD_LINE_SIZE, "%-*.*s", LCD_COLS, LCD_COLS, "Battery Settings");
    snprintf(v, LCD_LINE_SIZE, "Cutoff: %5.2fV  ",
             menu_edit.edit_step ? menu_edit.temp_value
                                 : sys_state.battery_profile.cutoff_voltage_v);
    lcd_show_menu(l, v);
}

/* ── show_battery_voltage() / show_temperature() ─────────────────────────── */
/* These are read-only display helpers.  In the refactored design they just   */
/* update the main-screen data; lcd_task draws it.                            */
void show_battery_voltage(void)
{
    /* Data already in sys_lcd.main via lcd_update_main_data() from adc_task  */
    lcd_show_main();
}

void show_temperature(void)
{
    lcd_show_main();
}

// =============== SYSTEM RESTART IMPLEMENTATION ===============
_Noreturn void system_restart(void)
{ // C11 standard syntax
    esp_restart();
    __builtin_unreachable(); // GCC/Clang intrinsic
}

/* ── perform_system_restart() ───────────────────────────────────────────── */
void perform_system_restart(bool factory_reset)
{
    lcd_watchdog_deinit();
    lcd_flash_info("System Restart  ", "Please wait...  ", 500);
    post_buzzer_event(false);
    if (!factory_reset)
    {
        save_settings();
        save_calibration();
    }
    vTaskSuspendAll();
    esp_err_t ret = i2c_driver_delete(I2C_NUM_0);
    if (ret != ESP_OK)
    {
        ESP_LOGE("I2C", "Delete failed");
        return;
    }
    gpio_reset_pin(GPIO_BUZZER);
    gpio_reset_pin(GPIO_STATUS_LED);
    if (!task_watchdog_feed())
    {
        ESP_LOGW("WDT", "Restart path could not feed the task watchdog");
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    log_error_to_nvs(90);
    system_restart();
}

/* ── show_system_info() ──────────────────────────────────────────────────── */
void show_system_info(void)
{
    char l[LCD_LINE_SIZE], v[LCD_LINE_SIZE];
    snprintf(l, LCD_LINE_SIZE, "Firmware:%-7s", FIRMWARE_VERSION);
    snprintf(v, LCD_LINE_SIZE, "%s %dV  ",
             sys_state.battery_profile.name_prefix,
             (int)sys_state.battery_profile.nominal_voltage);
    lcd_show_monitor_detail(l, v);
}

// Re-enable brownout detector (call after wakeup)
void enable_brownout()
{
    // Standard configuration (2.43V threshold)
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, RTC_CNTL_BROWN_OUT_ENA | RTC_CNTL_BROWN_OUT_PD_RF_ENA | (7 << RTC_CNTL_DBROWN_OUT_THRES_S));
}
// Disable brownout detector (call before deep sleep)
void disable_brownout()
{
    // For ESP32, ESP32-S2, ESP32-S3, ESP32-C3
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

// Alternative method (ESP-IDF 4.4+)
#ifdef CONFIG_ESP32_BROWNOUT_DET
    CLEAR_PERI_REG_MASK(RTC_CNTL_BROWN_OUT_REG, RTC_CNTL_BROWN_OUT_ENA);
#endif
}

bool init_watchdog(bool enable_task_wdt, bool panic_on_hang)
{
    return task_watchdog_init(enable_task_wdt, panic_on_hang);
}

void log_error_to_nvs(uint16_t error_code)
{
    nvs_handle_t nvs_handler;
    esp_err_t err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READWRITE, &nvs_handler); // Use default NVS

    if (err == ESP_OK)
    {
        uint32_t error_count = 0;
        err = nvs_get_u32(nvs_handler, "count", &error_count);
        if (err == ESP_ERR_NVS_NOT_FOUND)
        {
            err = ESP_OK;
            error_count = 0U;
        }

        char key[15];
        snprintf(key, sizeof(key), "err_%04lu", error_count % 1000);
        if (err == ESP_OK)
        {
            /* Entries written by older firmware are 8-bit. */
            (void)nvs_erase_key(nvs_handler, key);
            err = nvs_set_u16(nvs_handler, key, error_code);
        }

        if (err == ESP_OK)
            err = nvs_set_u32(nvs_handler, "count", error_count + 1U);
        if (err == ESP_OK)
        {
            err = storage_nvs_commit_close(nvs_handler);
        }
        else
        {
            storage_nvs_close(nvs_handler);
        }
        if (err != ESP_OK)
        {
            ESP_LOGE("NVS", "error log save failed: %s", esp_err_to_name(err));
        }
    }
    else
    {
        ESP_LOGE("NVS", "Failed to open error_log namespace: %s", esp_err_to_name(err));
    }
}

void log_error_state()
{
    if (sys_state.error.error_flags & ERR_OVER_TEMP)
        ESP_LOGE("ERROR", "Over temperature!");
    if (sys_state.error.error_flags & ERR_OVERLOAD)
        ESP_LOGE("ERROR", "Overload detected!");
    if (sys_state.error.error_flags & ERR_LOW_BAT)
        ESP_LOGE("ERROR", "Low battery!");
    if (sys_state.error.error_flags & ERR_HIGH_BAT)
        ESP_LOGE("ERROR", "High battery!");
    if (sys_state.error.error_flags & ERR_FAN_FAIL)
        ESP_LOGE("ERROR", "Fan failure!");
};

/* ── error_handler() ────────────────────────────────────────────────────── */
void error_handler(void)
{
    typedef struct
    {
        system_errors_t flag;
        const char *line1;
        const char *line2;
        int buzzer_freq;
        int buzzer_vol;
    } ErrorMsg;

    static const ErrorMsg errors[] = {
        {ERR_OVER_TEMP, "ERROR:Over Temp ", "System Shutdown!", 3000, 100},
        {ERR_SHORT_CIRCUIT, "ERROR:Short Circ", "System Shutdown!", 3000, 100},
        {ERR_OVERLOAD, "ERROR:Overload  ", "System Overload ", 2000, 80},
        {ERR_LOW_BAT, "ERROR:Low Bat   ", "Voltage too low ", 1500, 100},
        {ERR_HIGH_BAT, "ERROR:High Bat  ", "Voltage too high", 1500, 100},
        {ERR_FAN_FAIL, "ERROR:Fan Fail  ", "Fan not running ", 2000, 80},
        {ERR_OVER_UNDER_VOLTAGE, "ERROR:Volt Fault", "Over/Under Volt ", 2000, 80},
    };

    static TickType_t low_bat_start = 0;
    static bool low_bat_started = false;
    static TickType_t fan_fail_start = 0;
    static bool fan_fail_started = false;

    // Get the actual flags value to display
    const uint32_t flags = sys_state.error.error_flags;
    char code_str[16];
    snprintf(code_str, 16, "Code: 0x%04X  ", (unsigned)flags);

    bool error_found = false;
    for (size_t i = 0; i < sizeof(errors) / sizeof(errors[0]); i++)
    {
        if (sys_state.error.error_flags == errors[i].flag)
        {
            lcd_show_fault(errors[i].line1, errors[i].line2);
            post_buzzer_event(false);
            error_found = true;

            if (errors[i].flag == ERR_LOW_BAT)
            {
                if (!low_bat_started)
                {
                    low_bat_start = xTaskGetTickCount();
                    low_bat_started = true;
                }
                else if ((xTaskGetTickCount() - low_bat_start) >=
                         pdMS_TO_TICKS(60000))
                {
                    shutdown_inverter();
                    sys_state.display.current_menu = MAIN_MENU;
                    low_bat_started = false;
                }
            }
            if (errors[i].flag == ERR_FAN_FAIL)
            {
                if (!fan_fail_started)
                {
                    fan_fail_start = xTaskGetTickCount();
                    fan_fail_started = true;
                }
                else if ((xTaskGetTickCount() - fan_fail_start) >=
                         pdMS_TO_TICKS(120000))
                {
                    shutdown_inverter();
                    sys_state.display.current_menu = MAIN_MENU;
                    fan_fail_started = false;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }

    if (!error_found)
    {
        // Instead of generic "Unknown", show the actual hex code
        lcd_show_fault("Error Detected  ", code_str);
        post_buzzer_event(false);
    }
    // Log the error state for debugging
    log_all_error_flags(sys_state.error.error_flags);
    lcd_show_confirm("Reset system?   ", "                ");

    uint32_t elapsed = 0;
    while (elapsed < RESET_TIMEOUT_MS)
    {
        if (gpio_get_level(BTN_ENTER) == 0)
        {
            lcd_show_fault("System Reset    ", "Please wait...  ");
            vTaskDelay(pdMS_TO_TICKS(5000));
            perform_system_restart(false);
            update_activity();
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
        elapsed += 100;
    }
}

// Value editing functions

static void begin_setting_edit(value_edit_param_t param, float current_value)
{
    value_edit_context_t *ctx = &value_edit[param];
    ctx->current_value = current_value;

    /* For SELECT and LIST types, selection_index / list_index must match the
     * current value at the moment the edit opens.  value_edit[] is a static
     * global — its index fields retain whatever the previous edit session left
     * there.  Without this initialisation, UP/DOWN starts from the stale index
     * (often 0) instead of from the current battery type, voltage system, etc.,
     * making option changes appear to not work or jump to the wrong value. */
    if (ctx->edit_type == VALUE_EDIT_SELECT)
    {
        ctx->selection_index = (int)current_value;
        /* Clamp within range in case current_value comes from a partially
         * migrated NVS entry or a default that exceeds the option count. */
        if (ctx->max_selection > 0 &&
            ctx->selection_index >= (int)ctx->max_selection)
        {
            ctx->selection_index = 0;
        }
    }
    else if (ctx->edit_type == VALUE_EDIT_LIST)
    {
        ctx->list_index = (int)current_value;
        if (ctx->list_size > 0 &&
            ctx->list_index >= (int)ctx->list_size)
        {
            ctx->list_index = 0;
        }
    }

    sys_state.current_value_type = ctx;
    sys_state.edit_backup_value = current_value;
    /* A newly opened editor is not awaiting confirmation yet.  Critical
     * settings set this flag after UP/DOWN changes the candidate value; this
     * keeps the edit flow as ENTER -> adjust -> ENTER and prevents an initial
     * ENTER-without-change from being mistaken for a confirmed transaction. */
    sys_state.pending_confirmation = false;
    sys_state.value_changed = false;
    sys_state.repeat_count = 0;
    sys_state.fast_increment_active = false;

    /* Capture only the canonical setting being edited. A failed edit must
     * never roll back unrelated settings. */
    s_edit_setting_index = settings_index_for_editor(ctx);
    s_edit_snapshot_valid = (s_edit_setting_index < NVS_SETTINGS_COUNT);
    if (s_edit_snapshot_valid)
    {
        s_edit_snapshot[s_edit_setting_index].value =
            settings_encoded_value(&g_settings[s_edit_setting_index]);
    }
    settings_runtime_snapshot_capture();

    sys_state.value_edit_mode = true;
    lcd_show_value_edit_screen();
}

void edit_voltage_threshold(void)
{
    begin_setting_edit(VALUE_TYPE_VOLTAGE, sys_state.settings.voltage_threshold);
}

void edit_current_limit(void)
{
    begin_setting_edit(VALUE_TYPE_CURRENT, sys_state.settings.current_limit);
}

void edit_frequency_range(void)
{
    begin_setting_edit(VALUE_TYPE_FREQUENCY, sys_state.settings.frequency_range);
}

void edit_temperature_alarm(void)
{
    begin_setting_edit(VALUE_TYPE_TEMPERATURE, sys_state.settings.temperature_alarm);
}

void edit_system_timeout(void)
{
    begin_setting_edit(VALUE_TYPE_TIMEOUT, (float)sys_state.system_timeout);
}

void edit_auto_shutdown(void)
{
    begin_setting_edit(VALUE_TYPE_AUTO_SHUTDOWN,
                       sys_state.display.auto_shutdown_enabled ? 1.0f : 0.0f);
}

void edit_scroll_enable(void)
{
    begin_setting_edit(VALUE_TYPE_SCROLL_ENABLE,
                       sys_state.display.scroll_enabled ? 1.0f : 0.0f);
}

void edit_sound_enable(void)
{
    begin_setting_edit(VALUE_TYPE_SOUND_ENABLE,
                       sys_state.sound_enabled ? 1.0f : 0.0f);
}

void edit_sound_volume(void)
{
    begin_setting_edit(VALUE_TYPE_SOUND_VOLUME,
                       (float)sys_state.buzzer_volume);
}

void edit_wifi_auto_rec(void)
{
    begin_setting_edit(VALUE_TYPE_WIFI_AUTO_REC,
                       sys_state.wifi.auto_reconnect ? 1.0f : 0.0f);
}

void edit_wifi_auto_on(void)
{
    begin_setting_edit(VALUE_TYPE_WIFI_AUTO_ON,
                       sys_state.wifi.auto_enable ? 1.0f : 0.0f);
}

void edit_quiet_hours_enable(void)
{
    begin_setting_edit(VALUE_TYPE_QUIET_HOURS_ENABLE,
                       sys_state.quiet_hours_enabled ? 1.0f : 0.0f);
}

void edit_quiet_hours_start(void)
{
    begin_setting_edit(VALUE_TYPE_QUIET_HOURS_START,
                       (float)sys_state.quiet_hours_start);
}

void edit_quiet_hours_end(void)
{
    begin_setting_edit(VALUE_TYPE_QUIET_HOURS_END,
                       (float)sys_state.quiet_hours_end);
}

void edit_utc_offset(void)
{
    begin_setting_edit(VALUE_TYPE_UTC_OFFSET,
                       (float)sys_state.utc_offset_hours);
}

void edit_set_time_hour(void)
{
    begin_setting_edit(VALUE_TYPE_SET_TIME_HOUR,
                       (float)sys_state.manual_time_hour);
}

void edit_set_time_minute(void)
{
    begin_setting_edit(VALUE_TYPE_SET_TIME_MINUTE,
                       (float)sys_state.manual_time_minute);
}

void edit_scroll_speed(void)
{
    begin_setting_edit(VALUE_TYPE_SCROLL_SPEED,
                       (float)sys_state.display.scroll_speed);
}

void edit_battery_type(void)
{
    begin_setting_edit(VALUE_TYPE_BATTERY_TYPE,
                       (float)sys_state.battery_profile.profile_id);
    value_edit_context_t *ctx = sys_state.current_value_type;
    ctx->selection_index = sys_state.battery_profile.profile_id;
    sys_state.edit_backup_value = (float)ctx->selection_index;
    lcd_show_value_edit_screen();
}

void edit_battery_capacity(void)
{
    const float capacity =
        sys_state.battery_profile.capacity_ah >= (float)BATTERY_CAPACITY_MIN_AH &&
                sys_state.battery_profile.capacity_ah <= (float)BATTERY_CAPACITY_MAX_AH
            ? sys_state.battery_profile.capacity_ah
            : (float)BATTERY_CAPACITY_DEFAULT_AH;
    begin_setting_edit(VALUE_TYPE_BATTERY_CAPACITY, capacity);
    lcd_show_value_edit_screen();
}

/* edit_battery_cutoff_voltage() — system- and chemistry-aware cutoff editor.
 *
 * The valid cutoff range depends on the CURRENT voltage system (12/24/48 V)
 * and battery chemistry.  battery_generate_profile() has already scaled all
 * voltages in sys_state.battery_profile by the appropriate multiplier, so we
 * derive min/max directly from the active profile rather than hard-coding any
 * voltage-system-specific constants here.
 *
 * Mapping (derived from the active profile, not invented here):
 *   min  = cutoff_voltage_min_v  (absolute floor for this chemistry × system)
 *   max  = recharge_voltage_v - CUTOFF_RECHARGE_MARGIN_V
 *                               (must stay below recharge to avoid oscillation)
 *   default/current = cutoff_voltage_v (the chemistry × system default, or
 *                               whatever the user last saved)
 *
 * This function is the single authoritative place where the edit context
 * bounds are set; validate_and_clamp_settings() uses the same profile fields
 * for NVS restore, apply_battery_cutoff() / battery_monitor_set_cutoff() use
 * them for runtime enforcement, and sync_battery_protection_thresholds() uses
 * cutoff_voltage_v as the protection fault_low threshold.  All four sites
 * read from sys_state.battery_profile, which is always regenerated whenever
 * the voltage system or battery type changes.
 */
void edit_battery_cutoff_voltage(void)
{
    const battery_profile_t *p = &sys_state.battery_profile;

    /* Derive system- and chemistry-aware bounds from the already-scaled
     * active profile.  The 0.3 V margin matches validate_and_clamp_settings()
     * so the same invariant is enforced at edit time and at boot. */
    const float margin = 0.3f;
    float lo = p->cutoff_voltage_min_v;
    float hi = p->recharge_voltage_v - margin;

    /* Guard against a degenerate profile (e.g. generated from NVS before
     * battery_system_init() ran).  Fall back to a safe 12 V default range
     * rather than presenting a reversed or zero-width slider. */
    if (hi <= lo || lo <= 0.0f)
    {
        ESP_LOGW("EDIT_CUTOFF",
                 "Active profile bounds degenerate (lo=%.2f hi=%.2f); "
                 "using 12 V Lead-Acid safe defaults",
                 lo, hi);
        lo = 10.0f;
        hi = 12.5f;
    }

    /* Stamp the system-aware bounds into the edit context before begin_setting_edit()
     * copies the context pointer into sys_state.current_value_type. */
    value_edit_context_t *ctx = &value_edit[VALUE_TYPE_BATTERY_VOLTAGE];
    ctx->min_value = lo;
    ctx->max_value = hi;

    /* Use the profile's current cutoff as the starting edit value, clamped to
     * the valid range so a previously-saved but now-out-of-range value cannot
     * be presented as a valid starting point. */
    float current = p->cutoff_voltage_v;
    if (current < lo)
        current = lo;
    if (current > hi)
        current = hi;

    begin_setting_edit(VALUE_TYPE_BATTERY_VOLTAGE, current);
    lcd_show_value_edit_screen();

    ESP_LOGI("EDIT_CUTOFF",
             "Battery cutoff edit: system=%dV chem=%d lo=%.2fV hi=%.2fV current=%.2fV",
             (int)p->nominal_voltage, (int)p->chemistry, lo, hi, current);
}

void edit_battery_voltage_system(void)
{
    int index = voltage_system_to_index(
        (voltage_system_t)sys_state.battery_profile.nominal_voltage);
    begin_setting_edit(VALUE_TYPE_BATTERY_VOLTAGE_SYSTEM, (float)index);
    sys_state.current_value_type->selection_index = index;
    sys_state.edit_backup_value = (float)index;
    lcd_show_value_edit_screen();
}

void security_pin(void)
{
}

esp_err_t nvs_get_float(const char *key, float *out_value)
{
    nvs_handle_t handle;
    esp_err_t err;
    uint32_t temp_value;

    // Open NVS
    err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READONLY, &handle);
    if (err != ESP_OK)
        return err;

    // Read as uint32_t
    err = nvs_get_u32(handle, key, &temp_value);
    if (err == ESP_OK)
    {
        // Convert uint32_t to float
        memcpy(out_value, &temp_value, sizeof(float));
    }

    storage_nvs_close(handle);
    return err;
}

esp_err_t nvs_set_float(const char *key, float value)
{
    nvs_handle_t handle;
    esp_err_t err;
    uint32_t temp_value;

    // Open NVS
    err = storage_nvs_open(NVS_NS_SYSTEM, NVS_READWRITE, &handle);
    if (err != ESP_OK)
        return err;

    // Convert float to uint32_t
    memcpy(&temp_value, &value, sizeof(float));

    // Write as uint32_t
    err = nvs_set_u32(handle, key, temp_value);
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }

    storage_nvs_close(handle);
    return err;
}
