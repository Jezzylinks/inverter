#include "predictive/predictive_runtime.h"

#include <math.h>
#include <string.h>

#include "adc/adc_manager.h"
#include "app/app_runtime.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "predictive/predictive_monitor.h"
#include "post/fan_controller.h"
#include "post/fan_tach.h"
#include "post/post_fan.h"
#include "server/websocket/websocket_server.h"
#include "system/task_watchdog.h"
#include "telemetry/telemetry_health.h"

#define PREDICTIVE_TASK_STACK_BYTES 3072U
#define PREDICTIVE_TASK_PRIORITY 3U
#define PREDICTIVE_SAMPLE_PERIOD_MS 1000U
#define PREDICTIVE_MAX_ADC_AGE_MS 2500U
#define PREDICTIVE_PUBLISH_INTERVAL_MS 5000U

static const char *TAG = "PREDICTIVE";
static TaskHandle_t s_task_handle;
static predictive_monitor_t s_monitor;

static void predictive_task(void *arg)
{
    (void)arg;
    predictive_monitor_init(&s_monitor);
    predictive_monitor_set_config(NULL);

    if (!task_watchdog_register_health_only("predictive_monitor")) {
        ESP_LOGE(TAG, "Unable to register predictive task health; stopping");
        vTaskDelete(NULL);
        return;
    }

    uint32_t last_publish_ms = 0U;
    uint32_t last_flags = UINT32_MAX;
    predictive_level_t last_level = (predictive_level_t)UINT32_MAX;

    for (;;) {
        system_state_t state = {0};
        adc_manager_snapshot_t adc = {0};
        predictive_sample_t sample = {0};
        predictive_result_t result = {0};
        const uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
        sample.timestamp_ms = now_ms;
        sample.load_percent = -1.0f;
        sample.fan_pwm_percent = -1.0f;
        sample.fan_rpm = -1.0f;
        sample.fan_expected_rpm = -1.0f;
        sample.temperature_c = NAN;
        sample.temperature_warning_c = NAN;

        bool state_copied = false;
        if (sys_state_mutex != NULL &&
            xSemaphoreTake(sys_state_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            memcpy(&state, &sys_state, sizeof(state));
            xSemaphoreGive(sys_state_mutex);
            state_copied = true;
        }

        const bool adc_snapshot_ok =
            adc_manager_get_snapshot(&adc) == ESP_OK &&
            adc.fresh &&
            adc.channel[ADC_MANAGER_CHANNEL_BATTERY_VOLTAGE].fresh;
        const bool telemetry_ok =
            telemetry_health_channel_valid(
                TELEMETRY_CHANNEL_BATTERY_VOLTAGE,
                (uint32_t)now_ms, PREDICTIVE_MAX_ADC_AGE_MS);

        if (state_copied && adc_snapshot_ok && telemetry_ok &&
            state.adc_data_valid &&
            isfinite(adc.battery_voltage) && adc.battery_voltage > 0.0f) {
            sample.adc_valid = true;
            sample.battery_voltage_v = adc.battery_voltage;
            sample.battery_cutoff_v = state.battery_profile.cutoff_voltage_v;
            if (!isfinite(sample.battery_cutoff_v) ||
                sample.battery_cutoff_v <= 0.0f) {
                sample.battery_cutoff_v = state.battery_cutoff;
            }
        } else {
            sample.adc_valid = false;
            sample.battery_voltage_v = NAN;
            sample.battery_cutoff_v = NAN;
        }

        /* Fan telemetry is read-only. The POST RPM is the measured full-duty
         * reference for this physical fan; do not extrapolate a curve at lower
         * PWM values. A stopped fan or missing tach pulses is reported as 0 RPM
         * only while the controller explicitly says the fan is commanded ON. */
        if (fan_controller_is_running()) {
            const uint8_t fan_pwm = fan_controller_get_speed();
            if (fan_pwm >= 95U && post_fan_get_rpm() > 0U) {
                sample.fan_pwm_percent = (float)fan_pwm;
                sample.fan_rpm = (float)fan_tach_get_rpm();
                sample.fan_expected_rpm = (float)post_fan_get_rpm();
            }
        }

        if (predictive_monitor_update(&s_monitor, &sample, &result)) {
            const uint32_t now_ms32 = (uint32_t)now_ms;
            const bool changed = result.flags != last_flags ||
                                 result.level != last_level;
            if (changed ||
                (uint32_t)(now_ms32 - last_publish_ms) >=
                    PREDICTIVE_PUBLISH_INTERVAL_MS) {
                websocket_broadcast_predictive_status(&result);
                last_flags = result.flags;
                last_level = result.level;
                last_publish_ms = now_ms32;
                if (result.flags != 0U) {
                    ESP_LOGW(TAG,
                             "Advisory level=%u flags=0x%08lx battery_rate=%.3f V/min eta_valid=%d eta_s=%lu",
                             (unsigned)result.level,
                             (unsigned long)result.flags,
                             (double)result.battery_voltage_rate_v_per_min,
                             result.battery_eta_valid,
                             (unsigned long)result.battery_eta_seconds);
                } else if (changed) {
                    ESP_LOGI(TAG, "Predictive advisory cleared");
                }
            }
        }

        (void)task_watchdog_health_feed();
        vTaskDelay(pdMS_TO_TICKS(PREDICTIVE_SAMPLE_PERIOD_MS));
    }
}

esp_err_t predictive_runtime_start(void)
{
    if (s_task_handle != NULL) {
        return ESP_OK;
    }

    const BaseType_t created = xTaskCreate(
        predictive_task, "predictive", PREDICTIVE_TASK_STACK_BYTES,
        NULL, PREDICTIVE_TASK_PRIORITY, &s_task_handle);
    if (created != pdPASS) {
        s_task_handle = NULL;
        ESP_LOGE(TAG, "Failed to create predictive monitoring task");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG,
             "Advisory monitoring started (battery trend enabled; fan predictor enabled at calibrated full-duty reference when fan is commanded on; load/temp predictors await sensors)");
    return ESP_OK;
}
