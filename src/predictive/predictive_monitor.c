#include "predictive/predictive_monitor.h"

#include <math.h>
#include <string.h>

static predictive_config_t s_config = {
    .battery_advisory_margin_v = 0.60f,
    .load_notice_percent = 80.0f,
    .load_warning_percent = 90.0f,
    .fan_minimum_ratio = 0.75f,
    .temperature_advisory_margin_c = 5.0f,
    .maximum_sample_gap_seconds = 30.0f
};

static float clampf_local(float value, float lo, float hi)
{
    return value < lo ? lo : (value > hi ? hi : value);
}

void predictive_monitor_init(predictive_monitor_t *monitor)
{
    if (monitor != NULL) {
        memset(monitor, 0, sizeof(*monitor));
    }
}

void predictive_monitor_set_config(const predictive_config_t *config)
{
    if (config == NULL) return;
    s_config = *config;
    if (!isfinite(s_config.battery_advisory_margin_v) ||
        s_config.battery_advisory_margin_v < 0.1f)
        s_config.battery_advisory_margin_v = 0.60f;
    if (!isfinite(s_config.load_notice_percent) ||
        s_config.load_notice_percent < 1.0f ||
        s_config.load_notice_percent > 100.0f)
        s_config.load_notice_percent = 80.0f;
    if (!isfinite(s_config.load_warning_percent) ||
        s_config.load_warning_percent <= s_config.load_notice_percent ||
        s_config.load_warning_percent > 100.0f)
        s_config.load_warning_percent = 90.0f;
    if (!isfinite(s_config.fan_minimum_ratio) ||
        s_config.fan_minimum_ratio < 0.1f ||
        s_config.fan_minimum_ratio > 1.0f)
        s_config.fan_minimum_ratio = 0.75f;
    if (!isfinite(s_config.temperature_advisory_margin_c) ||
        s_config.temperature_advisory_margin_c < 0.0f)
        s_config.temperature_advisory_margin_c = 5.0f;
    if (!isfinite(s_config.maximum_sample_gap_seconds) ||
        s_config.maximum_sample_gap_seconds < 1.0f)
        s_config.maximum_sample_gap_seconds = 30.0f;
}

static void update_persistence(uint8_t *counter, bool condition)
{
    if (condition) {
        if (*counter < 3U) ++(*counter);
    } else {
        *counter = 0U;
    }
}

static bool valid_positive(float value)
{
    return isfinite(value) && value > 0.0f;
}

bool predictive_monitor_update(predictive_monitor_t *monitor,
                               const predictive_sample_t *sample,
                               predictive_result_t *result)
{
    if (monitor == NULL || sample == NULL || sample->timestamp_ms == 0U)
        return false;

    if (monitor->count > 0U) {
        const uint8_t newest_index =
            (uint8_t)((monitor->next + PREDICTIVE_WINDOW_SIZE - 1U) %
                      PREDICTIVE_WINDOW_SIZE);
        const uint64_t previous_ms = monitor->samples[newest_index].timestamp_ms;
        if (sample->timestamp_ms <= previous_ms) return false;
        const float gap_s = (float)(sample->timestamp_ms - previous_ms) / 1000.0f;
        if (gap_s > s_config.maximum_sample_gap_seconds) {
            /* A long gap invalidates trend continuity, not safety telemetry. */
            monitor->count = 0U;
            monitor->next = 0U;
            monitor->battery_persistence = 0U;
            monitor->fan_persistence = 0U;
            monitor->load_persistence = 0U;
            monitor->temperature_persistence = 0U;
        }
    }

    monitor->samples[monitor->next] = *sample;
    monitor->next = (uint8_t)((monitor->next + 1U) % PREDICTIVE_WINDOW_SIZE);
    if (monitor->count < PREDICTIVE_WINDOW_SIZE) ++monitor->count;

    predictive_result_t out = {0};
    out.level = PREDICTIVE_LEVEL_NORMAL;
    out.valid_samples = monitor->count;
    out.load_percent = sample->load_percent;
    out.fan_performance_ratio = -1.0f; /* unavailable until a valid fan reference exists */

    if (!sample->adc_valid || !valid_positive(sample->battery_voltage_v)) {
        out.flags |= PREDICTIVE_FLAG_ADC_INVALID;
    }

    if (monitor->count >= 3U) {
        const uint8_t oldest_index =
            (uint8_t)((monitor->next + PREDICTIVE_WINDOW_SIZE - monitor->count) %
                      PREDICTIVE_WINDOW_SIZE);
        const predictive_sample_t *oldest = &monitor->samples[oldest_index];
        const float elapsed_min =
            (float)(sample->timestamp_ms - oldest->timestamp_ms) / 60000.0f;

        if (elapsed_min > 0.0f && sample->adc_valid && oldest->adc_valid &&
            valid_positive(sample->battery_voltage_v) &&
            valid_positive(oldest->battery_voltage_v)) {
            out.battery_voltage_rate_v_per_min =
                (sample->battery_voltage_v - oldest->battery_voltage_v) / elapsed_min;
            const float advisory_v = sample->battery_cutoff_v +
                                     s_config.battery_advisory_margin_v;
            const bool falling = out.battery_voltage_rate_v_per_min < -0.05f &&
                                 sample->battery_voltage_v > sample->battery_cutoff_v &&
                                 sample->battery_voltage_v <= advisory_v;
            update_persistence(&monitor->battery_persistence, falling);
            if (monitor->battery_persistence >= 2U) {
                out.flags |= PREDICTIVE_FLAG_BATTERY_TREND;
                out.level = PREDICTIVE_LEVEL_WARNING;
                const float seconds =
                    (sample->battery_voltage_v - sample->battery_cutoff_v) /
                    (-out.battery_voltage_rate_v_per_min) * 60.0f;
                if (isfinite(seconds) && seconds >= 0.0f && seconds <= 3600.0f) {
                    out.battery_eta_valid = true;
                    out.battery_eta_seconds = (uint32_t)seconds;
                }
            }
        } else {
            monitor->battery_persistence = 0U;
        }

        if (sample->adc_valid && oldest->adc_valid &&
            isfinite(sample->temperature_c) && isfinite(oldest->temperature_c) &&
            elapsed_min > 0.0f) {
            out.temperature_rate_c_per_min =
                (sample->temperature_c - oldest->temperature_c) / elapsed_min;
            const bool rising = out.temperature_rate_c_per_min > 0.5f &&
                sample->temperature_c < sample->temperature_warning_c &&
                sample->temperature_c >=
                    sample->temperature_warning_c -
                    s_config.temperature_advisory_margin_c;
            update_persistence(&monitor->temperature_persistence, rising);
            if (monitor->temperature_persistence >= 2U) {
                out.flags |= PREDICTIVE_FLAG_TEMP_RISING;
                if (out.level < PREDICTIVE_LEVEL_WARNING)
                    out.level = PREDICTIVE_LEVEL_WARNING;
            }
        } else {
            monitor->temperature_persistence = 0U;
        }
    }

    if (isfinite(sample->fan_pwm_percent) && sample->fan_pwm_percent >= 50.0f &&
        valid_positive(sample->fan_expected_rpm) &&
        isfinite(sample->fan_rpm) && sample->fan_rpm >= 0.0f) {
        out.fan_performance_ratio =
            clampf_local(sample->fan_rpm / sample->fan_expected_rpm, 0.0f, 2.0f);
        const bool degraded = out.fan_performance_ratio < s_config.fan_minimum_ratio;
        update_persistence(&monitor->fan_persistence, degraded);
        if (monitor->fan_persistence >= 3U) {
            out.flags |= PREDICTIVE_FLAG_FAN_DEGRADING;
            if (out.level < PREDICTIVE_LEVEL_WARNING)
                out.level = PREDICTIVE_LEVEL_WARNING;
        }
    } else {
        monitor->fan_persistence = 0U;
    }

    if (isfinite(sample->load_percent) && sample->load_percent >= 0.0f) {
        const bool high = sample->load_percent >= s_config.load_notice_percent;
        update_persistence(&monitor->load_persistence, high);
        if (monitor->load_persistence >= 2U) {
            out.flags |= PREDICTIVE_FLAG_LOAD_HIGH;
            if (sample->load_percent >= s_config.load_warning_percent) {
                if (out.level < PREDICTIVE_LEVEL_WARNING)
                    out.level = PREDICTIVE_LEVEL_WARNING;
            } else if (out.level < PREDICTIVE_LEVEL_NOTICE) {
                out.level = PREDICTIVE_LEVEL_NOTICE;
            }
        }
    } else {
        monitor->load_persistence = 0U;
    }

    monitor->result = out;
    if (result != NULL) *result = out;
    return true;
}

bool predictive_monitor_get_result(const predictive_monitor_t *monitor,
                                   predictive_result_t *result)
{
    if (monitor == NULL || result == NULL || monitor->count == 0U)
        return false;
    *result = monitor->result;
    return true;
}
