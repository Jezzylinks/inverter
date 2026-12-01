#ifndef PREDICTIVE_MONITOR_H
#define PREDICTIVE_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PREDICTIVE_WINDOW_SIZE 8U

typedef enum {
    PREDICTIVE_LEVEL_NORMAL = 0,
    PREDICTIVE_LEVEL_NOTICE,
    PREDICTIVE_LEVEL_WARNING,
    PREDICTIVE_LEVEL_CRITICAL
} predictive_level_t;

typedef enum {
    PREDICTIVE_FLAG_NONE          = 0U,
    PREDICTIVE_FLAG_BATTERY_TREND = 1U << 0,
    PREDICTIVE_FLAG_FAN_DEGRADING = 1U << 1,
    PREDICTIVE_FLAG_LOAD_HIGH     = 1U << 2,
    PREDICTIVE_FLAG_TEMP_RISING   = 1U << 3,
    PREDICTIVE_FLAG_ADC_INVALID   = 1U << 4,
    PREDICTIVE_FLAG_ADC_ANOMALY   = 1U << 5
} predictive_flag_t;

/* Only feed values from existing, validated telemetry. Do not call from an
 * ADC ISR. A false adc_valid marks the sample unusable for analog predictions. */
typedef struct {
    uint64_t timestamp_ms;
    bool adc_valid;
    float battery_voltage_v;
    float battery_cutoff_v;       /* Existing configured cutoff; read-only. */
    float temperature_c;
    float temperature_warning_c;  /* Existing warning threshold; read-only. */
    float load_percent;           /* Use -1 when unavailable. */
    float fan_pwm_percent;        /* Use -1 when unavailable. */
    float fan_rpm;                /* Use -1 when unavailable. */
    float fan_expected_rpm;       /* Calibrated reference at current PWM; -1 if unknown. */
} predictive_sample_t;

typedef struct {
    predictive_level_t level;
    uint32_t flags;
    bool battery_eta_valid;
    uint32_t battery_eta_seconds;
    float battery_voltage_rate_v_per_min;
    float fan_performance_ratio;
    float temperature_rate_c_per_min;
    float load_percent;
    uint8_t valid_samples;
} predictive_result_t;

typedef struct {
    predictive_sample_t samples[PREDICTIVE_WINDOW_SIZE];
    uint8_t next;
    uint8_t count;
    uint8_t battery_persistence;
    uint8_t fan_persistence;
    uint8_t load_persistence;
    uint8_t temperature_persistence;
    predictive_result_t result;
} predictive_monitor_t;

typedef struct {
    float battery_advisory_margin_v; /* Advisory only; never changes cutoff. */
    float load_notice_percent;
    float load_warning_percent;
    float fan_minimum_ratio;
    float temperature_advisory_margin_c;
    float maximum_sample_gap_seconds;
} predictive_config_t;

void predictive_monitor_init(predictive_monitor_t *monitor);
void predictive_monitor_set_config(const predictive_config_t *config);
bool predictive_monitor_update(predictive_monitor_t *monitor,
                               const predictive_sample_t *sample,
                               predictive_result_t *result);
bool predictive_monitor_get_result(const predictive_monitor_t *monitor,
                                   predictive_result_t *result);

#ifdef __cplusplus
}
#endif
#endif
