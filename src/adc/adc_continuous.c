#include "adc/adc_driver.h"

#include <stdlib.h>

#include "adc/adc_config.h"
#include "adc/adc_continuous.h"
#include "esp_adc/adc_continuous.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"

#if ADC_MANAGER_MODE == ADC_MANAGER_MODE_CONTINUOUS

#define ADC_CONTINUOUS_ATTEN ADC_ATTEN_DB_12
#define ADC_CONTINUOUS_SAMPLES 10U
/* ESP32 requires 20 kHz..2 MHz for the digital controller. The rate is the
 * aggregate conversion rate across the four-channel pattern. */
#define ADC_CONTINUOUS_SAMPLE_FREQ_HZ 20000U
/* ESP-IDF's ESP32 continuous example uses a 256-byte frame. This is a
 * multiple of the 4-byte DMA conversion unit and gives the application a
 * complete, stable batch to inspect instead of very small frame fragments. */
#define ADC_CONTINUOUS_FRAME_SIZE 256U
#define ADC_CONTINUOUS_FRAME_COUNT 8U
#define ADC_CONTINUOUS_TAG "ADC_CONTINUOUS"
#define ADC_CONTINUOUS_STARTUP_GRACE_MS 500U

_Static_assert((ADC_CONTINUOUS_FRAME_SIZE % SOC_ADC_DIGI_DATA_BYTES_PER_CONV) == 0U,
               "ADC DMA frame must contain whole conversion units");

typedef struct
{
    /* ISR user_data: explicitly allocated in internal DRAM. */
    volatile uint32_t frames_produced;
    volatile uint32_t pool_overflows;
    volatile uint32_t last_frame_size;
} adc_continuous_isr_state_t;

typedef struct
{
    adc_continuous_handle_t handle;
    size_t channel_count;
    adc_continuous_isr_state_t *isr_state;
    int64_t started_at_us;
    int64_t last_error_log_us;
    bool using_oneshot_fallback;
    adc_oneshot_unit_handle_t oneshot_handle;
    adc_driver_channel_t *channel_states;
    float cached_voltage[SOC_ADC_MAX_CHANNEL_NUM];
    bool cached_valid[SOC_ADC_MAX_CHANNEL_NUM];
} adc_continuous_context_t;

void adc_continuous_driver_deinit(void *driver_context,
                                  adc_driver_channel_t *channel_states,
                                  size_t channel_count);

static bool IRAM_ATTR continuous_on_conv_done(
    adc_continuous_handle_t handle,
    const adc_continuous_evt_data_t *event,
    void *user_data)
{
    (void)handle;
    adc_continuous_isr_state_t *state = user_data;
    if (state != NULL && event != NULL) {
        state->last_frame_size = event->size;
        state->frames_produced++;
    }
    return false;
}

static bool IRAM_ATTR continuous_on_pool_overflow(
    adc_continuous_handle_t handle,
    const adc_continuous_evt_data_t *event,
    void *user_data)
{
    (void)handle;
    (void)event;
    adc_continuous_isr_state_t *state = user_data;
    if (state != NULL) {
        state->pool_overflows++;
    }
    return false;
}

esp_err_t adc_continuous_driver_init(const adc_channel_t *channels,
                                     size_t channel_count,
                                     adc_driver_channel_t *channel_states,
                                     void **driver_context)
{
    if (channels == NULL || channel_states == NULL || driver_context == NULL ||
        channel_count == 0U || channel_count > SOC_ADC_MAX_CHANNEL_NUM) {
        return ESP_ERR_INVALID_ARG;
    }

    *driver_context = NULL;
    adc_continuous_context_t *context = calloc(1U, sizeof(*context));
    adc_digi_pattern_config_t *pattern = calloc(
        channel_count, sizeof(*pattern));
    if (context == NULL || pattern == NULL) {
        free(context);
        free(pattern);
        return ESP_ERR_NO_MEM;
    }

    context->isr_state = heap_caps_calloc(
        1U, sizeof(*context->isr_state), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (context->isr_state == NULL) {
        free(pattern);
        free(context);
        return ESP_ERR_NO_MEM;
    }

    const adc_continuous_handle_cfg_t handle_config = {
        .max_store_buf_size = ADC_CONTINUOUS_FRAME_SIZE * ADC_CONTINUOUS_FRAME_COUNT,
        .conv_frame_size = ADC_CONTINUOUS_FRAME_SIZE,
        .flags.flush_pool = 1U,
    };
    esp_err_t result = adc_continuous_new_handle(&handle_config,
                                                  &context->handle);
    if (result != ESP_OK) {
        ESP_LOGE(ADC_CONTINUOUS_TAG, "Continuous handle creation failed: %s",
                 esp_err_to_name(result));
        free(pattern);
        heap_caps_free(context->isr_state);
        free(context);
        return result;
    }

    for (size_t i = 0U; i < channel_count; ++i) {
        channel_states[i].channel = channels[i];
        channel_states[i].channel_state.cali_handle = NULL;
        channel_states[i].channel_state.is_calibrated = false;
        pattern[i] = (adc_digi_pattern_config_t){
            .atten = ADC_CONTINUOUS_ATTEN,
            .channel = channels[i] & 0x7U,
            .unit = ADC_UNIT_1,
            .bit_width = ADC_BITWIDTH_12,
        };
        int gpio_num = -1;
        const esp_err_t gpio_result = adc_continuous_channel_to_io(
            ADC_UNIT_1, channels[i], &gpio_num);
        if (gpio_result == ESP_OK) {
            ESP_LOGI(ADC_CONTINUOUS_TAG,
                     "Pattern[%u]: ADC1 channel %u -> GPIO%d",
                     (unsigned)i, (unsigned)(channels[i] & 0x7U), gpio_num);
        } else {
            ESP_LOGW(ADC_CONTINUOUS_TAG,
                     "Pattern[%u]: ADC1 channel %u has no GPIO mapping: %s",
                     (unsigned)i, (unsigned)(channels[i] & 0x7U),
                     esp_err_to_name(gpio_result));
        }
        channel_states[i].channel_state.is_calibrated = adc_calibration_init(
            ADC_UNIT_1, channels[i], ADC_CONTINUOUS_ATTEN,
            &channel_states[i].channel_state.cali_handle);
        if (!channel_states[i].channel_state.is_calibrated) {
            ESP_LOGW(ADC_CONTINUOUS_TAG,
                     "Channel %d calibration unavailable; raw conversion is retained",
                     channels[i]);
        }
    }

    const adc_continuous_config_t config = {
        .pattern_num = channel_count,
        .adc_pattern = pattern,
        .sample_freq_hz = ADC_CONTINUOUS_SAMPLE_FREQ_HZ,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE1,
    };
    result = adc_continuous_config(context->handle, &config);
    free(pattern);
    if (result != ESP_OK) {
        ESP_LOGE(ADC_CONTINUOUS_TAG, "Continuous configuration failed: %s",
                 esp_err_to_name(result));
        adc_continuous_driver_deinit(context, channel_states, channel_count);
        return result;
    }

    const adc_continuous_evt_cbs_t callbacks = {
        .on_conv_done = continuous_on_conv_done,
        .on_pool_ovf = continuous_on_pool_overflow,
    };
    result = adc_continuous_register_event_callbacks(
        context->handle, &callbacks, context->isr_state);
    if (result != ESP_OK) {
        ESP_LOGE(ADC_CONTINUOUS_TAG,
                 "Continuous callback registration failed: %s",
                 esp_err_to_name(result));
        adc_continuous_driver_deinit(context, channel_states, channel_count);
        return result;
    }

    ESP_LOGI(ADC_CONTINUOUS_TAG,
             "Configured ADC1 DMA: frame=%u bytes, ring=%u bytes, rate=%u Hz, channels=%u",
             (unsigned)ADC_CONTINUOUS_FRAME_SIZE,
             (unsigned)(ADC_CONTINUOUS_FRAME_SIZE * ADC_CONTINUOUS_FRAME_COUNT),
             (unsigned)ADC_CONTINUOUS_SAMPLE_FREQ_HZ,
             (unsigned)channel_count);

    result = adc_continuous_start(context->handle);
    if (result != ESP_OK) {
        ESP_LOGE(ADC_CONTINUOUS_TAG, "Continuous start failed: %s",
                 esp_err_to_name(result));
        adc_continuous_driver_deinit(context, channel_states, channel_count);
        return result;
    }

    context->channel_count = channel_count;
    context->channel_states = channel_states;
    context->started_at_us = esp_timer_get_time();
    *driver_context = context;
    return ESP_OK;
}

static esp_err_t continuous_switch_to_oneshot(adc_continuous_context_t *context)
{
    if (context == NULL || context->channel_states == NULL ||
        context->channel_count == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    if (context->using_oneshot_fallback) {
        return ESP_OK;
    }

    esp_err_t result = adc_continuous_stop(context->handle);
    if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) {
        return result;
    }
    /*
     * ESP-IDF 5.3 frees the ringbuffer before freeing the I2S0 interrupt
     * handle. Give a pending EOF ISR time to return after STOP has disabled
     * the interrupt, otherwise the ISR can dereference the deleted ringbuffer
     * while this task is switching to Oneshot.
     */
    vTaskDelay(pdMS_TO_TICKS(2));
    result = adc_continuous_deinit(context->handle);
    if (result != ESP_OK) {
        return result;
    }
    context->handle = NULL;

    const adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    result = adc_oneshot_new_unit(&unit_config, &context->oneshot_handle);
    if (result != ESP_OK) {
        return result;
    }

    const adc_oneshot_chan_cfg_t channel_config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_CONTINUOUS_ATTEN,
    };
    for (size_t i = 0U; i < context->channel_count; ++i) {
        result = adc_oneshot_config_channel(
            context->oneshot_handle,
            context->channel_states[i].channel,
            &channel_config);
        if (result != ESP_OK) {
            (void)adc_oneshot_del_unit(context->oneshot_handle);
            context->oneshot_handle = NULL;
            return result;
        }
    }

    context->using_oneshot_fallback = true;
    ESP_LOGE(ADC_CONTINUOUS_TAG,
             "No DMA frames after %u ms; switched safely to ADC1 Oneshot fallback",
             ADC_CONTINUOUS_STARTUP_GRACE_MS);
    return ESP_OK;
}

esp_err_t adc_continuous_driver_read_sample(
    void *driver_context,
    const adc_driver_channel_t *channel_state,
    float *out_voltage)
{
    if (driver_context == NULL || channel_state == NULL || out_voltage == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    adc_continuous_context_t *context = driver_context;
    if (context->using_oneshot_fallback) {
        return adc_read_with_multisampling(
            context->oneshot_handle, channel_state->channel,
            channel_state->channel_state.cali_handle,
            channel_state->channel_state.is_calibrated,
            out_voltage, ADC_CONTINUOUS_SAMPLES);
    }

    if (context->isr_state->frames_produced == 0U &&
        (esp_timer_get_time() - context->started_at_us) >=
            ((int64_t)ADC_CONTINUOUS_STARTUP_GRACE_MS * 1000LL)) {
        const esp_err_t fallback_result = continuous_switch_to_oneshot(context);
        if (fallback_result != ESP_OK) {
            ESP_LOGE(ADC_CONTINUOUS_TAG,
                     "Oneshot fallback initialization failed: %s",
                     esp_err_to_name(fallback_result));
            return fallback_result;
        }
        return adc_read_with_multisampling(
            context->oneshot_handle, channel_state->channel,
            channel_state->channel_state.cali_handle,
            channel_state->channel_state.is_calibrated,
            out_voltage, ADC_CONTINUOUS_SAMPLES);
    }

    const uint8_t requested_channel = channel_state->channel & 0x7U;
    if (requested_channel < SOC_ADC_MAX_CHANNEL_NUM &&
        context->cached_valid[requested_channel]) {
        *out_voltage = context->cached_voltage[requested_channel];
        context->cached_valid[requested_channel] = false;
        return ESP_OK;
    }

    /* Drain everything the DMA has queued and average it. The controller
     * produces samples far faster than the manager's cycle, so reading a single
     * frame per cycle overflowed the pool and left data waiting in the ring. */
    uint8_t buffer[ADC_CONTINUOUS_FRAME_SIZE];
    int64_t sum_voltage_mv[SOC_ADC_MAX_CHANNEL_NUM] = {0};
    int64_t sum_raw[SOC_ADC_MAX_CHANNEL_NUM] = {0};
    uint32_t sample_counts[SOC_ADC_MAX_CHANNEL_NUM] = {0};

    for (uint32_t frame = 0U; frame < ADC_CONTINUOUS_FRAME_COUNT; ++frame) {
        uint32_t bytes_read = 0U;
        const esp_err_t result = adc_continuous_read(
            context->handle, buffer, sizeof(buffer), &bytes_read,
            frame == 0U ? 100U : 0U);
        if (result != ESP_OK) {
            if (frame > 0U) break; /* backlog drained */
            const int64_t now_us = esp_timer_get_time();
            if (now_us - context->last_error_log_us >= 5000000LL) {
                context->last_error_log_us = now_us;
                ESP_LOGW(ADC_CONTINUOUS_TAG,
                         "DMA read failed: %s (frames=%lu overflows=%lu last_frame=%lu)",
                         esp_err_to_name(result),
                         (unsigned long)context->isr_state->frames_produced,
                         (unsigned long)context->isr_state->pool_overflows,
                         (unsigned long)context->isr_state->last_frame_size);
            }
            return result;
        }

        /* Each conversion result is SOC_ADC_DIGI_RESULT_BYTES long. Stepping by
         * the 4-byte DMA unit skipped every second result, so two of the four
         * channels were never seen. */
        for (uint32_t offset = 0U;
             offset + SOC_ADC_DIGI_RESULT_BYTES <= bytes_read;
             offset += SOC_ADC_DIGI_RESULT_BYTES) {
            const adc_digi_output_data_t *sample =
                (const adc_digi_output_data_t *)(buffer + offset);
            const uint8_t sample_channel = sample->type1.channel;
            if (sample_channel >= SOC_ADC_MAX_CHANNEL_NUM) {
                continue;
            }
            adc_driver_channel_t *sample_state = NULL;
            for (size_t i = 0U; i < context->channel_count; ++i) {
                if ((context->channel_states[i].channel & 0x7U) == sample_channel) {
                    sample_state = &context->channel_states[i];
                    break;
                }
            }
            if (sample_state == NULL) continue;
            const int raw_value = sample->type1.data;
            if (sample_state->channel_state.is_calibrated &&
                sample_state->channel_state.cali_handle != NULL) {
                int voltage_mv = 0;
                if (adc_cali_raw_to_voltage(
                        sample_state->channel_state.cali_handle,
                        raw_value, &voltage_mv) != ESP_OK) {
                    continue;
                }
                sum_voltage_mv[sample_channel] += voltage_mv;
            } else {
                sum_raw[sample_channel] += raw_value;
            }
            ++sample_counts[sample_channel];
        }
    }

    for (size_t i = 0U; i < context->channel_count; ++i) {
        const uint8_t channel = context->channel_states[i].channel & 0x7U;
        context->cached_valid[channel] = sample_counts[channel] != 0U;
        if (sample_counts[channel] == 0U) continue;
        if (context->channel_states[i].channel_state.is_calibrated &&
            context->channel_states[i].channel_state.cali_handle != NULL) {
            context->cached_voltage[channel] =
                (float)sum_voltage_mv[channel] /
                ((float)sample_counts[channel] * 1000.0f);
        } else {
            context->cached_voltage[channel] =
                ((float)sum_raw[channel] / (float)sample_counts[channel]) *
                ADC_DRIVER_REFERENCE_VOLTAGE / ADC_DRIVER_RAW_FULL_SCALE;
        }
    }
    if (requested_channel < SOC_ADC_MAX_CHANNEL_NUM &&
        context->cached_valid[requested_channel]) {
        *out_voltage = context->cached_voltage[requested_channel];
        context->cached_valid[requested_channel] = false;
        return ESP_OK;
    }
    return ESP_ERR_INVALID_STATE;
}

void adc_continuous_driver_deinit(void *driver_context,
                                 adc_driver_channel_t *channel_states,
                                 size_t channel_count)
{
    if (driver_context == NULL) {
        return;
    }
    adc_continuous_context_t *context = driver_context;
    if (context->oneshot_handle != NULL) {
        const esp_err_t oneshot_result = adc_oneshot_del_unit(
            context->oneshot_handle);
        if (oneshot_result != ESP_OK) {
            ESP_LOGW(ADC_CONTINUOUS_TAG, "ADC1 Oneshot cleanup failed: %s",
                     esp_err_to_name(oneshot_result));
        }
        context->oneshot_handle = NULL;
    }
    if (context->handle != NULL) {
        const esp_err_t stop_result = adc_continuous_stop(context->handle);
        if (stop_result != ESP_OK && stop_result != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(ADC_CONTINUOUS_TAG, "Continuous stop failed: %s",
                     esp_err_to_name(stop_result));
        }
        const esp_err_t deinit_result = adc_continuous_deinit(context->handle);
        if (deinit_result != ESP_OK) {
            ESP_LOGW(ADC_CONTINUOUS_TAG, "Continuous deinit failed: %s",
                     esp_err_to_name(deinit_result));
        }
    }
    if (channel_states != NULL) {
        for (size_t i = 0U; i < channel_count; ++i) {
            if (channel_states[i].channel_state.cali_handle != NULL) {
                adc_calibration_deinit(channel_states[i].channel_state.cali_handle);
                channel_states[i].channel_state.cali_handle = NULL;
                channel_states[i].channel_state.is_calibrated = false;
            }
        }
    }
    heap_caps_free(context->isr_state);
    context->isr_state = NULL;
    free(context);
}

const char *adc_continuous_driver_get_name(void)
{
    return "continuous";
}

esp_err_t adc_continuous_driver_get_runtime(
    void *driver_context, adc_driver_runtime_t *out)
{
    if (driver_context == NULL || out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const adc_continuous_context_t *context = driver_context;
    out->driver_state = context->using_oneshot_fallback
                     ? ADC_DRIVER_FALLBACK
                     : ADC_DRIVER_CONTINUOUS;
    out->frames_received = context->isr_state->frames_produced;
    out->frames_dropped = 0U;
    out->pool_overflows = context->isr_state->pool_overflows;
    return ESP_OK;
}

#endif /* ADC_MANAGER_MODE == ADC_MANAGER_MODE_CONTINUOUS */
