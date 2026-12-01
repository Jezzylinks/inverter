#ifndef PREDICTIVE_RUNTIME_H
#define PREDICTIVE_RUNTIME_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Starts the low-priority advisory analyzer. Call only after ADC/LCD startup
 * readiness has been confirmed. This service never controls inverter outputs. */
esp_err_t predictive_runtime_start(void);

#ifdef __cplusplus
}
#endif
#endif
