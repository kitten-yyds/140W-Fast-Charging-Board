#ifndef TEMPERATURE_H
#define TEMPERATURE_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Call after MX_ADC_Init(), then poll regularly from the main loop. */
void Temperature_Init(void);
void Temperature_Poll(void);

/* Return the latest valid temperature in tenths of a degree Celsius.
   Return HAL_ERROR before the first sample, on a fault, or if data is stale. */
HAL_StatusTypeDef Temperature_GetDeciC(int16_t *temperature);

#ifdef __cplusplus
}
#endif

#endif
