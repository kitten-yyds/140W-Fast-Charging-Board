#ifndef MOCK_ADC_H
#define MOCK_ADC_H

#include "stm32f0xx_hal.h"

typedef struct
{
    uint32_t tick;
    uint16_t samples[16];
    unsigned int sample_index;
    unsigned int calibration_calls;
    unsigned int start_calls;
    unsigned int poll_calls;
    unsigned int stop_calls;
    uint8_t enabled;
    uint8_t converting;
    HAL_StatusTypeDef calibration_result;
    HAL_StatusTypeDef start_result;
    HAL_StatusTypeDef poll_result;
    HAL_StatusTypeDef stop_result;
} MockAdcState;

extern MockAdcState mock_adc;

void MockAdc_Reset(void);
/* Distribute this sum across 16 integer ADC readings. */
void MockAdc_SetSum(uint32_t sum);

#endif
