#include "mock_adc.h"
#include "adc.h"

#include <assert.h>
#include <string.h>

ADC_HandleTypeDef hadc;
MockAdcState mock_adc;

void MockAdc_Reset(void)
{
    memset(&mock_adc, 0, sizeof(mock_adc));
}

void MockAdc_SetSum(uint32_t sum)
{
    assert(sum <= 4095U * 16U);
    for (unsigned int i = 0U; i < 16U; ++i)
    {
        mock_adc.samples[i] = (uint16_t)(sum / 16U + (i < sum % 16U ? 1U : 0U));
    }
    mock_adc.sample_index = 0U;
}

uint32_t HAL_GetTick(void)
{
    return mock_adc.tick;
}

HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *adc)
{
    assert(adc == &hadc);
    ++mock_adc.calibration_calls;
    if (mock_adc.enabled != 0U)
    {
        return HAL_ERROR;
    }
    return mock_adc.calibration_result;
}

HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *adc)
{
    assert(adc == &hadc && mock_adc.converting == 0U);
    ++mock_adc.start_calls;
    if (mock_adc.start_result == HAL_OK)
    {
        mock_adc.enabled = 1U;
        mock_adc.converting = 1U;
    }
    return mock_adc.start_result;
}

HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *adc, uint32_t timeout)
{
    assert(adc == &hadc && mock_adc.converting != 0U);
    assert(timeout > 0U && timeout <= 5U);
    ++mock_adc.poll_calls;
    if (mock_adc.poll_result == HAL_OK)
    {
        mock_adc.converting = 0U;
    }
    return mock_adc.poll_result;
}

uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *adc)
{
    assert(adc == &hadc && mock_adc.enabled != 0U && mock_adc.converting == 0U);
    return mock_adc.samples[mock_adc.sample_index++ % 16U];
}

HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *adc)
{
    assert(adc == &hadc);
    ++mock_adc.stop_calls;
    if (mock_adc.stop_result == HAL_OK)
    {
        mock_adc.enabled = 0U;
        mock_adc.converting = 0U;
    }
    return mock_adc.stop_result;
}
