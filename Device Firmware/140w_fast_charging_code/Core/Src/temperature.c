#include "temperature.h"
#include "adc.h"

#include <stddef.h>

#define SAMPLE_INTERVAL_MS 100U
#define SAMPLE_MAX_AGE_MS 500U
#define SAMPLE_COUNT 16U
#define ADC_TIMEOUT_MS 2U
#define ADC_SHORT_MAX 8U
#define ADC_OPEN_MIN 4087U

/* PA0: 3V3 -- R17 (33 kohm) -- ADC -- NTC (100 kohm at 25 C, B=3950) -- GND.
   ADC reference and divider supply share VDDA, so supply voltage cancels out.
   Table: -40 to 125 C in 5 C steps, expressed as the sum of 16 ADC samples.
   Each entry is round(16 * 4095 * R / (33000 + R)), where
   R = 100000 * exp(3950 * (1 / (T + 273.15) - 1 / 298.15)).
   Retaining the sum preserves the fractional part of the averaged ADC value.
   Linear interpolation has <0.25 C error against this ideal beta model. */
static const uint16_t adc_sums[] = {
    64986, 64761, 64458, 64055, 63531, 62857, 62007, 60951,
    59664, 58122, 56309, 54222, 51866, 49263, 46449, 43470,
    40383, 37250, 34131, 31082, 28152, 25379, 22788, 20397,
    18211, 16231, 14448, 12853, 11432, 10171, 9054, 8067,
    7195, 6426
};

static uint32_t last_sample_ms;
static uint32_t last_valid_ms;
static int16_t temperature_deci_c;
static uint8_t sample_valid;
static uint8_t adc_calibrated;

static HAL_StatusTypeDef ConvertAdcSum(uint32_t sum, int16_t *temperature)
{
    const size_t count = sizeof(adc_sums) / sizeof(adc_sums[0]);

    /* Allow half an ADC count at the endpoints for integer quantization. */
    if (sum > adc_sums[0] + SAMPLE_COUNT / 2U ||
        sum + SAMPLE_COUNT / 2U < adc_sums[count - 1U])
    {
        return HAL_ERROR;
    }
    if (sum >= adc_sums[0])
    {
        *temperature = -400;
        return HAL_OK;
    }
    if (sum <= adc_sums[count - 1U])
    {
        *temperature = 1250;
        return HAL_OK;
    }

    for (size_t i = 1U; i < count; ++i)
    {
        if (sum >= adc_sums[i])
        {
            uint32_t span = (uint32_t)adc_sums[i - 1U] - adc_sums[i];
            uint32_t offset = ((uint32_t)adc_sums[i - 1U] - sum) * 50U;

            *temperature = (int16_t)(-400 + (int32_t)(i - 1U) * 50 +
                                    (int32_t)((offset + span / 2U) / span));
            return HAL_OK;
        }
    }
    return HAL_ERROR;
}

void Temperature_Init(void)
{
    sample_valid = 0U;
    adc_calibrated = 0U;
    temperature_deci_c = 0;
    last_valid_ms = 0U;
    /* The first poll takes a sample immediately, including at tick zero. */
    last_sample_ms = HAL_GetTick() - SAMPLE_INTERVAL_MS;
}

void Temperature_Poll(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t sum = 0U;

    if ((uint32_t)(now - last_sample_ms) < SAMPLE_INTERVAL_MS)
    {
        return;
    }
    last_sample_ms = now;
    sample_valid = 0U;

    if (adc_calibrated == 0U)
    {
        /* Also retry stopping the ADC after an earlier stop failure.
           Failure leaves communication working and is retried next period. */
        if (HAL_ADC_Stop(&hadc) != HAL_OK ||
            HAL_ADCEx_Calibration_Start(&hadc) != HAL_OK)
        {
            return;
        }
        adc_calibrated = 1U;
    }

    for (uint32_t i = 0U; i < SAMPLE_COUNT; ++i)
    {
        uint32_t raw;

        if (HAL_ADC_Start(&hadc) != HAL_OK ||
            HAL_ADC_PollForConversion(&hadc, ADC_TIMEOUT_MS) != HAL_OK)
        {
            /* Do not keep serving an old temperature after an ADC failure. */
            (void)HAL_ADC_Stop(&hadc);
            adc_calibrated = 0U;
            return;
        }
        raw = HAL_ADC_GetValue(&hadc);
        if (raw <= ADC_SHORT_MAX || raw >= ADC_OPEN_MIN)
        {
            /* Check each sample so averaging cannot conceal a rail fault. */
            if (HAL_ADC_Stop(&hadc) != HAL_OK)
            {
                adc_calibrated = 0U;
            }
            return;
        }
        sum += raw;
    }

    if (HAL_ADC_Stop(&hadc) != HAL_OK)
    {
        adc_calibrated = 0U;
        return;
    }
    if (ConvertAdcSum(sum, &temperature_deci_c) == HAL_OK)
    {
        last_valid_ms = HAL_GetTick();
        sample_valid = 1U;
    }
}

HAL_StatusTypeDef Temperature_GetDeciC(int16_t *temperature)
{
    if (temperature == NULL || sample_valid == 0U ||
        (uint32_t)(HAL_GetTick() - last_valid_ms) > SAMPLE_MAX_AGE_MS)
    {
        return HAL_ERROR;
    }
    *temperature = temperature_deci_c;
    return HAL_OK;
}
