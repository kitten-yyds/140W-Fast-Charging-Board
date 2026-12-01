#include "temperature.h"
#include "mock_adc.h"

#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>

static uint32_t ReferenceAdcSum(double celsius)
{
    double resistance = 100000.0 * exp(3950.0 * (1.0 / (celsius + 273.15) -
                                                1.0 / 298.15));
    return (uint32_t)lround(16.0 * 4095.0 * resistance / (33000.0 + resistance));
}

static double ReferenceCelsius(uint32_t sum)
{
    double resistance = 33000.0 * sum / (4095.0 * 16.0 - sum);
    return 1.0 / (1.0 / 298.15 + log(resistance / 100000.0) / 3950.0) - 273.15;
}

static void Reset(void)
{
    MockAdc_Reset();
    Temperature_Init();
}

static int16_t ReadSample(uint32_t sum)
{
    int16_t temperature;

    MockAdc_SetSum(sum);
    mock_adc.tick += 100U;
    Temperature_Poll();
    assert(Temperature_GetDeciC(&temperature) == HAL_OK);
    assert(mock_adc.sample_index == 16U);
    assert(mock_adc.converting == 0U && mock_adc.enabled == 0U);
    return temperature;
}

static void ExpectInvalid(void)
{
    int16_t sentinel = -12345;

    assert(Temperature_GetDeciC(&sentinel) == HAL_ERROR);
    assert(sentinel == -12345);
}

static void TestConversion(void)
{
    double max_error = 0.0;
    int16_t previous = 1250;

    Reset();
    /* Exhaust the usable ADC sums against an independent double-precision
       beta equation. This checks all interpolation intervals and monotonicity. */
    for (uint32_t sum = ReferenceAdcSum(125.0); sum <= ReferenceAdcSum(-40.0); ++sum)
    {
        int16_t actual = ReadSample(sum);
        double error = fabs(actual / 10.0 - ReferenceCelsius(sum));

        assert(error < 0.25);
        assert(actual <= previous);
        previous = actual;
        if (error > max_error)
        {
            max_error = error;
        }
    }
    assert(mock_adc.calibration_calls == 1U);
    assert(ReadSample(3079U * 16U) == 250); /* A 100 kohm resistor at U8. */
    assert(ReadSample(ReferenceAdcSum(0.0)) == 0);
    assert(ReadSample(ReferenceAdcSum(50.0)) == 500);
    assert(ReadSample(ReferenceAdcSum(100.0)) == 1000);
    assert(ReadSample(4062U * 16U) == -400); /* Cold endpoint rounded to 1 count. */
    assert(ReadSample(402U * 16U) == 1250);
    printf("PASS: full NTC conversion range, maximum interpolation error %.3f C\n", max_error);
}

static void TestTiming(void)
{
    int16_t temperature;

    Reset();
    ExpectInvalid();
    assert(Temperature_GetDeciC(NULL) == HAL_ERROR);
    MockAdc_SetSum(3079U * 16U);
    Temperature_Poll(); /* First sample is available at tick zero. */
    assert(Temperature_GetDeciC(&temperature) == HAL_OK && temperature == 250);
    assert(mock_adc.start_calls == 16U);
    mock_adc.tick = 99U;
    Temperature_Poll();
    assert(mock_adc.start_calls == 16U);
    mock_adc.tick = 100U;
    Temperature_Poll();
    assert(mock_adc.start_calls == 32U);
    mock_adc.tick = 600U;
    assert(Temperature_GetDeciC(&temperature) == HAL_OK);
    mock_adc.tick = 601U;
    ExpectInvalid();
    Temperature_Poll();
    assert(Temperature_GetDeciC(&temperature) == HAL_OK);

    Reset();
    mock_adc.tick = UINT32_MAX - 50U;
    Temperature_Init();
    MockAdc_SetSum(3079U * 16U);
    Temperature_Poll();
    mock_adc.tick += 99U; /* Cross the HAL tick wrap. */
    Temperature_Poll();
    assert(mock_adc.start_calls == 16U);
    assert(Temperature_GetDeciC(&temperature) == HAL_OK);
    ++mock_adc.tick;
    Temperature_Poll();
    assert(mock_adc.start_calls == 32U);
    mock_adc.tick += 501U;
    ExpectInvalid();
}

static void TestSensorFaults(void)
{
    static const uint16_t invalid[] = {0, 8, 4087, 4095, 20, 200, 4070};

    Reset();
    for (size_t i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
    {
        (void)ReadSample(3079U * 16U);
        MockAdc_SetSum((uint32_t)invalid[i] * 16U);
        mock_adc.tick += 100U;
        Temperature_Poll();
        ExpectInvalid();
    }
    /* One open/short sample must invalidate an otherwise plausible average. */
    for (unsigned int i = 0U; i < 2U; ++i)
    {
        MockAdc_SetSum(3079U * 16U);
        mock_adc.samples[7] = (i == 0U) ? 0U : 4095U;
        mock_adc.tick += 100U;
        Temperature_Poll();
        ExpectInvalid();
        assert(mock_adc.enabled == 0U);
    }
    assert(ReadSample(3079U * 16U) == 250); /* Recovery when the probe reconnects. */
}

static void TestAdcFaults(void)
{
    Reset();
    MockAdc_SetSum(3079U * 16U);
    mock_adc.calibration_result = HAL_ERROR;
    Temperature_Poll();
    ExpectInvalid();
    assert(mock_adc.start_calls == 0U);
    mock_adc.calibration_result = HAL_OK;
    assert(ReadSample(3079U * 16U) == 250);
    assert(mock_adc.calibration_calls == 2U);

    mock_adc.start_result = HAL_ERROR;
    mock_adc.tick += 100U;
    Temperature_Poll();
    ExpectInvalid();
    assert(mock_adc.enabled == 0U);
    mock_adc.start_result = HAL_OK;
    assert(ReadSample(3079U * 16U) == 250);

    mock_adc.poll_result = HAL_TIMEOUT;
    mock_adc.tick += 100U;
    Temperature_Poll();
    ExpectInvalid();
    assert(mock_adc.converting == 0U && mock_adc.enabled == 0U);
    mock_adc.poll_result = HAL_OK;
    assert(ReadSample(3079U * 16U) == 250);

    mock_adc.stop_result = HAL_ERROR;
    mock_adc.tick += 100U;
    Temperature_Poll();
    ExpectInvalid();
    mock_adc.stop_result = HAL_OK;
    assert(ReadSample(3079U * 16U) == 250);
}

int main(void)
{
    TestConversion();
    TestTiming();
    TestSensorFaults();
    TestAdcFaults();
    puts("PASS: temperature timing, stale data, probe faults and ADC failure recovery");
    return 0;
}
