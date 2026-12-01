#include "ina226.h"
#include "mock_adc.h"
#include "mock_ina_bus.h"

#include <assert.h>
#include <stddef.h>
#include <stdio.h>

static void Reset(void)
{
    MockAdc_Reset();
    MockInaBus_Reset();
    INA226_Init();
}

static void PollNext(void)
{
    mock_adc.tick += 100U;
    INA226_Poll();
}

static void ExpectInvalid(void)
{
    uint32_t voltage = 123456U;
    int32_t current = -123456;

    assert(INA226_GetVoltageMv(&voltage) == HAL_ERROR && voltage == 123456U);
    assert(INA226_GetCurrentMa(&current) == HAL_ERROR && current == -123456);
}

static void ExpectMeasurement(uint32_t mv, int32_t ma)
{
    uint32_t voltage;
    int32_t current;

    assert(INA226_GetVoltageMv(&voltage) == HAL_OK && voltage == mv);
    assert(INA226_GetCurrentMa(&current) == HAL_OK && current == ma);
}

static void Configure(void)
{
    INA226_Poll();
    assert(mock_ina_bus.regs[0x00] == 0x4527U);
    assert(mock_ina_bus.regs[0x05] == 1024U);
    ExpectInvalid();
}

static void TestMeasurement(void)
{
    Reset();
    ExpectInvalid();
    assert(INA226_GetVoltageMv(NULL) == HAL_ERROR);
    assert(INA226_GetCurrentMa(NULL) == HAL_ERROR);
    Configure();
    MockInaBus_SetMeasurement(16000U, 7000); /* 20 V, 17.5 mV / 5 mohm = 3.5 A. */
    mock_adc.tick = 99U;
    INA226_Poll();
    ExpectInvalid();
    assert(mock_ina_bus.read_calls == 2U);
    mock_adc.tick = 100U;
    INA226_Poll();
    ExpectMeasurement(20000U, 3500);

    MockInaBus_SetMeasurement(22400U, 10000); /* 28 V * 5 A = 140 W. */
    PollNext();
    ExpectMeasurement(28000U, 5000);
    MockInaBus_SetMeasurement(4000U, -2000);
    PollNext();
    ExpectMeasurement(5000U, -1000);
    MockInaBus_SetMeasurement(0U, 0);
    PollNext();
    ExpectMeasurement(0U, 0);
    MockInaBus_SetMeasurement(1U, -2);
    PollNext();
    ExpectMeasurement(1U, -1);
    MockInaBus_SetMeasurement(3U, 2);
    PollNext();
    ExpectMeasurement(4U, 1);
    MockInaBus_SetMeasurement(28800U, 32766);
    PollNext();
    ExpectMeasurement(36000U, 16383);
}

static void TestFreshness(void)
{
    Reset();
    Configure();
    PollNext(); /* Conversion not ready yet. */
    ExpectInvalid();
    MockInaBus_SetMeasurement(16000U, 7000);
    PollNext();
    ExpectMeasurement(20000U, 3500);
    for (unsigned int i = 0U; i < 5U; ++i)
    {
        PollNext(); /* Ready flag was cleared by the register read. */
        ExpectMeasurement(20000U, 3500);
    }
    ++mock_adc.tick;
    ExpectInvalid();
    MockInaBus_SetMeasurement(4000U, 0);
    PollNext();
    ExpectMeasurement(5000U, 0);

    Reset();
    mock_adc.tick = UINT32_MAX - 150U;
    INA226_Init();
    Configure();
    MockInaBus_SetMeasurement(16000U, 7000);
    PollNext();
    ExpectMeasurement(20000U, 3500);
    mock_adc.tick += 99U; /* Wrap around the tick counter. */
    unsigned int reads = mock_ina_bus.read_calls;
    INA226_Poll();
    assert(reads == mock_ina_bus.read_calls);
    ExpectMeasurement(20000U, 3500);
    mock_adc.tick += 402U;
    ExpectInvalid();
}

static void TestInitFailures(void)
{
    Reset();
    mock_ina_bus.init_result = HAL_TIMEOUT;
    INA226_Poll();
    ExpectInvalid();
    assert(mock_ina_bus.read_calls == 0U);
    mock_ina_bus.init_result = HAL_OK;
    PollNext();
    MockInaBus_SetMeasurement(16000U, 7000);
    PollNext();
    ExpectMeasurement(20000U, 3500);

    for (unsigned int i = 0U; i < 2U; ++i)
    {
        Reset();
        mock_ina_bus.regs[i == 0U ? 0xFE : 0xFF] = 0xFFFFU;
        INA226_Poll();
        ExpectInvalid();
        assert(mock_ina_bus.write_calls == 0U);
    }
    Reset();
    mock_ina_bus.regs[0xFF] = 0x2261U; /* New die revision is also supported. */
    Configure();
    MockInaBus_SetMeasurement(16000U, 7000);
    PollNext();
    ExpectMeasurement(20000U, 3500);

    const uint8_t fail_regs[] = {0xFE, 0xFF, 0x05, 0x00};
    for (size_t i = 0U; i < sizeof(fail_regs); ++i)
    {
        Reset();
        mock_ina_bus.fail_reg = fail_regs[i];
        INA226_Poll();
        ExpectInvalid();
        mock_ina_bus.fail_reg = -1;
        PollNext();
        MockInaBus_SetMeasurement(16000U, 7000);
        PollNext();
        ExpectMeasurement(20000U, 3500);
    }
}

static void TestReadFailures(void)
{
    const uint8_t fail_regs[] = {0x00, 0x05, 0x06, 0x02, 0x04, 0x01};

    for (size_t i = 0U; i < sizeof(fail_regs); ++i)
    {
        Reset();
        Configure();
        MockInaBus_SetMeasurement(16000U, 7000);
        PollNext();
        ExpectMeasurement(20000U, 3500);
        MockInaBus_SetMeasurement(22400U, 10000);
        mock_ina_bus.fail_reg = fail_regs[i];
        PollNext();
        ExpectInvalid(); /* No partially updated voltage/current pair. */
        mock_ina_bus.fail_reg = -1;
        PollNext(); /* Reconfigure and wait for a new average. */
        ExpectInvalid();
        MockInaBus_SetMeasurement(22400U, 10000);
        PollNext();
        ExpectMeasurement(28000U, 5000);
    }
}

static void TestDeviceFaults(void)
{
    Reset();
    Configure();
    MockInaBus_SetMeasurement(16000U, 7000);
    PollNext();
    mock_ina_bus.regs[0x00] = 0x4127U;
    mock_ina_bus.regs[0x05] = 0U; /* Simulate INA226 losing power. */
    PollNext();
    ExpectInvalid();
    PollNext();
    ExpectInvalid();
    MockInaBus_SetMeasurement(16000U, 7000);
    PollNext();
    ExpectMeasurement(20000U, 3500);
    mock_ina_bus.regs[0x06] |= 0x0004U;
    PollNext();
    ExpectInvalid();
    mock_ina_bus.regs[0x06] = 0U;

    const int16_t saturated[] = {32767, -32768};
    for (size_t i = 0U; i < sizeof(saturated) / sizeof(saturated[0]); ++i)
    {
        MockInaBus_SetMeasurement(16000U, saturated[i]);
        PollNext();
        ExpectInvalid();
    }
    MockInaBus_SetMeasurement(28801U, 7000);
    PollNext();
    ExpectInvalid();
    MockInaBus_SetMeasurement(16000U, 7000);
    PollNext();
    ExpectMeasurement(20000U, 3500);
}

int main(void)
{
    TestMeasurement();
    TestFreshness();
    TestInitFailures();
    TestReadFailures();
    TestDeviceFaults();
    puts("PASS: INA226 calibration, conversions, freshness, faults and recovery");
    return 0;
}
