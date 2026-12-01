#include "fan.h"
#include "temperature.h"
#include "tim.h"

#include <assert.h>
#include <stdio.h>

static TIM_TypeDef registers;
TIM_HandleTypeDef htim14 = {&registers};
static uint32_t tick;
static int16_t temperature;
static HAL_StatusTypeDef temperature_status;

uint32_t HAL_GetTick(void)
{
    return tick;
}

/* Fan policy is tested with exact temperature boundaries, independently of
   NTC conversion. Protocol tests also exercise the real temperature driver. */
HAL_StatusTypeDef Temperature_GetDeciC(int16_t *result)
{
    if (temperature_status == HAL_OK) *result = temperature;
    return temperature_status;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    assert(timer == &htim14 && channel == TIM_CHANNEL_1);
    return HAL_OK;
}

static void ExpectPercent(uint8_t percent)
{
    assert(Fan_GetPercent() == percent);
    assert(registers.ARR == 65535U);
    if (percent == 0U || percent == 100U)
    {
        assert((registers.CCMR1 & TIM_CCMR1_OC1M) ==
               (percent == 0U ? TIM_OCMODE_FORCED_INACTIVE : TIM_OCMODE_FORCED_ACTIVE));
    }
    else
    {
        assert((registers.CCMR1 & TIM_CCMR1_OC1M) == TIM_OCMODE_PWM1);
        assert(registers.CCR1 == 65536U * percent / 100U);
    }
}

static void PollAt(int16_t deci_c)
{
    temperature = deci_c;
    temperature_status = HAL_OK;
    Fan_Poll();
}

static void Hold(int16_t deci_c, uint32_t ms)
{
    PollAt(deci_c);
    while (ms > 0U)
    {
        uint32_t step = ms > 100U ? 100U : ms;
        tick += step;
        ms -= step;
        PollAt(deci_c);
    }
}

static void Reset(void)
{
    registers = (TIM_TypeDef){.ARR = 65535U};
    tick = 0U;
    temperature_status = HAL_ERROR;
    assert(Fan_Init() == HAL_OK && Fan_IsAuto() != 0U);
    ExpectPercent(100U);
}

static void StartCool(void)
{
    Reset();
    Hold(250, 4999U);
    ExpectPercent(100U);
    Hold(250, 1U);
    ExpectPercent(0U);
}

static void TestStages(void)
{
    StartCool();
    PollAt(399); ExpectPercent(0U);
    PollAt(400); ExpectPercent(40U);
    PollAt(499); ExpectPercent(40U);
    PollAt(500); ExpectPercent(60U);
    PollAt(599); ExpectPercent(60U);
    PollAt(600); ExpectPercent(80U);
    PollAt(699); ExpectPercent(80U);
    PollAt(700); ExpectPercent(100U);
    Hold(670, 6000U); ExpectPercent(100U); /* Strictly below 67 C to release. */
    Hold(669, 4999U); ExpectPercent(100U);
    Hold(669, 1U); ExpectPercent(80U);
    Hold(570, 6000U); ExpectPercent(80U);
    Hold(569, 4999U); ExpectPercent(80U);
    Hold(569, 1U); ExpectPercent(60U);
    Hold(470, 6000U); ExpectPercent(60U);
    Hold(469, 5000U); ExpectPercent(40U);
    Hold(370, 6000U); ExpectPercent(40U);
    Hold(369, 5000U); ExpectPercent(0U);
    PollAt(650); ExpectPercent(80U); /* Heating can jump directly across stages. */
    Hold(-50, 5000U); ExpectPercent(0U); /* Cooling may also skip stages after hold. */
}

static void TestInterruptedCooling(void)
{
    StartCool();
    PollAt(500); ExpectPercent(60U);
    Hold(469, 4900U); ExpectPercent(60U);
    PollAt(470); /* Back into hysteresis: cancel pending decrease. */
    Hold(469, 4900U); ExpectPercent(60U);
    Hold(469, 100U); ExpectPercent(40U);

    PollAt(650); ExpectPercent(80U);
    Hold(550, 4900U); ExpectPercent(80U);
    Hold(450, 4900U); ExpectPercent(80U); /* New lower target restarts its 5 s hold. */
    Hold(450, 100U); ExpectPercent(40U);

    PollAt(500); ExpectPercent(60U);
    Hold(450, 4900U); ExpectPercent(60U);
    tick += 1000U; /* A control-loop pause cannot complete a continuous hold. */
    Hold(450, 4999U); ExpectPercent(60U);
    Hold(450, 1U); ExpectPercent(40U);
}

static void TestManualAndAuto(void)
{
    StartCool();
    assert(Fan_SetPercent(25U) == HAL_OK && Fan_IsAuto() == 0U);
    ExpectPercent(25U);
    PollAt(650); ExpectPercent(25U);
    assert(Fan_SetPercent(101U) == HAL_ERROR && Fan_IsAuto() == 0U);
    ExpectPercent(25U);
    Fan_SetAuto();
    assert(Fan_IsAuto() != 0U); ExpectPercent(80U);
    assert(Fan_SetPercent(101U) == HAL_ERROR && Fan_IsAuto() != 0U);

    assert(Fan_SetPercent(0U) == HAL_OK);
    PollAt(700); ExpectPercent(100U);
    assert(Fan_SetPercent(20U) == HAL_OK); ExpectPercent(100U);
    Hold(669, 4900U); ExpectPercent(100U);
    PollAt(670); /* Interrupted recovery must restart. */
    Hold(669, 4999U); ExpectPercent(100U);
    Hold(669, 1U); ExpectPercent(20U);
    assert(Fan_IsAuto() == 0U); /* Restore remembered manual setpoint. */
    Fan_SetAuto();
    assert(Fan_IsAuto() != 0U); ExpectPercent(80U);
    assert(Fan_Init() == HAL_OK && Fan_IsAuto() != 0U); /* Reboot restores auto. */
    ExpectPercent(100U);
}

static void TestSensorFailure(void)
{
    StartCool();
    assert(Fan_SetPercent(0U) == HAL_OK);
    temperature_status = HAL_ERROR;
    Fan_Poll(); ExpectPercent(100U);
    assert(Fan_SetPercent(30U) == HAL_OK); ExpectPercent(100U);
    Fan_SetAuto(); ExpectPercent(100U);
    Hold(250, 4900U); ExpectPercent(100U);
    temperature_status = HAL_ERROR;
    Fan_Poll();
    Hold(250, 4999U); ExpectPercent(100U);
    Hold(250, 1U); ExpectPercent(0U);
}

static void TestTickWrap(void)
{
    StartCool();
    tick = UINT32_MAX - 2500U;
    PollAt(550); ExpectPercent(60U);
    Hold(450, 4999U); ExpectPercent(60U);
    Hold(450, 1U); ExpectPercent(40U);

    PollAt(750); ExpectPercent(100U);
    tick = UINT32_MAX - 2000U;
    assert(Fan_SetPercent(10U) == HAL_OK);
    Hold(250, 4999U); ExpectPercent(100U);
    Hold(250, 1U); ExpectPercent(10U);
}

int main(void)
{
    TestStages();
    TestInterruptedCooling();
    TestManualAndAuto();
    TestSensorFailure();
    TestTickWrap();
    puts("PASS: fan auto stages, hysteresis, cooling hold, manual override and protection");
    return 0;
}
