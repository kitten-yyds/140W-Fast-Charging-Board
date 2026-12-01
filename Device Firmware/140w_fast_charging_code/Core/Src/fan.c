#include "fan.h"
#include "temperature.h"
#include "tim.h"

#define STAGE_COUNT 5U
#define HYSTERESIS_DECI_C 30
#define FULL_SPEED_DECI_C 700
#define RECOVERY_DECI_C (FULL_SPEED_DECI_C - HYSTERESIS_DECI_C)
#define COOLING_HOLD_MS 5000U
#define CONTROL_MAX_GAP_MS 500U

static const int16_t stage_temperature[STAGE_COUNT] = {0, 400, 500, 600, 700};
static const uint8_t stage_percent[STAGE_COUNT] = {0, 40, 60, 80, 100};
static uint8_t fan_percent;
static uint8_t auto_enabled;
static uint8_t manual_percent;
static uint8_t auto_stage;
static uint8_t down_pending;
static uint8_t down_target;
static uint32_t down_since;
static uint8_t protection_active;
static uint8_t recovery_pending;
static uint32_t recovery_since;
static uint32_t last_poll_ms;

static void ApplyPercent(uint8_t percent)
{
    uint32_t mode;
    uint32_t compare = 0U;

    if (percent == fan_percent)
    {
        return;
    }

    if (percent == 0U)
    {
        mode = TIM_OCMODE_FORCED_INACTIVE;
    }
    else if (percent == 100U)
    {
        /* ARR is 65535: ARR + 1 would overflow the 16-bit CCR register. */
        mode = TIM_OCMODE_FORCED_ACTIVE;
    }
    else
    {
        mode = TIM_OCMODE_PWM1;
        compare = ((__HAL_TIM_GET_AUTORELOAD(&htim14) + 1U) * percent) / 100U;
    }

    __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1, compare);
    MODIFY_REG(htim14.Instance->CCMR1, TIM_CCMR1_OC1M, mode);
    /* Load the compare preload immediately, including after leaving 0/100%. */
    htim14.Instance->EGR = TIM_EGR_UG;
    fan_percent = percent;
}

HAL_StatusTypeDef Fan_Init(void)
{
    auto_enabled = 1U;
    manual_percent = 0U;
    auto_stage = STAGE_COUNT - 1U;
    down_pending = 0U;
    down_target = 0U;
    down_since = 0U;
    protection_active = 1U;
    recovery_pending = 0U;
    recovery_since = 0U;
    last_poll_ms = HAL_GetTick();
    fan_percent = 255U; /* Ensure the first output is written to the timer. */
    ApplyPercent(100U);
    return HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1);
}

void Fan_Poll(void)
{
    int16_t temperature;
    uint32_t now = HAL_GetTick();
    uint8_t target;

    /* An unobserved gap cannot count toward continuous cooling/recovery. */
    if ((uint32_t)(now - last_poll_ms) > CONTROL_MAX_GAP_MS)
    {
        down_pending = 0U;
        recovery_pending = 0U;
    }
    last_poll_ms = now;

    if (Temperature_GetDeciC(&temperature) != HAL_OK || temperature >= FULL_SPEED_DECI_C)
    {
        protection_active = 1U;
        recovery_pending = 0U;
        auto_stage = STAGE_COUNT - 1U;
        down_pending = 0U;
        ApplyPercent(100U);
        return;
    }

    /* Protection applies in either mode. Retain the selected mode and manual
       setpoint, then restore them only after 5 s of valid temperature <67 C. */
    if (protection_active != 0U)
    {
        if (temperature >= RECOVERY_DECI_C)
        {
            recovery_pending = 0U;
        }
        else if (recovery_pending == 0U)
        {
            recovery_pending = 1U;
            recovery_since = now;
        }
        else if ((uint32_t)(now - recovery_since) >= COOLING_HOLD_MS)
        {
            protection_active = 0U;
            recovery_pending = 0U;
        }
    }

    /* Maintain the automatic stage even in manual mode, so switching back to
       auto uses recent temperature history. Rising transitions are immediate. */
    target = auto_stage;
    while (target + 1U < STAGE_COUNT && temperature >= stage_temperature[target + 1U])
    {
        ++target;
    }
    while (target > 0U && temperature < stage_temperature[target] - HYSTERESIS_DECI_C)
    {
        --target;
    }
    if (target > auto_stage)
    {
        auto_stage = target;
        down_pending = 0U;
    }
    else if (target < auto_stage)
    {
        if (down_pending == 0U || down_target != target)
        {
            down_pending = 1U;
            down_target = target;
            down_since = now;
        }
        else if ((uint32_t)(now - down_since) >= COOLING_HOLD_MS)
        {
            auto_stage = target;
            down_pending = 0U;
        }
    }
    else
    {
        down_pending = 0U;
    }

    ApplyPercent(protection_active != 0U ? 100U :
                 (auto_enabled != 0U ? stage_percent[auto_stage] : manual_percent));
}

HAL_StatusTypeDef Fan_SetPercent(uint8_t percent)
{
    if (percent > 100U)
    {
        return HAL_ERROR;
    }
    manual_percent = percent;
    auto_enabled = 0U;
    Fan_Poll();
    return HAL_OK;
}

void Fan_SetAuto(void)
{
    auto_enabled = 1U;
    Fan_Poll();
}

uint8_t Fan_IsAuto(void)
{
    return auto_enabled;
}

uint8_t Fan_GetPercent(void)
{
    return fan_percent;
}
