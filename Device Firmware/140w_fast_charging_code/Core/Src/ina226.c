#include "ina226.h"
#include "soft_i2c.h"

#include <stddef.h>

#define INA226_ADDRESS 0x40U
#define REG_CONFIG 0x00U
#define REG_SHUNT 0x01U
#define REG_BUS 0x02U
#define REG_CURRENT 0x04U
#define REG_CALIBRATION 0x05U
#define REG_MASK 0x06U
#define REG_MANUFACTURER 0xFEU
#define REG_DIE 0xFFU
#define CONFIG_VALUE 0x4527U /* 16 averages, 1.1 ms bus + shunt, continuous. */
/* CAL = 0.00512 / (Current_LSB * Rshunt), 1 mA/bit and R9 = 0.005 ohm. */
#define CALIBRATION_VALUE 1024U
#define MASK_READY 0x0008U
#define MASK_OVERFLOW 0x0004U
#define SAMPLE_INTERVAL_MS 100U
#define SAMPLE_MAX_AGE_MS 500U

static uint32_t last_poll_ms;
static uint32_t last_valid_ms;
static uint32_t voltage_mv;
static int32_t current_ma;
static uint8_t configured;
static uint8_t sample_valid;

static HAL_StatusTypeDef Read(uint8_t reg, uint16_t *value)
{
    return SoftI2C_ReadRegister16(INA226_ADDRESS, reg, value);
}

static HAL_StatusTypeDef Configure(void)
{
    uint16_t manufacturer;
    uint16_t die;

    if (SoftI2C_Init() != HAL_OK || Read(REG_MANUFACTURER, &manufacturer) != HAL_OK ||
        Read(REG_DIE, &die) != HAL_OK || manufacturer != 0x5449U ||
        (die & 0xFFF0U) != 0x2260U)
    {
        return HAL_ERROR;
    }
    if (SoftI2C_WriteRegister16(INA226_ADDRESS, REG_CALIBRATION, CALIBRATION_VALUE) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return SoftI2C_WriteRegister16(INA226_ADDRESS, REG_CONFIG, CONFIG_VALUE);
}

void INA226_Init(void)
{
    last_poll_ms = HAL_GetTick() - SAMPLE_INTERVAL_MS;
    last_valid_ms = 0U;
    voltage_mv = 0U;
    current_ma = 0;
    configured = 0U;
    sample_valid = 0U;
}

void INA226_Poll(void)
{
    uint32_t now = HAL_GetTick();
    uint16_t config;
    uint16_t calibration;
    uint16_t mask;
    uint16_t bus;
    uint16_t current;
    uint16_t shunt;

    if ((uint32_t)(now - last_poll_ms) < SAMPLE_INTERVAL_MS)
    {
        return;
    }
    last_poll_ms = now;
    if (configured == 0U)
    {
        sample_valid = 0U;
        configured = Configure() == HAL_OK ? 1U : 0U;
        /* First average takes 16 * (1.1 + 1.1) = 35.2 ms.
           Read it next period, after configuration and conversion-ready checks. */
        return;
    }

    if (Read(REG_CONFIG, &config) != HAL_OK || Read(REG_CALIBRATION, &calibration) != HAL_OK ||
        Read(REG_MASK, &mask) != HAL_OK || config != CONFIG_VALUE ||
        calibration != CALIBRATION_VALUE)
    {
        /* Detect power loss/reset as well as communication faults. */
        sample_valid = 0U;
        configured = 0U;
        return;
    }
    if ((mask & MASK_OVERFLOW) != 0U)
    {
        sample_valid = 0U;
        return;
    }
    if ((mask & MASK_READY) == 0U)
    {
        return; /* No new conversion: cached data expires after 500 ms. */
    }
    if (Read(REG_BUS, &bus) != HAL_OK || Read(REG_CURRENT, &current) != HAL_OK ||
        Read(REG_SHUNT, &shunt) != HAL_OK)
    {
        sample_valid = 0U;
        configured = 0U;
        return;
    }
    if (bus > 28800U || shunt == 0x7FFFU || shunt == 0x8000U)
    {
        /* Reject bus readings above 36 V and saturated shunt conversions. */
        sample_valid = 0U;
        return;
    }

    /* Bus LSB = 1.25 mV. Current LSB = 1 mA, signed two's complement.
       Positive current flows from VIN+ through R9 toward Type-C VBUS. */
    voltage_mv = ((uint32_t)bus * 5U + 2U) / 4U;
    current_ma = current <= 0x7FFFU ? (int32_t)current : (int32_t)current - 65536;
    last_valid_ms = HAL_GetTick();
    sample_valid = 1U;
}

static uint8_t SampleAvailable(void)
{
    return sample_valid != 0U &&
           (uint32_t)(HAL_GetTick() - last_valid_ms) <= SAMPLE_MAX_AGE_MS;
}

HAL_StatusTypeDef INA226_GetVoltageMv(uint32_t *millivolts)
{
    if (millivolts == NULL || SampleAvailable() == 0U)
    {
        return HAL_ERROR;
    }
    *millivolts = voltage_mv;
    return HAL_OK;
}

HAL_StatusTypeDef INA226_GetCurrentMa(int32_t *milliamps)
{
    if (milliamps == NULL || SampleAvailable() == 0U)
    {
        return HAL_ERROR;
    }
    *milliamps = current_ma;
    return HAL_OK;
}
