#include "mock_ina_bus.h"
#include "soft_i2c.h"

#include <assert.h>
#include <string.h>

MockInaBusState mock_ina_bus;

void MockInaBus_Reset(void)
{
    memset(&mock_ina_bus, 0, sizeof(mock_ina_bus));
    mock_ina_bus.regs[0x00] = 0x4127U;
    mock_ina_bus.regs[0xFE] = 0x5449U;
    mock_ina_bus.regs[0xFF] = 0x2260U;
    mock_ina_bus.fail_reg = -1;
}

void MockInaBus_SetMeasurement(uint16_t bus_raw, int16_t shunt_raw)
{
    /* Independent device model: Current = Shunt * CAL / 2048.
       Shunt voltage LSB = 2.5 uV, R9 = 5 milliohm. */
    mock_ina_bus.regs[0x01] = (uint16_t)shunt_raw;
    mock_ina_bus.regs[0x02] = bus_raw;
    mock_ina_bus.regs[0x04] = (uint16_t)((int32_t)shunt_raw *
                                       mock_ina_bus.regs[0x05] / 2048);
    mock_ina_bus.regs[0x06] |= 0x0008U;
}

HAL_StatusTypeDef SoftI2C_Init(void)
{
    ++mock_ina_bus.init_calls;
    return mock_ina_bus.init_result;
}

HAL_StatusTypeDef SoftI2C_WriteRegister16(uint8_t address, uint8_t reg, uint16_t value)
{
    assert(address == 0x40U);
    ++mock_ina_bus.write_calls;
    if (mock_ina_bus.transfer_result != HAL_OK || mock_ina_bus.fail_reg == reg)
    {
        return HAL_ERROR;
    }
    assert(reg == 0x00U || reg == 0x05U);
    mock_ina_bus.regs[reg] = value;
    if (reg == 0x00U)
    {
        mock_ina_bus.regs[0x06] &= (uint16_t)~0x0008U;
    }
    return HAL_OK;
}

HAL_StatusTypeDef SoftI2C_ReadRegister16(uint8_t address, uint8_t reg, uint16_t *value)
{
    assert(address == 0x40U && value != NULL);
    ++mock_ina_bus.read_calls;
    if (mock_ina_bus.transfer_result != HAL_OK || mock_ina_bus.fail_reg == reg)
    {
        return HAL_ERROR;
    }
    *value = mock_ina_bus.regs[reg];
    if (reg == 0x06U)
    {
        mock_ina_bus.regs[reg] &= (uint16_t)~0x0008U;
    }
    return HAL_OK;
}
