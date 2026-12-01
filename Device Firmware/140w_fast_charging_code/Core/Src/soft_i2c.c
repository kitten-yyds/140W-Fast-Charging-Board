#include "soft_i2c.h"

#include <stddef.h>

#define SCL_TIMEOUT_MS 2U

static uint32_t delay_cycles;

static void Delay(void)
{
    /* At least 5 us per phase. Loop and HAL overhead slow the clock further.
       Interrupts stay enabled: preemption can lengthen a phase safely. */
    for (uint32_t i = delay_cycles; i > 0U; --i)
    {
        __NOP();
    }
}

static void Sda(GPIO_PinState state)
{
    HAL_GPIO_WritePin(I2C_SDA_GPIO_Port, I2C_SDA_Pin, state);
}

static void SclLow(void)
{
    HAL_GPIO_WritePin(I2C_SCL_GPIO_Port, I2C_SCL_Pin, GPIO_PIN_RESET);
}

static HAL_StatusTypeDef SclHigh(void)
{
    uint32_t start = HAL_GetTick();

    HAL_GPIO_WritePin(I2C_SCL_GPIO_Port, I2C_SCL_Pin, GPIO_PIN_SET);
    while (HAL_GPIO_ReadPin(I2C_SCL_GPIO_Port, I2C_SCL_Pin) == GPIO_PIN_RESET)
    {
        if ((uint32_t)(HAL_GetTick() - start) >= SCL_TIMEOUT_MS)
        {
            return HAL_TIMEOUT;
        }
    }
    Delay();
    return HAL_OK;
}

static HAL_StatusTypeDef Stop(void)
{
    HAL_StatusTypeDef status;

    SclLow();
    Sda(GPIO_PIN_RESET);
    Delay();
    status = SclHigh();
    Sda(GPIO_PIN_SET);
    Delay();
    if (status == HAL_OK &&
        HAL_GPIO_ReadPin(I2C_SDA_GPIO_Port, I2C_SDA_Pin) == GPIO_PIN_RESET)
    {
        return HAL_ERROR;
    }
    return status;
}

static HAL_StatusTypeDef Start(void)
{
    HAL_StatusTypeDef status;

    Sda(GPIO_PIN_SET);
    Delay();
    status = SclHigh();
    if (status != HAL_OK)
    {
        return status;
    }
    if (HAL_GPIO_ReadPin(I2C_SDA_GPIO_Port, I2C_SDA_Pin) == GPIO_PIN_RESET)
    {
        return HAL_ERROR;
    }
    Sda(GPIO_PIN_RESET);
    Delay();
    SclLow();
    return HAL_OK;
}

static HAL_StatusTypeDef WriteByte(uint8_t byte)
{
    HAL_StatusTypeDef status;
    GPIO_PinState ack;

    for (uint8_t i = 0U; i < 8U; ++i)
    {
        Sda((byte & 0x80U) != 0U ? GPIO_PIN_SET : GPIO_PIN_RESET);
        Delay();
        status = SclHigh();
        if (status != HAL_OK)
        {
            return status;
        }
        SclLow();
        byte <<= 1;
    }

    Sda(GPIO_PIN_SET);
    Delay();
    status = SclHigh();
    if (status != HAL_OK)
    {
        return status;
    }
    ack = HAL_GPIO_ReadPin(I2C_SDA_GPIO_Port, I2C_SDA_Pin);
    SclLow();
    return ack == GPIO_PIN_RESET ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef ReadByte(uint8_t *byte, uint8_t ack)
{
    HAL_StatusTypeDef status;
    uint8_t result = 0U;

    Sda(GPIO_PIN_SET);
    for (uint8_t i = 0U; i < 8U; ++i)
    {
        Delay();
        status = SclHigh();
        if (status != HAL_OK)
        {
            return status;
        }
        result = (uint8_t)((result << 1) |
                 (HAL_GPIO_ReadPin(I2C_SDA_GPIO_Port, I2C_SDA_Pin) == GPIO_PIN_SET ? 1U : 0U));
        SclLow();
    }

    Sda(ack != 0U ? GPIO_PIN_RESET : GPIO_PIN_SET);
    Delay();
    status = SclHigh();
    SclLow();
    Sda(GPIO_PIN_SET);
    *byte = result;
    return status;
}

HAL_StatusTypeDef SoftI2C_Init(void)
{
    HAL_StatusTypeDef status;

    delay_cycles = ((HAL_RCC_GetHCLKFreq() + 999999U) / 1000000U) * 5U;
    Sda(GPIO_PIN_SET);
    status = SclHigh();
    if (status != HAL_OK)
    {
        return status;
    }
    /* Release a slave that was interrupted part-way through a byte/ACK. */
    for (uint8_t i = 0U; i < 9U &&
         HAL_GPIO_ReadPin(I2C_SDA_GPIO_Port, I2C_SDA_Pin) == GPIO_PIN_RESET; ++i)
    {
        SclLow();
        Delay();
        status = SclHigh();
        if (status != HAL_OK)
        {
            Sda(GPIO_PIN_SET);
            return status;
        }
    }
    return Stop();
}

HAL_StatusTypeDef SoftI2C_WriteRegister16(uint8_t address, uint8_t reg, uint16_t value)
{
    HAL_StatusTypeDef status;
    HAL_StatusTypeDef stop_status;

    if (address > 0x7FU || delay_cycles == 0U)
    {
        return HAL_ERROR;
    }
    status = Start();
    if (status == HAL_OK) status = WriteByte((uint8_t)(address << 1));
    if (status == HAL_OK) status = WriteByte(reg);
    if (status == HAL_OK) status = WriteByte((uint8_t)(value >> 8));
    if (status == HAL_OK) status = WriteByte((uint8_t)value);
    stop_status = Stop();
    return status == HAL_OK ? stop_status : status;
}

HAL_StatusTypeDef SoftI2C_ReadRegister16(uint8_t address, uint8_t reg, uint16_t *value)
{
    HAL_StatusTypeDef status;
    HAL_StatusTypeDef stop_status;
    uint8_t high = 0U;
    uint8_t low = 0U;

    if (address > 0x7FU || value == NULL || delay_cycles == 0U)
    {
        return HAL_ERROR;
    }
    status = Start();
    if (status == HAL_OK) status = WriteByte((uint8_t)(address << 1));
    if (status == HAL_OK) status = WriteByte(reg);
    if (status == HAL_OK) status = Start(); /* Repeated START, no intervening STOP. */
    if (status == HAL_OK) status = WriteByte((uint8_t)((address << 1) | 1U));
    if (status == HAL_OK) status = ReadByte(&high, 1U);
    if (status == HAL_OK) status = ReadByte(&low, 0U); /* NACK the last byte. */
    stop_status = Stop();
    if (status != HAL_OK)
    {
        return status;
    }
    if (stop_status == HAL_OK)
    {
        *value = (uint16_t)(((uint16_t)high << 8) | low);
    }
    return stop_status;
}
