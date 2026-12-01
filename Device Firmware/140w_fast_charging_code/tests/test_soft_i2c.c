#include "soft_i2c.h"

#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

static GPIO_PinState master_scl = GPIO_PIN_SET;
static GPIO_PinState master_sda = GPIO_PIN_SET;
static uint8_t sda_inputs[128];
static size_t input_count;
static size_t input_index;
static uint8_t transmitted[16];
static uint8_t ninth_bits[16];
static size_t byte_count;
static uint8_t bit_count;
static uint8_t shifting;
static uint8_t active;
static unsigned int starts;
static unsigned int stops;
static unsigned int rising_edges;
static unsigned int release_after_edges;
static unsigned int block_scl_after_edges;
static uint8_t stuck_sda;
static uint8_t stuck_scl;
static unsigned int stretch_reads;
static uint32_t tick;

uint32_t HAL_GetTick(void)
{
    return tick++;
}

uint32_t HAL_RCC_GetHCLKFreq(void)
{
    return 8000000U;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    assert(port == GPIOA);
    if (pin == I2C_SDA_Pin)
    {
        if (master_scl == GPIO_PIN_SET && state != master_sda)
        {
            if (state == GPIO_PIN_RESET)
            {
                ++starts;
                active = 1U;
            }
            else
            {
                ++stops;
                active = 0U;
            }
            bit_count = 0U;
            shifting = 0U;
        }
        master_sda = state;
    }
    else
    {
        assert(pin == I2C_SCL_Pin);
        if (master_scl == GPIO_PIN_RESET && state == GPIO_PIN_SET && stuck_scl == 0U)
        {
            ++rising_edges;
            if (block_scl_after_edges != 0U && rising_edges >= block_scl_after_edges)
            {
                stuck_scl = 1U;
            }
            if (stuck_sda != 0U && release_after_edges != 0U && rising_edges >= release_after_edges)
            {
                stuck_sda = 0U;
            }
            if (active != 0U)
            {
                if (bit_count < 8U)
                {
                    shifting = (uint8_t)((shifting << 1) | (uint8_t)master_sda);
                }
                else
                {
                    assert(byte_count < sizeof(transmitted));
                    transmitted[byte_count] = shifting;
                    ninth_bits[byte_count++] = (uint8_t)master_sda;
                    shifting = 0U;
                }
                bit_count = (uint8_t)((bit_count + 1U) % 9U);
            }
        }
        master_scl = state;
    }
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    assert(port == GPIOA);
    if (pin == I2C_SCL_Pin)
    {
        if (stuck_scl != 0U) return GPIO_PIN_RESET;
        if (stretch_reads > 0U)
        {
            --stretch_reads;
            return GPIO_PIN_RESET;
        }
        return master_scl;
    }
    assert(pin == I2C_SDA_Pin);
    assert(master_sda == GPIO_PIN_SET); /* Slave bits must be sampled with SDA released. */
    if (stuck_sda != 0U) return GPIO_PIN_RESET;
    if (input_index < input_count) return (GPIO_PinState)sda_inputs[input_index++];
    return GPIO_PIN_SET;
}

static void ClearTrace(void)
{
    input_count = input_index = 0U;
    byte_count = 0U;
    bit_count = shifting = active = 0U;
    starts = stops = rising_edges = 0U;
    tick = 0U;
}

static void Reset(void)
{
    master_sda = master_scl = GPIO_PIN_SET;
    stuck_sda = stuck_scl = 0U;
    stretch_reads = release_after_edges = block_scl_after_edges = 0U;
    ClearTrace();
    assert(SoftI2C_Init() == HAL_OK);
    ClearTrace();
}

static void Input(uint8_t bit)
{
    assert(input_count < sizeof(sda_inputs));
    sda_inputs[input_count++] = bit;
}

static void InputByte(uint8_t byte)
{
    for (uint8_t mask = 0x80U; mask != 0U; mask >>= 1)
    {
        Input((byte & mask) != 0U ? 1U : 0U);
    }
}

static void ReadReply(uint16_t value)
{
    Input(1U); /* Bus free at START. */
    Input(0U); /* ACK: address + write. */
    Input(0U); /* ACK: register. */
    Input(1U); /* SDA released before repeated START. */
    Input(0U); /* ACK: address + read. */
    InputByte((uint8_t)(value >> 8));
    InputByte((uint8_t)value);
    Input(1U); /* SDA released after STOP. */
}

static void ExpectReleased(void)
{
    assert(master_sda == GPIO_PIN_SET && master_scl == GPIO_PIN_SET);
    assert(input_index == input_count);
}

static void TestTransfers(void)
{
    uint16_t value = 0U;
    const uint8_t expected_write[] = {0x80U, 0x05U, 0x04U, 0x00U};

    Reset();
    Input(1U);
    for (unsigned int i = 0U; i < 4U; ++i) Input(0U);
    Input(1U);
    assert(SoftI2C_WriteRegister16(0x40U, 0x05U, 0x0400U) == HAL_OK);
    assert(starts == 1U && stops == 1U && byte_count == 4U);
    assert(memcmp(transmitted, expected_write, sizeof(expected_write)) == 0);
    ExpectReleased();

    Reset();
    ReadReply(0x1234U);
    assert(SoftI2C_ReadRegister16(0x40U, 0x02U, &value) == HAL_OK && value == 0x1234U);
    assert(starts == 2U && stops == 1U && byte_count == 5U);
    assert(transmitted[0] == 0x80U && transmitted[1] == 0x02U && transmitted[2] == 0x81U);
    assert(ninth_bits[3] == 0U && ninth_bits[4] == 1U); /* ACK high byte, NACK low byte. */
    ExpectReleased();

    /* Check receive bit order, zero data and every possible 16-bit word. */
    for (uint32_t word = 0U; word <= 65535U; ++word)
    {
        Reset();
        ReadReply((uint16_t)word);
        assert(SoftI2C_ReadRegister16(0x40U, 0x04U, &value) == HAL_OK && value == word);
        ExpectReleased();
    }
}

static void TestNacks(void)
{
    for (unsigned int failed = 0U; failed < 4U; ++failed)
    {
        Reset();
        Input(1U);
        for (unsigned int i = 0U; i <= failed; ++i) Input(i == failed ? 1U : 0U);
        Input(1U);
        assert(SoftI2C_WriteRegister16(0x40U, 0x05U, 0x0400U) == HAL_ERROR);
        assert(stops == 1U && byte_count == failed + 1U);
        ExpectReleased();
    }
    for (unsigned int failed = 0U; failed < 3U; ++failed)
    {
        uint16_t value = 0xABCDU;
        Reset();
        Input(1U);
        for (unsigned int i = 0U; i <= failed; ++i)
        {
            if (i == 2U) Input(1U); /* Repeated START. */
            Input(i == failed ? 1U : 0U);
        }
        Input(1U);
        assert(SoftI2C_ReadRegister16(0x40U, 0x02U, &value) == HAL_ERROR);
        assert(value == 0xABCDU && stops == 1U);
        ExpectReleased();
    }
}

static void TestRecovery(void)
{
    Reset();
    stuck_sda = 1U;
    release_after_edges = 3U;
    assert(SoftI2C_Init() == HAL_OK && stuck_sda == 0U);
    assert(rising_edges == 4U); /* Three recovery clocks followed by STOP. */
    ExpectReleased();

    Reset();
    stuck_sda = 1U;
    assert(SoftI2C_Init() == HAL_ERROR);
    assert(rising_edges == 10U); /* Nine recovery clocks and the attempted STOP. */
    ExpectReleased();

    Reset();
    stuck_scl = 1U;
    assert(SoftI2C_Init() == HAL_TIMEOUT && tick < 10U);
    ExpectReleased();

    Reset();
    uint16_t value = 0xABCDU;
    stuck_scl = 1U;
    assert(SoftI2C_ReadRegister16(0x40U, 0x02U, &value) == HAL_TIMEOUT);
    assert(value == 0xABCDU && tick < 15U);
    ExpectReleased();
    stuck_scl = 0U;
    assert(SoftI2C_Init() == HAL_OK);
    ClearTrace();
    ReadReply(0x1234U);
    stretch_reads = 1U; /* A short clock stretch must be accepted. */
    assert(SoftI2C_ReadRegister16(0x40U, 0x02U, &value) == HAL_OK && value == 0x1234U);
    ExpectReleased();

    /* Fail during address bits, ACK, repeated START and both receive bytes. */
    const unsigned int fault_edges[] = {3U, 10U, 20U, 23U, 30U, 39U, 47U};
    for (size_t i = 0U; i < sizeof(fault_edges) / sizeof(fault_edges[0]); ++i)
    {
        Reset();
        ReadReply(0x1234U);
        block_scl_after_edges = fault_edges[i];
        value = 0xABCDU;
        assert(SoftI2C_ReadRegister16(0x40U, 0x02U, &value) == HAL_TIMEOUT);
        assert(value == 0xABCDU);
        assert(master_sda == GPIO_PIN_SET && master_scl == GPIO_PIN_SET);
    }
}

static void TestArguments(void)
{
    uint16_t value = 0U;
    Reset();
    assert(SoftI2C_ReadRegister16(0x80U, 0U, &value) == HAL_ERROR);
    assert(SoftI2C_ReadRegister16(0x40U, 0U, NULL) == HAL_ERROR);
    assert(SoftI2C_WriteRegister16(0x80U, 0U, 0U) == HAL_ERROR);
    assert(starts == 0U && stops == 0U);
}

int main(void)
{
    TestTransfers();
    TestNacks();
    TestRecovery();
    TestArguments();
    puts("PASS: software I2C byte order, repeated START, ACK/NACK, timeout and bus recovery");
    return 0;
}
