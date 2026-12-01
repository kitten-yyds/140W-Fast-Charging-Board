#include "protocol.h"
#include "fan.h"
#include "temperature.h"
#include "mock_adc.h"
#include "ina226.h"
#include "mock_ina_bus.h"
#include "tim.h"
#include "usart.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart1;
static TIM_TypeDef timer_registers;
TIM_HandleTypeDef htim14 = {&timer_registers};
static uint8_t *armed_rx;
static uint32_t interrupt_mask;
static unsigned int abort_count;
static char output[2048];
static size_t output_length;
static const char *receive_during_tx;

uint32_t __get_PRIMASK(void)
{
    return interrupt_mask;
}

void __disable_irq(void)
{
    interrupt_mask = 1U;
}

void __set_PRIMASK(uint32_t primask)
{
    interrupt_mask = primask;
}

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data,
                                     uint16_t size)
{
    assert(uart == &huart1 && size == 1U && data != NULL);
    assert(armed_rx == NULL);
    uart->ErrorCode = HAL_UART_ERROR_NONE;
    armed_rx = data;
    return HAL_OK;
}

static void ReceiveBytes(const void *data, size_t size)
{
    const uint8_t *bytes = data;

    for (size_t i = 0; i < size; ++i)
    {
        assert(interrupt_mask == 0U && armed_rx != NULL);
        *armed_rx = bytes[i];
        armed_rx = NULL;
        HAL_UART_RxCpltCallback(&huart1);
        assert(armed_rx != NULL);
    }
}

static void Receive(const char *text)
{
    ReceiveBytes(text, strlen(text));
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, const uint8_t *data,
                                   uint16_t size, uint32_t timeout)
{
    assert(uart == &huart1 && interrupt_mask == 0U);
    assert(timeout >= size * 10000U / 9600U);
    assert(output_length + size < sizeof(output));
    memcpy(output + output_length, data, size);
    output_length += size;
    output[output_length] = '\0';
    if (receive_during_tx != NULL)
    {
        const char *text = receive_during_tx;
        receive_during_tx = NULL;
        Receive(text);
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{
    assert(uart == &huart1);
    armed_rx = NULL;
    ++abort_count;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    assert(timer == &htim14 && channel == TIM_CHANNEL_1);
    return HAL_OK;
}

static void ExpectOutput(const char *expected)
{
    if (strcmp(output, expected) != 0)
    {
        fprintf(stderr, "Expected: [%s]\nReceived: [%s]\n", expected, output);
        assert(0);
    }
    assert(interrupt_mask == 0U);
    output_length = 0U;
    output[0] = '\0';
}

static void Reset(void)
{
    memset(&timer_registers, 0, sizeof(timer_registers));
    timer_registers.ARR = 65535U;
    huart1.ErrorCode = HAL_UART_ERROR_NONE;
    armed_rx = NULL;
    interrupt_mask = 0U;
    abort_count = 0U;
    output_length = 0U;
    output[0] = '\0';
    receive_during_tx = NULL;
    MockAdc_Reset();
    Temperature_Init();
    MockInaBus_Reset();
    INA226_Init();
    assert(Fan_Init() == HAL_OK);
    assert(Fan_IsAuto() != 0U && Fan_GetPercent() == 100U);
    /* Keep existing parser/PWM tests at a valid cool temperature after the
       startup hold. Dedicated fan tests cover the exact control boundaries. */
    MockAdc_SetSum(3079U * 16U);
    Temperature_Poll();
    Fan_Poll();
    for (unsigned int i = 0U; i < 50U; ++i)
    {
        mock_adc.tick += 100U;
        Temperature_Poll();
        Fan_Poll();
    }
    assert(Fan_GetPercent() == 0U);
    assert(Protocol_Init() == HAL_OK);
}

static void TestCommands(void)
{
    Reset();
    Receive("get command\n");
    Protocol_Poll();
    ExpectOutput("ok commands:\r\nget voltage\r\nget current\r\n"
                 "get fan\r\nget temp\r\nset fan <0-100>\r\nset fan auto\r\n");

    Receive("get voltage\nget current\nget temp\nget fan\n");
    Protocol_Poll();
    ExpectOutput("err\r\nerr\r\nok temp 25.0\r\nok fan 0\r\n");

    /* Every allowed setting must round-trip and produce a valid timer output. */
    for (unsigned int i = 0; i <= 100U; ++i)
    {
        char command[32];
        char expected[40];
        snprintf(command, sizeof(command), "set fan %u\nget fan\n", i);
        snprintf(expected, sizeof(expected), "ok fan %u\r\nok fan %u\r\n", i, i);
        Receive(command);
        Protocol_Poll();
        ExpectOutput(expected);
        assert(timer_registers.ARR == 65535U);
        assert(timer_registers.CCR1 <= 65535U);
        if (i == 0U || i == 100U)
        {
            assert((timer_registers.CCMR1 & TIM_CCMR1_OC1M) ==
                   (i == 0U ? TIM_OCMODE_FORCED_INACTIVE : TIM_OCMODE_FORCED_ACTIVE));
        }
        else
        {
            assert((timer_registers.CCMR1 & TIM_CCMR1_OC1M) == TIM_OCMODE_PWM1);
            assert(timer_registers.CCR1 == 65536U * i / 100U);
        }
    }
    Receive("set fan 10\n"); /* Also restore PWM after 100% forced output. */
    Protocol_Poll();
    ExpectOutput("ok fan 10\r\n");
    assert((timer_registers.CCMR1 & TIM_CCMR1_OC1M) == TIM_OCMODE_PWM1);
}

static void TestFraming(void)
{
    Reset();
    Receive("set f");
    Protocol_Poll();
    ExpectOutput("");
    Receive("an 25\r");
    Protocol_Poll();
    ExpectOutput("");
    Receive("\nget fan\n\n\r\n \t\n");
    Protocol_Poll();
    ExpectOutput("ok fan 25\r\nok fan 25\r\n");

    Receive(" \tset\t fan   0050 \t\r\n");
    Protocol_Poll();
    ExpectOutput("ok fan 50\r\n");

    receive_during_tx = "get fan\n";
    Receive("get command\n");
    Protocol_Poll();
    ExpectOutput("ok commands:\r\nget voltage\r\nget current\r\n"
                 "get fan\r\nget temp\r\nset fan <0-100>\r\nset fan auto\r\nok fan 50\r\n");
}

static void TestInvalidInput(void)
{
    static const char *invalid[] = {
        "get", "get unknown", "GET fan", "get fan extra", "set fan",
        "set fan -1", "set fan +1", "set fan 101", "set fan abc",
        "set fan 1.0", "set fan 50abc", "set fan 50 extra", "set temp 50",
        "set fan 4294967296", "set fan 999999999999999999999999999999999999",
        "set f\ran 100", "get fan\r\r",
        "set fan auto extra", "set fan AUTO", "set fan automatic"
    };

    Reset();
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
    {
        Receive(invalid[i]);
        Receive("\n");
        Protocol_Poll();
        ExpectOutput("err\r\n");
        assert(Fan_GetPercent() == 0U);
    }

    {
        const uint8_t nul[] = "set fan 10\0get fan\n";
        const uint8_t high_byte[] = {'s', 'e', 't', ' ', 'f', 'a', 'n', ' ', '5', 0xFF, '\n'};
        ReceiveBytes(nul, sizeof(nul) - 1U);
        ReceiveBytes(high_byte, sizeof(high_byte));
        Protocol_Poll();
        ExpectOutput("err\r\nerr\r\n");
        assert(Fan_GetPercent() == 0U);
    }

    /* A valid-looking suffix of an oversized line must never execute. */
    for (unsigned int i = 0; i < 80U; ++i)
    {
        Receive("x");
        Protocol_Poll();
    }
    Receive("set fan 100\nget fan\n");
    Protocol_Poll();
    ExpectOutput("err\r\nok fan 0\r\n");
}

static void TestReceiveFaults(void)
{
    Reset();
    Receive("set fan ");
    for (unsigned int i = 0; i < 300U; ++i)
    {
        Receive("0"); /* Overflow the RX ring while the main loop is busy. */
    }
    Protocol_Poll();
    ExpectOutput("");
    Receive("100\nget fan\n");
    Protocol_Poll();
    ExpectOutput("err\r\nok fan 0\r\n");

    /* HAL may call RX completion with an error before invoking ErrorCallback. */
    Receive("set fan ");
    huart1.ErrorCode = HAL_UART_ERROR_ORE;
    *armed_rx = '1';
    armed_rx = NULL;
    HAL_UART_RxCpltCallback(&huart1);
    assert(huart1.ErrorCode == HAL_UART_ERROR_ORE && armed_rx == NULL);
    HAL_UART_ErrorCallback(&huart1);
    assert(armed_rx != NULL && huart1.ErrorCode == HAL_UART_ERROR_NONE);
    Receive("00\nget fan\n");
    Protocol_Poll();
    ExpectOutput("err\r\nok fan 0\r\n");

    Receive("set fan ");
    huart1.ErrorCode = HAL_UART_ERROR_FE;
    HAL_UART_ErrorCallback(&huart1);
    Receive("100\nset fan 20\n");
    Protocol_Poll();
    ExpectOutput("err\r\nok fan 20\r\n");
    assert(abort_count == 2U);
}

static void TestTemperature(void)
{
    static const struct
    {
        uint32_t sum;
        const char *reply;
    } cases[] = {
        {3079U * 16U, "ok temp 25.0\r\n"},
        {49263U, "ok temp 25.0\r\n"},
        {60951U, "ok temp -5.0\r\n"},
        {59664U, "ok temp 0.0\r\n"},
        {59692U, "ok temp -0.1\r\n"},
        {38755U, "ok temp 42.6\r\n"},
        {11432U, "ok temp 100.0\r\n"},
        {6426U, "ok temp 125.0\r\n"},
        {64986U, "ok temp -40.0\r\n"}
    };

    Reset();
    Temperature_Init(); /* Explicitly query before the first valid conversion. */
    Receive("get temp\n");
    Protocol_Poll();
    ExpectOutput("err\r\n");
    for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        MockAdc_SetSum(cases[i].sum);
        mock_adc.tick += 100U;
        Temperature_Poll();
        Receive("get temp\r\n");
        Protocol_Poll();
        ExpectOutput(cases[i].reply);
    }
    mock_adc.tick += 501U;
    Receive("get temp\n");
    Protocol_Poll();
    ExpectOutput("err\r\n");

    MockAdc_SetSum(4095U * 16U);
    Temperature_Poll();
    Receive("get temp\nget fan\n");
    Protocol_Poll();
    ExpectOutput("err\r\nok fan 100\r\n");

    MockAdc_SetSum(3079U * 16U);
    mock_adc.tick += 100U;
    Temperature_Poll();
    Receive("get temp extra\nget temp\n");
    Protocol_Poll();
    ExpectOutput("err\r\nok temp 25.0\r\n");
}

static void TestElectricalMeasurements(void)
{
    Reset();
    Receive("get voltage\nget current\n");
    Protocol_Poll();
    ExpectOutput("err\r\nerr\r\n");
    INA226_Poll();
    MockInaBus_SetMeasurement(16000U, 7000);
    mock_adc.tick += 100U;
    INA226_Poll();
    Receive("get voltage\r\nget current\n");
    Protocol_Poll();
    ExpectOutput("ok voltage 20.000\r\nok current 3.500\r\n");

    MockInaBus_SetMeasurement(22400U, 10000);
    mock_adc.tick += 100U;
    INA226_Poll();
    Receive("get voltage\nget current\n");
    Protocol_Poll();
    ExpectOutput("ok voltage 28.000\r\nok current 5.000\r\n");

    MockInaBus_SetMeasurement(1U, -2);
    mock_adc.tick += 100U;
    INA226_Poll();
    Receive("get voltage\nget current\n");
    Protocol_Poll();
    ExpectOutput("ok voltage 0.001\r\nok current -0.001\r\n");

    MockInaBus_SetMeasurement(0U, 0);
    mock_adc.tick += 100U;
    INA226_Poll();
    Receive("get voltage\nget current\n");
    Protocol_Poll();
    ExpectOutput("ok voltage 0.000\r\nok current 0.000\r\n");
    mock_adc.tick += 501U;
    Receive("get voltage\nget current\n");
    Protocol_Poll();
    ExpectOutput("err\r\nerr\r\n");

    MockInaBus_SetMeasurement(16000U, 7000);
    INA226_Poll();
    mock_ina_bus.transfer_result = HAL_ERROR;
    mock_adc.tick += 100U;
    INA226_Poll();
    Receive("get voltage\nget current\nget fan\n");
    Protocol_Poll();
    ExpectOutput("err\r\nerr\r\nok fan 100\r\n");
}

static void TestFanModeProtocol(void)
{
    Reset();
    Receive("set fan 50\nset fan auto\nget fan\n");
    Protocol_Poll();
    ExpectOutput("ok fan 50\r\nok fan auto\r\nok fan 0\r\n");
    assert(Fan_IsAuto() != 0U);
    Receive("set fan auto extra\n");
    Protocol_Poll();
    ExpectOutput("err\r\n");
    assert(Fan_IsAuto() != 0U);

    MockAdc_SetSum(22788U); /* 70 C. Manual control cannot suppress full speed. */
    mock_adc.tick += 100U;
    Temperature_Poll();
    Fan_Poll();
    Receive("set fan 0\nget fan\nset fan auto\nget fan\n");
    Protocol_Poll();
    ExpectOutput("ok fan 100\r\nok fan 100\r\nok fan auto\r\nok fan 100\r\n");

    MockAdc_SetSum(3079U * 16U);
    mock_adc.tick += 100U;
    Temperature_Poll();
    Fan_Poll();
    for (unsigned int i = 0U; i < 50U; ++i)
    {
        mock_adc.tick += 100U;
        Temperature_Poll();
        Fan_Poll();
    }
    Receive("get fan\n");
    Protocol_Poll();
    ExpectOutput("ok fan 0\r\n");
    mock_adc.tick += 501U; /* Stale temperature must force full speed on query. */
    Receive("get temp\nget fan\nset fan 0\n");
    Protocol_Poll();
    ExpectOutput("err\r\nok fan 100\r\nok fan 100\r\n");
}

int main(void)
{
    TestCommands();
    TestFraming();
    TestInvalidInput();
    TestReceiveFaults();
    TestTemperature();
    TestElectricalMeasurements();
    TestFanModeProtocol();
    puts("PASS: commands, PWM endpoints, framing, invalid input and RX recovery");
    return 0;
}
