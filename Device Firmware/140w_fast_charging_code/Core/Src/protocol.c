#include "protocol.h"
#include "fan.h"
#include "ina226.h"
#include "temperature.h"
#include "usart.h"

#include <stddef.h>
#include <string.h>

#define RX_BUFFER_SIZE 256U
#define LINE_BUFFER_SIZE 64U
#define TX_TIMEOUT_MS 250U

static uint8_t rx_byte;
static volatile uint8_t rx_buffer[RX_BUFFER_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile uint8_t rx_fault;
static char line_buffer[LINE_BUFFER_SIZE];
static uint16_t line_length;
static uint8_t line_invalid;

static void SendText(const char *text)
{
    /* Only called in the main loop. RX interrupts remain enabled during TX. */
    (void)HAL_UART_Transmit(&huart1, (const uint8_t *)text,
                           (uint16_t)strlen(text), TX_TIMEOUT_MS);
}

static void ReplyFan(void)
{
    char reply[13] = "ok fan ";
    uint8_t percent = Fan_GetPercent();
    uint8_t length = 7U;

    if (percent == 100U)
    {
        reply[length++] = '1';
        reply[length++] = '0';
        reply[length++] = '0';
    }
    else
    {
        if (percent >= 10U)
        {
            reply[length++] = (char)('0' + percent / 10U);
        }
        reply[length++] = (char)('0' + percent % 10U);
    }
    reply[length++] = '\r';
    reply[length++] = '\n';
    reply[length] = '\0';
    SendText(reply);
}

static void ReplyTemperature(void)
{
    int16_t temperature;
    char reply[17] = "ok temp ";
    uint8_t length = 8U;
    uint16_t magnitude;
    uint16_t whole;

    if (Temperature_GetDeciC(&temperature) != HAL_OK)
    {
        SendText("err\r\n");
        return;
    }
    if (temperature < 0)
    {
        reply[length++] = '-';
    }
    magnitude = (uint16_t)(temperature < 0 ? -temperature : temperature);
    whole = magnitude / 10U;
    if (whole >= 100U)
    {
        reply[length++] = (char)('0' + whole / 100U);
    }
    if (whole >= 10U)
    {
        reply[length++] = (char)('0' + (whole / 10U) % 10U);
    }
    reply[length++] = (char)('0' + whole % 10U);
    reply[length++] = '.';
    reply[length++] = (char)('0' + magnitude % 10U);
    reply[length++] = '\r';
    reply[length++] = '\n';
    reply[length] = '\0';
    SendText(reply);
}

static void ReplyMilli(const char *name, int32_t value)
{
    char reply[32] = "ok ";
    char digits[10];
    uint8_t length = 3U;
    uint8_t count = 0U;
    uint32_t magnitude = value < 0 ? 0U - (uint32_t)value : (uint32_t)value;
    uint32_t whole = magnitude / 1000U;

    while (*name != '\0') reply[length++] = *name++;
    reply[length++] = ' ';
    if (value < 0) reply[length++] = '-';
    do
    {
        digits[count++] = (char)('0' + whole % 10U);
        whole /= 10U;
    } while (whole != 0U);
    while (count > 0U) reply[length++] = digits[--count];
    reply[length++] = '.';
    reply[length++] = (char)('0' + (magnitude / 100U) % 10U);
    reply[length++] = (char)('0' + (magnitude / 10U) % 10U);
    reply[length++] = (char)('0' + magnitude % 10U);
    reply[length++] = '\r';
    reply[length++] = '\n';
    reply[length] = '\0';
    SendText(reply);
}

static char *NextToken(char **cursor)
{
    char *token;

    while (**cursor == ' ' || **cursor == '\t')
    {
        ++(*cursor);
    }
    if (**cursor == '\0')
    {
        return NULL;
    }

    token = *cursor;
    while (**cursor != '\0' && **cursor != ' ' && **cursor != '\t')
    {
        ++(*cursor);
    }
    if (**cursor != '\0')
    {
        *(*cursor)++ = '\0';
    }
    return token;
}

static uint8_t ParsePercent(const char *text, uint8_t *percent)
{
    uint32_t value = 0U;

    if (*text == '\0')
    {
        return 0U;
    }
    while (*text != '\0')
    {
        if (*text < '0' || *text > '9')
        {
            return 0U;
        }
        value = value * 10U + (uint32_t)(*text++ - '0');
        /* Check every digit, before a long input could overflow value. */
        if (value > 100U)
        {
            return 0U;
        }
    }
    *percent = (uint8_t)value;
    return 1U;
}

static void HandleLine(char *line)
{
    char *cursor = line;
    char *verb = NextToken(&cursor);
    char *name = NextToken(&cursor);
    char *value = NextToken(&cursor);
    uint8_t percent;

    if (verb == NULL)
    {
        return; /* Ignore empty lines, including a terminal's extra Enter. */
    }
    if (name == NULL || NextToken(&cursor) != NULL)
    {
        SendText("err\r\n");
        return;
    }

    if (strcmp(verb, "get") == 0 && value == NULL)
    {
        if (strcmp(name, "command") == 0)
        {
            SendText("ok commands:\r\n"
                     "get voltage\r\n"
                     "get current\r\n"
                     "get fan\r\n"
                     "get temp\r\n"
                     "set fan <0-100>\r\n"
                     "set fan auto\r\n");
            return;
        }
        if (strcmp(name, "fan") == 0)
        {
            Fan_Poll();
            ReplyFan();
            return;
        }
        if (strcmp(name, "temp") == 0)
        {
            ReplyTemperature();
            return;
        }
        if (strcmp(name, "voltage") == 0)
        {
            uint32_t millivolts;
            if (INA226_GetVoltageMv(&millivolts) == HAL_OK)
            {
                ReplyMilli("voltage", (int32_t)millivolts);
                return;
            }
        }
        if (strcmp(name, "current") == 0)
        {
            int32_t milliamps;
            if (INA226_GetCurrentMa(&milliamps) == HAL_OK)
            {
                ReplyMilli("current", milliamps);
                return;
            }
        }
    }
    else if (strcmp(verb, "set") == 0 && strcmp(name, "fan") == 0 && value != NULL)
    {
        if (strcmp(value, "auto") == 0)
        {
            Fan_SetAuto();
            SendText("ok fan auto\r\n");
            return;
        }
        if (ParsePercent(value, &percent) != 0U && Fan_SetPercent(percent) == HAL_OK)
        {
            ReplyFan();
            return;
        }
    }
    SendText("err\r\n");
}

static void ProcessByte(uint8_t byte)
{
    if (byte == '\n')
    {
        if (line_invalid != 0U)
        {
            SendText("err\r\n");
        }
        else
        {
            if (line_length > 0U && line_buffer[line_length - 1U] == '\r')
            {
                --line_length;
            }
            line_buffer[line_length] = '\0';
            HandleLine(line_buffer);
        }
        line_length = 0U;
        line_invalid = 0U;
        return;
    }

    if (line_invalid != 0U)
    {
        return;
    }
    if ((byte < 32U && byte != '\t' && byte != '\r') || byte > 126U ||
        line_length >= LINE_BUFFER_SIZE - 1U)
    {
        /* Discard the whole malformed line, never execute a truncated suffix. */
        line_invalid = 1U;
        return;
    }
    line_buffer[line_length++] = (char)byte;
}

HAL_StatusTypeDef Protocol_Init(void)
{
    rx_head = 0U;
    rx_tail = 0U;
    rx_fault = 0U;
    line_length = 0U;
    line_invalid = 0U;
    return HAL_UART_Receive_IT(&huart1, &rx_byte, 1U);
}

void Protocol_Poll(void)
{
    uint8_t byte;

    for (;;)
    {
        uint32_t primask = __get_PRIMASK();

        __disable_irq();
        if (rx_fault != 0U)
        {
            /* Data was lost or corrupted: flush it and resync at the next LF.
               The discarded line gets one err when that LF is received. */
            rx_tail = rx_head;
            rx_fault = 0U;
            line_length = 0U;
            line_invalid = 1U;
        }
        if (rx_tail == rx_head)
        {
            __set_PRIMASK(primask);
            return;
        }
        byte = rx_buffer[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % RX_BUFFER_SIZE);
        __set_PRIMASK(primask);

        ProcessByte(byte);
    }
}

static void QueueRxByte(uint8_t byte)
{
    uint16_t next;

    if (rx_fault != 0U)
    {
        return;
    }
    next = (uint16_t)((rx_head + 1U) % RX_BUFFER_SIZE);
    if (next == rx_tail)
    {
        rx_fault = 1U;
    }
    else
    {
        rx_buffer[rx_head] = byte;
        rx_head = next;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1)
    {
        return;
    }
    if (huart->ErrorCode != HAL_UART_ERROR_NONE)
    {
        /* Let the HAL error callback mark the line and restart RX.
           Rearming here would clear ErrorCode before HAL handles the error. */
        return;
    }
    QueueRxByte(rx_byte);
    (void)HAL_UART_Receive_IT(huart, &rx_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        /* NUL marks the current line invalid without losing queued delimiters. */
        QueueRxByte(0U);
        /* RX uses no DMA, so abort is immediate and leaves TX untouched. */
        (void)HAL_UART_AbortReceive(huart);
        (void)HAL_UART_Receive_IT(huart, &rx_byte, 1U);
    }
}
