#ifndef TEST_STM32F0XX_HAL_H
#define TEST_STM32F0XX_HAL_H

#include <stdint.h>

typedef enum
{
    HAL_OK,
    HAL_ERROR,
    HAL_BUSY,
    HAL_TIMEOUT
} HAL_StatusTypeDef;

typedef struct
{
    uint32_t ErrorCode;
} UART_HandleTypeDef;

typedef struct
{
    uint32_t unused;
} ADC_HandleTypeDef;

typedef struct
{
    uint32_t unused;
} GPIO_TypeDef;

typedef enum
{
    GPIO_PIN_RESET,
    GPIO_PIN_SET
} GPIO_PinState;

#define GPIOA ((GPIO_TypeDef *)0x48000000U)
#define GPIO_PIN_6 0x0040U
#define GPIO_PIN_7 0x0080U

typedef struct
{
    uint32_t ARR;
    uint32_t CCR1;
    uint32_t CCMR1;
    uint32_t EGR;
} TIM_TypeDef;

typedef struct
{
    TIM_TypeDef *Instance;
} TIM_HandleTypeDef;

#define HAL_UART_ERROR_NONE 0U
#define HAL_UART_ERROR_FE 4U
#define HAL_UART_ERROR_ORE 8U
#define TIM_CHANNEL_1 0U
#define TIM_CCMR1_OC1M 0x70U
#define TIM_OCMODE_PWM1 0x60U
#define TIM_OCMODE_FORCED_ACTIVE 0x50U
#define TIM_OCMODE_FORCED_INACTIVE 0x40U
#define TIM_EGR_UG 1U
#define MODIFY_REG(reg, clear, set) ((reg) = ((reg) & ~(clear)) | (set))
#define __HAL_TIM_GET_AUTORELOAD(timer) ((timer)->Instance->ARR)
#define __HAL_TIM_SET_COMPARE(timer, channel, value) \
    ((timer)->Instance->CCR1 = (value))

uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t primask);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data,
                                     uint16_t size);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, const uint8_t *data,
                                   uint16_t size, uint32_t timeout);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart);
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *adc);
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *adc);
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *adc, uint32_t timeout);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *adc);
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *adc);
uint32_t HAL_RCC_GetHCLKFreq(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
/* Delay loops need not consume real time in the host tests. */
#define __NOP() ((void)0)

#endif
