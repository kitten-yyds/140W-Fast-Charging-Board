#ifndef SOFT_I2C_H
#define SOFT_I2C_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Main-loop only, after MX_GPIO_Init(). Addresses are unshifted 7-bit values.
   PA6/PA7 remain open drain; GPIO_PIN_SET releases the external pull-up. */
HAL_StatusTypeDef SoftI2C_Init(void);
HAL_StatusTypeDef SoftI2C_WriteRegister16(uint8_t address, uint8_t reg, uint16_t value);
HAL_StatusTypeDef SoftI2C_ReadRegister16(uint8_t address, uint8_t reg, uint16_t *value);

#ifdef __cplusplus
}
#endif

#endif
