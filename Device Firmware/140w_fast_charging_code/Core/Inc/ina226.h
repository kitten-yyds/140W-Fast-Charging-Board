#ifndef INA226_H
#define INA226_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Main-loop service: INA226 at 7-bit address 0x40, R9 = 5 milliohm. */
void INA226_Init(void);
void INA226_Poll(void);
HAL_StatusTypeDef INA226_GetVoltageMv(uint32_t *millivolts);
HAL_StatusTypeDef INA226_GetCurrentMa(int32_t *milliamps);

#ifdef __cplusplus
}
#endif

#endif
