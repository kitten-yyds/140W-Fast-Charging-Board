#ifndef FAN_H
#define FAN_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Call after TIM14 and Temperature_Init(). Boot in auto mode, initially at
   100% until valid temperature has satisfied the recovery conditions. */
HAL_StatusTypeDef Fan_Init(void);
void Fan_Poll(void);
/* Select manual control; protection can override the requested percentage. */
HAL_StatusTypeDef Fan_SetPercent(uint8_t percent);
void Fan_SetAuto(void);
uint8_t Fan_IsAuto(void);
/* Actual effective output, including protection overrides. */
uint8_t Fan_GetPercent(void);

#ifdef __cplusplus
}
#endif

#endif
