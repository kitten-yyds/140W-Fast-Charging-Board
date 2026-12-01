#ifndef PROTOCOL_H
#define PROTOCOL_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Call after USART1 initialization, then poll regularly from the main loop. */
HAL_StatusTypeDef Protocol_Init(void);
void Protocol_Poll(void);

#ifdef __cplusplus
}
#endif

#endif
