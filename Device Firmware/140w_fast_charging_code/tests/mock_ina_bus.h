#ifndef MOCK_INA_BUS_H
#define MOCK_INA_BUS_H

#include "stm32f0xx_hal.h"

typedef struct
{
    uint16_t regs[256];
    unsigned int init_calls;
    unsigned int read_calls;
    unsigned int write_calls;
    int fail_reg;
    HAL_StatusTypeDef init_result;
    HAL_StatusTypeDef transfer_result;
} MockInaBusState;

extern MockInaBusState mock_ina_bus;
void MockInaBus_Reset(void);
void MockInaBus_SetMeasurement(uint16_t bus_raw, int16_t shunt_raw);

#endif
