#ifndef AXIS_ADC_H
#define AXIS_ADC_H

#include "stm32f4xx_hal.h"

void AxisAdc_Init(void);
uint8_t AxisAdc_Read(uint32_t channel, uint16_t *average); // Read one ADC channel and return its averaged value.
void AxisAdc_PrintStatusColumns(void);

#endif
