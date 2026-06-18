#ifndef AXIS_SAFETY_H
#define AXIS_SAFETY_H

#include "stm32f4xx_hal.h"

void AxisSafety_Init(void);
void AxisSafety_StartProtectedMotion(void);
void AxisSafety_Process(void);
void AxisSafety_OnLimitInterrupt(uint16_t GPIO_Pin);

#endif