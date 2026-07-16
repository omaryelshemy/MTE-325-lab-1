#ifndef AXIS_SAFETY_H
#define AXIS_SAFETY_H

#include "stm32f4xx_hal.h"

void AxisSafety_Init(void);
void AxisSafety_StartProtectedMotion(void);
void AxisSafety_StartManualControl(void); // Stop both motors and enable potentiometer control.
void AxisSafety_SetManualSpeed(uint8_t motor_id, int16_t speed_steps_s); // Safely command one signed motor speed.
void AxisSafety_Process(void);
void AxisSafety_OnLimitInterrupt(uint16_t GPIO_Pin);

#endif
