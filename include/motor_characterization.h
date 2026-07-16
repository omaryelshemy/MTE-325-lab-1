#ifndef MOTOR_CHARACTERIZATION_H // Prevent this header from being included twice.
#define MOTOR_CHARACTERIZATION_H // Mark this header as included.

void MotorCharacterization_Init(void); // Prepare the D3 potentiometer controls.
void MotorCharacterization_Process(void); // Read both potentiometers and control both motors.

#endif // Finish the header guard.
