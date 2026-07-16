#include "motor_characterization.h" // Give this file its two public function names.
#include "axis_adc.h" // Give this file the ADC reading function.
#include "axis_safety.h" // Give this file the protected motor command function.
#include "example_usart.h" // Give this file the serial message function.

#define ADC_MAX 4095U // A 12-bit ADC has values from 0 to 4095.
#define POT_CENTER 2048U // Half of the ADC range is the knob's center position.
#define POT_DEAD_ZONE 200U // Stop near the center so small ADC noise cannot move a motor.
#define POT_LOW_EDGE (POT_CENTER - POT_DEAD_ZONE) // Values below this edge command FWD motion.
#define POT_HIGH_EDGE (POT_CENTER + POT_DEAD_ZONE) // Values above this edge command REV motion.
#define MOTOR_MIN_SPEED 100U // Start testing at 100 steps per second outside the center zone.
#define MOTOR_MAX_SPEED 300U // Start testing with a maximum of 300 steps per second.
#define MOTOR_UPDATE_MS 20U // Update both motors 50 times each second.
#define REVERSE_MOTOR_0 1U // Use 1 for 0 V=FWD and 3.3 V=REV; use 0 to swap them.
#define REVERSE_MOTOR_1 1U // Use 1 for 0 V=FWD and 3.3 V=REV; use 0 to swap them.

static uint32_t last_update_ms = 0U; // Remember when the potentiometers were last read.
static int16_t last_motor_0_speed = 32767; // Use an impossible first speed so Motor 0 updates once.
static int16_t last_motor_1_speed = 32767; // Use an impossible first speed so Motor 1 updates once.
static uint8_t motor_0_armed = 0U; // Keep Motor 0 off until A0 is centered once.
static uint8_t motor_1_armed = 0U; // Keep Motor 1 off until A1 is centered once.

static int16_t PotToSpeed(uint16_t adc_value, uint8_t reverse) // Convert one knob reading into signed motor speed.
{ // Start the conversion.
  uint32_t speed; // Store the positive speed calculated from knob distance.
  if (adc_value > POT_HIGH_EDGE) // Check whether the knob is above the center stop zone.
  { // Start the high-voltage case.
    speed = MOTOR_MIN_SPEED + ((uint32_t)(adc_value - POT_HIGH_EDGE) * (MOTOR_MAX_SPEED - MOTOR_MIN_SPEED)) / (ADC_MAX - POT_HIGH_EDGE); // Scale high voltage from minimum to maximum speed.
    return reverse ? -(int16_t)speed : (int16_t)speed; // Reverse the high-voltage direction when requested.
  } // End the high-voltage case.
  if (adc_value < POT_LOW_EDGE) // Check whether the knob is below the center stop zone.
  { // Start the low-voltage case.
    speed = MOTOR_MIN_SPEED + ((uint32_t)(POT_LOW_EDGE - adc_value) * (MOTOR_MAX_SPEED - MOTOR_MIN_SPEED)) / POT_LOW_EDGE; // Scale low voltage from minimum to maximum speed.
    return reverse ? (int16_t)speed : -(int16_t)speed; // Reverse the low-voltage direction when requested.
  } // End the low-voltage case.
  return 0; // Stop the motor while the knob is near its center.
} // Finish the conversion.

void MotorCharacterization_Init(void) // Prepare the D3 demonstration once at startup.
{ // Start D3 setup.
  AxisSafety_SetManualSpeed(0U, 0); // Start Motor 0 stopped.
  AxisSafety_SetManualSpeed(1U, 0); // Start Motor 1 stopped.
  USART_Transmit(&huart2, (uint8_t *)"D3: center both knobs to arm; 0V=FWD, 3.3V=REV, speed=100..300 steps/s.\r\n"); // Explain the mapping.
} // Finish D3 setup.

void MotorCharacterization_Process(void) // Repeatedly control both motors from both knobs.
{ // Start one D3 update.
  uint16_t adc_a0; // Store the A0 potentiometer reading.
  uint16_t adc_a1; // Store the A1 potentiometer reading.
  int16_t motor_0_speed; // Store Motor 0 direction and speed together.
  int16_t motor_1_speed; // Store Motor 1 direction and speed together.
  if ((HAL_GetTick() - last_update_ms) < MOTOR_UPDATE_MS) // Check whether 20 ms have passed.
  { // Start the wait case.
    return; // Leave early so updates stay evenly timed.
  } // End the wait case.
  last_update_ms = HAL_GetTick(); // Remember this update time.
  if (!AxisAdc_Read(ADC_CHANNEL_0, &adc_a0) || !AxisAdc_Read(ADC_CHANNEL_1, &adc_a1)) // Read both potentiometers.
  { // Start the ADC-error case.
    AxisSafety_SetManualSpeed(0U, 0); // Stop Motor 0 if an ADC reading fails.
    AxisSafety_SetManualSpeed(1U, 0); // Stop Motor 1 if an ADC reading fails.
    last_motor_0_speed = 0; // Remember that Motor 0 was stopped.
    last_motor_1_speed = 0; // Remember that Motor 1 was stopped.
    motor_0_armed = 0U; // Require A0 to return to center after an ADC error.
    motor_1_armed = 0U; // Require A1 to return to center after an ADC error.
    return; // Leave because motor commands need valid knob readings.
  } // End the ADC-error case.
  motor_0_speed = PotToSpeed(adc_a0, REVERSE_MOTOR_0); // Map A0 to Motor 0.
  motor_1_speed = PotToSpeed(adc_a1, REVERSE_MOTOR_1); // Map A1 to Motor 1.
  if (!motor_0_armed) // Check whether A0 has been centered since startup or an ADC error.
  { // Start the Motor 0 arming check.
    motor_0_armed = motor_0_speed == 0; // Arm Motor 0 only when A0 reaches the center zone.
    motor_0_speed = 0; // Keep Motor 0 stopped during this arming check.
  } // End the Motor 0 arming check.
  if (!motor_1_armed) // Check whether A1 has been centered since startup or an ADC error.
  { // Start the Motor 1 arming check.
    motor_1_armed = motor_1_speed == 0; // Arm Motor 1 only when A1 reaches the center zone.
    motor_1_speed = 0; // Keep Motor 1 stopped during this arming check.
  } // End the Motor 1 arming check.
  if (motor_0_speed != last_motor_0_speed) // Check whether Motor 0's command changed.
  { // Start the Motor 0 update.
    AxisSafety_SetManualSpeed(0U, motor_0_speed); // Safely send Motor 0 its new command.
    last_motor_0_speed = motor_0_speed; // Remember Motor 0's new command.
  } // End the Motor 0 update.
  if (motor_1_speed != last_motor_1_speed) // Check whether Motor 1's command changed.
  { // Start the Motor 1 update.
    AxisSafety_SetManualSpeed(1U, motor_1_speed); // Safely send Motor 1 its new command.
    last_motor_1_speed = motor_1_speed; // Remember Motor 1's new command.
  } // End the Motor 1 update.
} // Finish one D3 update.
