#include "axis_safety.h"

#include "axis_adc.h"
#include "example_usart.h"
#include "L6470.h"
#include "xnucleoihm02a1.h"

/*
 * Switch mapping (active high, verified on the current machine wiring):
 *   D5 / PB4  = Y minimum
 *   D6 / PB10 = Y maximum
 *   D7 / PA8  = X minimum
 *   D8 / PA9  = X maximum
 *
 * Motor mapping and direction convention:
 *   L6470 device 0 = X axis, FWD = +X, REV = -X
 *   L6470 device 1 = Y axis, FWD = +Y, REV = -Y
 */
#define Y_MIN_PIN GPIO_PIN_4
#define Y_MIN_PORT GPIOB
#define Y_MAX_PIN GPIO_PIN_10
#define Y_MAX_PORT GPIOB
#define X_MIN_PIN GPIO_PIN_8
#define X_MIN_PORT GPIOA
#define X_MAX_PIN GPIO_PIN_9
#define X_MAX_PORT GPIOA

#define X_MOTOR_ID 0U
#define Y_MOTOR_ID 1U
#define MOTOR_SPEED_STEPS_S 300.0F
#define SAFETY_POLL_PERIOD_MS 10U
#define DEBUG_REPORT_PERIOD_MS 250U

/* Set to 1 to exercise every safety decision without energizing the motors. */
#ifndef AXIS_SAFETY_TEST_MODE
#define AXIS_SAFETY_TEST_MODE 0U
#endif

typedef enum
{
  AXIS_X = 0,
  AXIS_Y = 1
} AxisId_t;

typedef enum
{
  AXIS_DIRECTION_NEGATIVE = -1,
  AXIS_DIRECTION_STOPPED = 0,
  AXIS_DIRECTION_POSITIVE = 1
} AxisDirection_t;

typedef struct
{
  uint8_t x_min;
  uint8_t x_max;
  uint8_t y_min;
  uint8_t y_max;
} LimitSwitchState_t;

typedef struct
{
  uint8_t motor_id;
  AxisDirection_t direction;
  uint8_t running;
  float speed_steps_s; /* Remember the current speed for limit handling. */
} AxisState_t;

static AxisState_t axes[2] = {
  {X_MOTOR_ID, AXIS_DIRECTION_STOPPED, 0U, 0.0F},
  {Y_MOTOR_ID, AXIS_DIRECTION_STOPPED, 0U, 0.0F}
};

static volatile uint8_t limit_event_pending = 0U;
static volatile uint16_t last_interrupt_pin = 0U;
static uint8_t protection_active = 0U;
static uint8_t fault_latched = 0U;
static uint8_t manual_control_active = 0U; /* 1 means the potentiometers control the motors. */
static uint32_t last_safety_poll_ms = 0U;
static uint32_t last_debug_report_ms = 0U;

static void Debug_Print(const char *text)
{
  USART_Transmit(&huart2, (uint8_t *)text);
}

/* Clear switch helpers make the physical mapping easy to audit and test. */
static uint8_t XMin_IsPressed(void)
{
  return HAL_GPIO_ReadPin(X_MIN_PORT, X_MIN_PIN) == GPIO_PIN_SET;
}

static uint8_t XMax_IsPressed(void)
{
  return HAL_GPIO_ReadPin(X_MAX_PORT, X_MAX_PIN) == GPIO_PIN_SET;
}

static uint8_t YMin_IsPressed(void)
{
  return HAL_GPIO_ReadPin(Y_MIN_PORT, Y_MIN_PIN) == GPIO_PIN_SET;
}

static uint8_t YMax_IsPressed(void)
{
  return HAL_GPIO_ReadPin(Y_MAX_PORT, Y_MAX_PIN) == GPIO_PIN_SET;
}

static LimitSwitchState_t LimitSwitches_Read(void)
{
  LimitSwitchState_t switches;

  switches.x_min = XMin_IsPressed();
  switches.x_max = XMax_IsPressed();
  switches.y_min = YMin_IsPressed();
  switches.y_max = YMax_IsPressed();
  return switches;
}

static uint8_t Axis_HasSameAxisFault(AxisId_t axis, LimitSwitchState_t switches)
{
  if (axis == AXIS_X)
  {
    return switches.x_min && switches.x_max;
  }

  return switches.y_min && switches.y_max;
}

/* A minimum switch blocks negative motion; a maximum switch blocks positive motion. */
static uint8_t Axis_MotionIsUnsafe(AxisId_t axis, AxisDirection_t direction,
                                   LimitSwitchState_t switches)
{
  if (axis == AXIS_X)
  {
    return (switches.x_min && direction == AXIS_DIRECTION_NEGATIVE) ||
           (switches.x_max && direction == AXIS_DIRECTION_POSITIVE);
  }

  return (switches.y_min && direction == AXIS_DIRECTION_NEGATIVE) ||
         (switches.y_max && direction == AXIS_DIRECTION_POSITIVE);
}

static AxisDirection_t Axis_DirectionAwayFromPressedLimit(
  AxisId_t axis, LimitSwitchState_t switches)
{
  if (axis == AXIS_X)
  {
    if (switches.x_min)
    {
      return AXIS_DIRECTION_POSITIVE;
    }
    if (switches.x_max)
    {
      return AXIS_DIRECTION_NEGATIVE;
    }
  }
  else
  {
    if (switches.y_min)
    {
      return AXIS_DIRECTION_POSITIVE;
    }
    if (switches.y_max)
    {
      return AXIS_DIRECTION_NEGATIVE;
    }
  }

  return AXIS_DIRECTION_POSITIVE;
}

static eL6470_DirId_t Axis_ToDriverDirection(AxisDirection_t direction)
{
  return direction == AXIS_DIRECTION_POSITIVE ? L6470_DIR_FWD_ID : L6470_DIR_REV_ID;
}

static const char *Axis_Name(AxisId_t axis)
{
  return axis == AXIS_X ? "X" : "Y";
}

static const char *Direction_Name(AxisDirection_t direction)
{
  if (direction == AXIS_DIRECTION_POSITIVE)
  {
    return "+";
  }
  if (direction == AXIS_DIRECTION_NEGATIVE)
  {
    return "-";
  }
  return "STOP";
}

static uint8_t Motors_Responding(void)
{
  uint16_t x_status = BSP_L6470_GetStatus(EXPBRD_ID(0), X_MOTOR_ID);
  uint16_t y_status = BSP_L6470_GetStatus(EXPBRD_ID(0), Y_MOTOR_ID);

  return x_status != 0xFFFFU && y_status != 0xFFFFU;
}

static void Axis_Stop(AxisId_t axis)
{
  AxisState_t *state = &axes[axis];

  if (!AXIS_SAFETY_TEST_MODE && state->running)
  {
    BSP_L6470_HardStop(EXPBRD_ID(0), state->motor_id);
  }

  state->direction = AXIS_DIRECTION_STOPPED;
  state->running = 0U;
  state->speed_steps_s = 0.0F;
}

static uint8_t Axis_CommandDirection(AxisId_t axis, AxisDirection_t direction,
                                     LimitSwitchState_t switches, float speed_steps_s)
{
  AxisState_t *state = &axes[axis];

  if (!protection_active || fault_latched || direction == AXIS_DIRECTION_STOPPED)
  {
    Axis_Stop(axis);
    return 0U;
  }

  if (Axis_MotionIsUnsafe(axis, direction, switches))
  {
    if (state->running)
    {
      Debug_Print("LIMIT STOP: potentiometer command is blocked by this axis limit.\r\n");
    }
    Axis_Stop(axis);
    return 0U;
  }

  if (!AXIS_SAFETY_TEST_MODE)
  {
    BSP_L6470_Run(EXPBRD_ID(0), state->motor_id,
                  Axis_ToDriverDirection(direction),
                  Step_s_2_Speed(speed_steps_s));
  }

  state->direction = direction;
  state->running = 1U;
  state->speed_steps_s = speed_steps_s;
  return 1U;
}

static void Motors_StopAll(void)
{
  Axis_Stop(AXIS_X);
  Axis_Stop(AXIS_Y);
}

static void Safety_LatchFault(const char *message)
{
  if (!fault_latched)
  {
    fault_latched = 1U;
    Motors_StopAll();
    Debug_Print(message);
  }
}

static void Safety_HandleAxis(AxisId_t axis, LimitSwitchState_t switches)
{
  AxisState_t *state = &axes[axis];
  AxisDirection_t safe_direction;
  float recovery_speed; /* Remember the speed used before the limit was hit. */

  if (!state->running || !Axis_MotionIsUnsafe(axis, state->direction, switches))
  {
    return;
  }

  if (manual_control_active) // Check whether the potentiometers are controlling the motors.
  { // Start the manual limit case.
    Debug_Print("LIMIT STOP: this motor waits for its limit switch to be released.\r\n"); // Explain the stop.
    Axis_Stop(axis); // Stop only the motor belonging to the pressed limit.
    return; // Do not automatically change the potentiometer's direction command.
  } // End the manual limit case.

  safe_direction = Axis_DirectionAwayFromPressedLimit(axis, switches);
  recovery_speed = state->speed_steps_s; /* Save the speed before stopping the motor. */
  Debug_Print("LIMIT REVERSAL: ");
  Debug_Print(Axis_Name(axis));
  Debug_Print(" axis now moving ");
  Debug_Print(Direction_Name(safe_direction));
  Debug_Print(" away from the pressed switch.\r\n");
  Axis_Stop(axis); /* Stop immediately so the driver does not slowly change direction. */
  Axis_CommandDirection(axis, safe_direction, switches, recovery_speed); /* Immediately run away from the limit. */
}

static void Safety_Evaluate(LimitSwitchState_t switches, uint8_t from_interrupt)
{
  uint8_t x_at_limit = switches.x_min || switches.x_max;
  uint8_t y_at_limit = switches.y_min || switches.y_max;

  if (manual_control_active) // Check whether direction and speed come from the potentiometers.
  { // Start independent manual limit handling.
    Safety_HandleAxis(AXIS_X, switches); // Stop only X if its current direction reaches an X limit.
    Safety_HandleAxis(AXIS_Y, switches); // Stop only Y if its current direction reaches a Y limit.
    return; // Skip automatic reversal and the old both-motors fault behavior.
  } // End independent manual limit handling.

  if (Axis_HasSameAxisFault(AXIS_X, switches))
  {
    Safety_LatchFault("FAULT: X-min and X-max are both pressed. Both motors stopped.\r\n");
    return;
  }

  if (Axis_HasSameAxisFault(AXIS_Y, switches))
  {
    Safety_LatchFault("FAULT: Y-min and Y-max are both pressed. Both motors stopped.\r\n");
    return;
  }

  if (from_interrupt && x_at_limit && y_at_limit)
  {
    Debug_Print("CORNER: X and Y limits are active; each axis is handled independently.\r\n");
  }

  Safety_HandleAxis(AXIS_X, switches);
  Safety_HandleAxis(AXIS_Y, switches);
}

static void Safety_PrintStatus(LimitSwitchState_t switches)
{
  Debug_Print("SW Xmin=");
  Debug_Print(switches.x_min ? "1" : "0");
  Debug_Print(" Xmax=");
  Debug_Print(switches.x_max ? "1" : "0");
  Debug_Print(" Ymin=");
  Debug_Print(switches.y_min ? "1" : "0");
  Debug_Print(" Ymax=");
  Debug_Print(switches.y_max ? "1" : "0");
  Debug_Print(" | Xdir=");
  Debug_Print(Direction_Name(axes[AXIS_X].direction));
  Debug_Print(" Ydir=");
  Debug_Print(Direction_Name(axes[AXIS_Y].direction));
  Debug_Print(fault_latched ? " | FAULT" : " | SAFE");
  AxisAdc_PrintStatusColumns();
  Debug_Print("\r\n");
}

static void Test_PrintResult(const char *name, uint8_t passed)
{
  Debug_Print(passed ? "TEST PASS: " : "TEST FAIL: ");
  Debug_Print(name);
  Debug_Print("\r\n");
}

static void Safety_RunDecisionSelfTest(void)
{
  LimitSwitchState_t clear = {0U, 0U, 0U, 0U};
  LimitSwitchState_t x_min = {1U, 0U, 0U, 0U};
  LimitSwitchState_t x_max = {0U, 1U, 0U, 0U};
  LimitSwitchState_t y_min = {0U, 0U, 1U, 0U};
  LimitSwitchState_t y_max = {0U, 0U, 0U, 1U};
  LimitSwitchState_t corner = {0U, 1U, 1U, 0U};
  LimitSwitchState_t x_fault = {1U, 1U, 0U, 0U};

  Debug_Print("Running no-motion axis safety self-test...\r\n");
  Test_PrintResult("individual switch states",
    x_min.x_min && x_max.x_max && y_min.y_min && y_max.y_max);
  Test_PrintResult("X-min blocks -X",
    Axis_MotionIsUnsafe(AXIS_X, AXIS_DIRECTION_NEGATIVE, x_min));
  Test_PrintResult("X-max blocks +X",
    Axis_MotionIsUnsafe(AXIS_X, AXIS_DIRECTION_POSITIVE, x_max));
  Test_PrintResult("Y-min blocks -Y",
    Axis_MotionIsUnsafe(AXIS_Y, AXIS_DIRECTION_NEGATIVE, y_min));
  Test_PrintResult("Y-max blocks +Y",
    Axis_MotionIsUnsafe(AXIS_Y, AXIS_DIRECTION_POSITIVE, y_max));
  Test_PrintResult("moving away from X-min is allowed",
    !Axis_MotionIsUnsafe(AXIS_X, AXIS_DIRECTION_POSITIVE, x_min));
  Test_PrintResult("startup at X-max selects -X",
    Axis_DirectionAwayFromPressedLimit(AXIS_X, x_max) == AXIS_DIRECTION_NEGATIVE);
  Test_PrintResult("corner selects -X and +Y",
    Axis_DirectionAwayFromPressedLimit(AXIS_X, corner) == AXIS_DIRECTION_NEGATIVE &&
    Axis_DirectionAwayFromPressedLimit(AXIS_Y, corner) == AXIS_DIRECTION_POSITIVE);
  Test_PrintResult("same-axis dual limit is a fault",
    Axis_HasSameAxisFault(AXIS_X, x_fault));
  Test_PrintResult("one X limit leaves Y motion safe",
    Axis_MotionIsUnsafe(AXIS_X, AXIS_DIRECTION_POSITIVE, x_max) &&
    !Axis_MotionIsUnsafe(AXIS_Y, AXIS_DIRECTION_POSITIVE, x_max));
  Test_PrintResult("clear state allows +X and +Y",
    !Axis_MotionIsUnsafe(AXIS_X, AXIS_DIRECTION_POSITIVE, clear) &&
    !Axis_MotionIsUnsafe(AXIS_Y, AXIS_DIRECTION_POSITIVE, clear));
}

void AxisSafety_Init(void)
{
  GPIO_InitTypeDef gpio;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  gpio.Mode = GPIO_MODE_IT_RISING_FALLING;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;

  gpio.Pin = Y_MIN_PIN | Y_MAX_PIN;
  HAL_GPIO_Init(GPIOB, &gpio);

  gpio.Pin = X_MIN_PIN | X_MAX_PIN;
  HAL_GPIO_Init(GPIOA, &gpio);

  HAL_NVIC_SetPriority(EXTI4_IRQn, 1U, 0U);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 1U, 0U);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1U, 0U);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  protection_active = 1U;
  Debug_Print("Limit protection ACTIVE. Mapping: D7=Xmin D8=Xmax D5=Ymin D6=Ymax.\r\n");
  Debug_Print("Direction mapping: Motor0 X, Motor1 Y, FWD=positive, REV=negative.\r\n");
  Debug_Print(AXIS_SAFETY_TEST_MODE ?
    "TEST MODE: motor commands are simulated.\r\n" :
    "LIVE MODE: protected motor commands are enabled.\r\n");

  if (AXIS_SAFETY_TEST_MODE)
  {
    Safety_RunDecisionSelfTest();
  }
}

void AxisSafety_StartProtectedMotion(void)
{
  LimitSwitchState_t switches = LimitSwitches_Read();
  AxisDirection_t x_direction;
  AxisDirection_t y_direction;

  Safety_PrintStatus(switches);
  manual_control_active = 0U;

  if (!protection_active)
  {
    Debug_Print("START BLOCKED: limit protection is not active.\r\n");
    return;
  }

  if (Axis_HasSameAxisFault(AXIS_X, switches) ||
      Axis_HasSameAxisFault(AXIS_Y, switches))
  {
    Safety_Evaluate(switches, 0U);
    return;
  }

  if (!AXIS_SAFETY_TEST_MODE && !Motors_Responding())
  {
    Safety_LatchFault("FAULT: motor drivers are not responding over SPI. Motors remain off.\r\n");
    return;
  }

  /* Startup at a limit is allowed only in the direction away from that limit. */
  x_direction = Axis_DirectionAwayFromPressedLimit(AXIS_X, switches);
  y_direction = Axis_DirectionAwayFromPressedLimit(AXIS_Y, switches);

  if (switches.x_min || switches.x_max || switches.y_min || switches.y_max)
  {
    Debug_Print("STARTUP RECOVERY: one or more limits are pressed; moving only away.\r\n");
  }

  Axis_CommandDirection(AXIS_X, x_direction, switches, MOTOR_SPEED_STEPS_S);
  Axis_CommandDirection(AXIS_Y, y_direction, switches, MOTOR_SPEED_STEPS_S);
  Debug_Print("Protected motion started.\r\n");
}

void AxisSafety_StartManualControl(void) // Prepare the safety code for potentiometer commands.
{ // Start the manual-control setup.
  manual_control_active = 1U; // Allow protected speed commands from the potentiometers.
  Motors_StopAll(); // Make sure both motors begin stopped.
  if (!protection_active) // Check that the limit switches were initialized.
  { // Start the setup-error case.
    Debug_Print("MANUAL CONTROL BLOCKED: limit protection is not active.\r\n"); // Explain why motors stay off.
    return; // Leave because motion would not be protected.
  } // End the setup-error case.
  if (!AXIS_SAFETY_TEST_MODE && !Motors_Responding()) // Check both motor drivers before accepting commands.
  { // Start the driver-error case.
    Safety_LatchFault("FAULT: motor drivers are not responding over SPI. Motors remain off.\r\n"); // Stop and report the fault.
    return; // Leave because the motor drivers are unavailable.
  } // End the driver-error case.
  Debug_Print("D3 manual control ready: A0 controls Motor0/X and A1 controls Motor1/Y.\r\n"); // Show the control mapping.
} // Finish the manual-control setup.

void AxisSafety_SetManualSpeed(uint8_t motor_id, int16_t speed_steps_s) // Safely command one signed speed.
{ // Start one manual motor command.
  AxisId_t axis; // Store which axis is being commanded.
  AxisDirection_t direction; // Store the requested motor direction.
  LimitSwitchState_t switches; // Store the four current limit-switch states.
  uint16_t positive_speed; // Store speed without a plus or minus sign.
  if (!manual_control_active || motor_id > Y_MOTOR_ID) // Reject commands before setup or for an invalid motor.
  { // Start the rejected-command case.
    return; // Ignore an unsafe or invalid command.
  } // End the rejected-command case.
  axis = (AxisId_t)motor_id; // Motor 0 is X and motor 1 is Y.
  if (speed_steps_s == 0) // Check whether the potentiometer is centered.
  { // Start the stopped-speed case.
    Axis_Stop(axis); // Stop this motor in the center zone.
    return; // No Run command is needed.
  } // End the stopped-speed case.
  direction = speed_steps_s > 0 ? AXIS_DIRECTION_POSITIVE : AXIS_DIRECTION_NEGATIVE; // Use the sign as direction.
  positive_speed = speed_steps_s > 0 ? (uint16_t)speed_steps_s : (uint16_t)(-speed_steps_s); // Remove the sign.
  switches = LimitSwitches_Read(); // Read the limits immediately before moving.
  if (axes[axis].running && axes[axis].direction != direction) // Check for a direct direction change.
  { // Start the direction-change case.
    Axis_Stop(axis); // Stop before reversing the motor.
  } // End the direction-change case.
  Axis_CommandDirection(axis, direction, switches, (float)positive_speed); // Run only if the requested direction is safe.
} // Finish one manual motor command.

void AxisSafety_Process(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t interrupted = limit_event_pending;
  LimitSwitchState_t switches;

  if (!interrupted && (now - last_safety_poll_ms) < SAFETY_POLL_PERIOD_MS)
  {
    return;
  }

  last_safety_poll_ms = now;
  limit_event_pending = 0U;
  switches = LimitSwitches_Read();
  Safety_Evaluate(switches, interrupted);

  if (interrupted)
  {
    Debug_Print("INTERRUPT pin=0x");
    Debug_Print((char *)num2hex(last_interrupt_pin, WORD_F));
    Debug_Print(" processed.\r\n");
  }

  if ((now - last_debug_report_ms) >= DEBUG_REPORT_PERIOD_MS)
  {
    last_debug_report_ms = now;
    Safety_PrintStatus(switches);
  }
}

void AxisSafety_OnLimitInterrupt(uint16_t GPIO_Pin)
{
  last_interrupt_pin = GPIO_Pin;
  limit_event_pending = 1U;
}
