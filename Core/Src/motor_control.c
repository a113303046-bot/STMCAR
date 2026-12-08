#include "main.h"
#include "motor_control.h"

/*
 * L298N wiring from the supplied wiring guide:
 * FL: ENA PA11/TIM1_CH4, IN1 PC0, IN2 PC1
 * FR: ENB PA10/TIM1_CH3, IN3 PC2, IN4 PC3
 * RR: ENA PA8/TIM1_CH1,  IN1 PB9, IN2 PB8
 * RL: ENB PA9/TIM1_CH2,  IN3 PC9, IN4 PC8
 *
 * TIM1 runs from 84 MHz with PSC=83 and ARR=999, giving 1 kHz PWM.
 * The low-speed duty is set to 45 percent to overcome the motor/driver start threshold.
 */
#define MOTOR_PWM_PRESCALER       83U
#define MOTOR_PWM_PERIOD          999U
#define MOTOR_SLOW_DUTY_PERCENT   45U
#define MOTOR_DIRECTION_SETTLE_MS 100U

/* Set a wheel's flag to 1 if its mounted motor runs opposite to the others. */
#define MOTOR_FL_INVERT_DIRECTION 0U
#define MOTOR_FR_INVERT_DIRECTION 0U
#define MOTOR_RL_INVERT_DIRECTION 0U
#define MOTOR_RR_INVERT_DIRECTION 0U

typedef enum
{
  MOTOR_DIRECTION_STOP = 0,
  MOTOR_DIRECTION_FORWARD,
  MOTOR_DIRECTION_REVERSE
} MotorDirection;

typedef struct
{
  GPIO_TypeDef *in1_port;
  uint16_t in1_pin;
  GPIO_TypeDef *in2_port;
  uint16_t in2_pin;
  uint8_t invert_direction;
} MotorWheel;

static const MotorWheel motor_wheels[4] =
{
  {GPIOC, GPIO_PIN_0, GPIOC, GPIO_PIN_1, MOTOR_FL_INVERT_DIRECTION}, /* FL */
  {GPIOC, GPIO_PIN_2, GPIOC, GPIO_PIN_3, MOTOR_FR_INVERT_DIRECTION}, /* FR */
  {GPIOC, GPIO_PIN_9, GPIOC, GPIO_PIN_8, MOTOR_RL_INVERT_DIRECTION}, /* RL */
  {GPIOB, GPIO_PIN_9, GPIOB, GPIO_PIN_8, MOTOR_RR_INVERT_DIRECTION}  /* RR */
};

/* Wheel order for direction vectors and PWM compare values: FL, FR, RL, RR. */
static MotorDirection last_wheel_directions[4] =
{
  MOTOR_DIRECTION_STOP, MOTOR_DIRECTION_STOP,
  MOTOR_DIRECTION_STOP, MOTOR_DIRECTION_STOP
};
static uint8_t last_wheel_directions_valid = 0U;

static void MotorControl_SetWheelDuties(const MotorDirection directions[4])
{
  MotorControl_SetWheelDutyPercent(
      (directions[0] == MOTOR_DIRECTION_STOP) ? 0U : MOTOR_SLOW_DUTY_PERCENT,
      (directions[1] == MOTOR_DIRECTION_STOP) ? 0U : MOTOR_SLOW_DUTY_PERCENT,
      (directions[2] == MOTOR_DIRECTION_STOP) ? 0U : MOTOR_SLOW_DUTY_PERCENT,
      (directions[3] == MOTOR_DIRECTION_STOP) ? 0U : MOTOR_SLOW_DUTY_PERCENT);
}

static void MotorControl_WriteWheelDirections(const MotorDirection directions[4])
{
  uint32_t i;

  for (i = 0U; i < 4U; ++i)
  {
    uint8_t forward = (directions[i] == MOTOR_DIRECTION_FORWARD);

    if ((directions[i] != MOTOR_DIRECTION_STOP) &&
        (motor_wheels[i].invert_direction != 0U))
    {
      forward = (uint8_t)!forward;
    }

    HAL_GPIO_WritePin(motor_wheels[i].in1_port, motor_wheels[i].in1_pin,
                      (directions[i] == MOTOR_DIRECTION_STOP || forward == 0U) ?
                      GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(motor_wheels[i].in2_port, motor_wheels[i].in2_pin,
                      (directions[i] == MOTOR_DIRECTION_STOP || forward != 0U) ?
                      GPIO_PIN_RESET : GPIO_PIN_SET);
  }
}

static void MotorControl_SetWheelDirections(const MotorDirection directions[4])
{
  uint32_t i;
  uint8_t direction_changed = 0U;
  uint8_t any_wheel_moving = 0U;

  for (i = 0U; i < 4U; ++i)
  {
    if (directions[i] != MOTOR_DIRECTION_STOP)
    {
      any_wheel_moving = 1U;
    }
    if ((last_wheel_directions_valid != 0U) &&
        (directions[i] != MOTOR_DIRECTION_STOP) &&
        (last_wheel_directions[i] != MOTOR_DIRECTION_STOP) &&
        (directions[i] != last_wheel_directions[i]))
    {
      direction_changed = 1U;
    }
  }

  if (any_wheel_moving == 0U)
  {
    MotorControl_Stop();
    return;
  }

  if (direction_changed != 0U)
  {
    /* L298N EN low coasts the motors; wait before changing wheel directions. */
    MotorControl_Stop();
    HAL_Delay(MOTOR_DIRECTION_SETTLE_MS);
  }

  MotorControl_WriteWheelDirections(directions);
  MotorControl_SetWheelDuties(directions);
  TIM1->BDTR |= TIM_BDTR_MOE;
  TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E |
                TIM_CCER_CC3E | TIM_CCER_CC4E;
  for (i = 0U; i < 4U; ++i)
  {
    last_wheel_directions[i] = directions[i];
  }
  last_wheel_directions_valid = 1U;
}

void MotorControl_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* Establish a stopped state before enabling the motor driver inputs. */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                    GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11,
                    GPIO_PIN_RESET);

  gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
             GPIO_PIN_8 | GPIO_PIN_9;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &gpio);

  gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  HAL_GPIO_Init(GPIOB, &gpio);

  gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &gpio);

  __HAL_RCC_TIM1_CLK_ENABLE();
  TIM1->CR1 = 0U;
  TIM1->PSC = MOTOR_PWM_PRESCALER;
  TIM1->ARR = MOTOR_PWM_PERIOD;
  TIM1->RCR = 0U;
  TIM1->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
  TIM1->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE |
                (6U << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
  TIM1->CCR1 = 0U;
  TIM1->CCR2 = 0U;
  TIM1->CCR3 = 0U;
  TIM1->CCR4 = 0U;
  TIM1->CCER = 0U;
  TIM1->BDTR = 0U;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->SR = 0U;
  TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

  /* Switch to TIM1 only after its compare registers are at zero. */
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Alternate = GPIO_AF1_TIM1;
  HAL_GPIO_Init(GPIOA, &gpio);

  last_wheel_directions_valid = 0U;
}

void MotorControl_ForwardLowSpeed(void)
{
  static const MotorDirection directions[4] =
  {
    MOTOR_DIRECTION_FORWARD, MOTOR_DIRECTION_FORWARD,
    MOTOR_DIRECTION_FORWARD, MOTOR_DIRECTION_FORWARD
  };
  MotorControl_SetWheelDirections(directions);
}

void MotorControl_ReverseLowSpeed(void)
{
  static const MotorDirection directions[4] =
  {
    MOTOR_DIRECTION_REVERSE, MOTOR_DIRECTION_REVERSE,
    MOTOR_DIRECTION_REVERSE, MOTOR_DIRECTION_REVERSE
  };
  MotorControl_SetWheelDirections(directions);
}

void MotorControl_StrafeLeftLowSpeed(void)
{
  /* Standard X roller layout: diagonal wheel pairs turn in opposite directions. */
  static const MotorDirection directions[4] =
  {
    MOTOR_DIRECTION_REVERSE, MOTOR_DIRECTION_FORWARD,
    MOTOR_DIRECTION_FORWARD, MOTOR_DIRECTION_REVERSE
  };
  MotorControl_SetWheelDirections(directions);
}

void MotorControl_StrafeRightLowSpeed(void)
{
  static const MotorDirection directions[4] =
  {
    MOTOR_DIRECTION_FORWARD, MOTOR_DIRECTION_REVERSE,
    MOTOR_DIRECTION_REVERSE, MOTOR_DIRECTION_FORWARD
  };
  MotorControl_SetWheelDirections(directions);
}

void MotorControl_SetWheelDutyPercent(uint8_t fl, uint8_t fr,
                                      uint8_t rl, uint8_t rr)
{
  uint32_t compare_fl;
  uint32_t compare_fr;
  uint32_t compare_rl;
  uint32_t compare_rr;

  if (fl > 100U) fl = 100U;
  if (fr > 100U) fr = 100U;
  if (rl > 100U) rl = 100U;
  if (rr > 100U) rr = 100U;

  compare_fl = ((MOTOR_PWM_PERIOD + 1U) * fl) / 100U;
  compare_fr = ((MOTOR_PWM_PERIOD + 1U) * fr) / 100U;
  compare_rl = ((MOTOR_PWM_PERIOD + 1U) * rl) / 100U;
  compare_rr = ((MOTOR_PWM_PERIOD + 1U) * rr) / 100U;

  TIM1->CCR1 = compare_rr;
  TIM1->CCR2 = compare_rl;
  TIM1->CCR3 = compare_fr;
  TIM1->CCR4 = compare_fl;
  TIM1->EGR = TIM_EGR_UG;
}

void MotorControl_SetWheelSpeeds(int16_t fl, int16_t fr,
                                 int16_t rl, int16_t rr)
{
  int16_t requested[4] = {fl, fr, rl, rr};
  MotorDirection directions[4];
  uint8_t duties[4];
  uint32_t i;

  for (i = 0U; i < 4U; ++i)
  {
    int32_t value = requested[i];

    if (value > 100) value = 100;
    if (value < -100) value = -100;

    if (value > 0)
    {
      directions[i] = MOTOR_DIRECTION_FORWARD;
      duties[i] = (uint8_t)value;
    }
    else if (value < 0)
    {
      directions[i] = MOTOR_DIRECTION_REVERSE;
      duties[i] = (uint8_t)(-value);
    }
    else
    {
      directions[i] = MOTOR_DIRECTION_STOP;
      duties[i] = 0U;
    }
  }

  MotorControl_SetWheelDirections(directions);
  MotorControl_SetWheelDutyPercent(duties[0], duties[1], duties[2], duties[3]);
}

void MotorControl_Stop(void)
{
  TIM1->CCR1 = 0U;
  TIM1->CCR2 = 0U;
  TIM1->CCR3 = 0U;
  TIM1->CCR4 = 0U;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E |
                  TIM_CCER_CC3E | TIM_CCER_CC4E);
  TIM1->BDTR &= ~TIM_BDTR_MOE;
}
