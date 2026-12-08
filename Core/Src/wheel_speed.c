#include "main.h"
#include "motor_control.h"
#include "robot_config.h"
#include "wheel_speed.h"

#define SPEED_SAMPLE_PERIOD_MS       100U
#define WHEEL_DUTY_MIN_PERCENT       30U
#define WHEEL_DUTY_MAX_PERCENT       70U
#define WHEEL_BASE_START_DUTY_PERCENT 43U
#define FEEDFORWARD_TABLE_VALID      0U
#define PID_KP_DUTY_PER_CPS          0.025f
#define PID_KI_DUTY_PER_CPS_SEC      0.005f
#define PID_KD_DUTY_PER_CPS_RATE     0.0005f
#define PID_INTEGRAL_LIMIT           10.0f
#define PID_OUTPUT_LIMIT             15.0f

static uint16_t encoder_previous[4] = {0U, 0U, 0U, 0U};
static uint32_t wheel_speed_counts_per_second[4] = {0U, 0U, 0U, 0U};
static const uint8_t feedforward_fallback_duty[4] =
{
  WHEEL_BASE_START_DUTY_PERCENT, WHEEL_BASE_START_DUTY_PERCENT,
  WHEEL_BASE_START_DUTY_PERCENT, WHEEL_BASE_START_DUTY_PERCENT
};
static uint8_t wheel_duty_percent[4] = {40U, 40U, 40U, 40U};
static uint8_t motor_commanded_duty_percent[4] = {40U, 40U, 40U, 40U};
static float pid_integral[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static float pid_previous_speed[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static uint32_t target_speed_counts_per_second = 0U;
static uint64_t target_speed_accumulator = 0U;
static uint8_t target_speed_sample_count = 0U;
static uint32_t speed_sample_tick = 0U;

#if FEEDFORWARD_TABLE_VALID
/* Replace each row with measured counts/s for PWM 30,35,...,70 percent. */
static const uint32_t wheel_feedforward_counts_per_second[4][FEEDFORWARD_POINT_COUNT] =
{
  {0U}, /* FL */
  {0U}, /* FR */
  {0U}, /* RL */
  {0U}  /* RR */
};
#endif

static void Encoder_InitTimer(TIM_TypeDef *timer)
{
  timer->CR1 = 0U;
  timer->SMCR = 3U; /* Encoder mode 3: count both quadrature input channels. */
  timer->CCMR1 = 1U | (1U << 8); /* CC1S=TI1 and CC2S=TI2, no input filter. */
  timer->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
  timer->PSC = 0U;
  timer->ARR = 0xFFFFU;
  timer->CNT = 0U;
  timer->EGR = TIM_EGR_UG;
  timer->CR1 = TIM_CR1_CEN;
}

static void Encoder_SetupPins(GPIO_TypeDef *port, uint16_t pins,
                              uint32_t alternate)
{
  GPIO_InitTypeDef gpio = {0};

  gpio.Pin = pins;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  gpio.Alternate = alternate;
  HAL_GPIO_Init(port, &gpio);
}

void WheelSpeed_Init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();
  __HAL_RCC_TIM5_CLK_ENABLE();

  /* Encoder pins from STM32_Encoder_Test wiring map. */
  Encoder_SetupPins(GPIOA, GPIO_PIN_15, GPIO_AF1_TIM2); /* FL A */
  Encoder_SetupPins(GPIOB, GPIO_PIN_3, GPIO_AF1_TIM2);  /* FL B */
  Encoder_SetupPins(GPIOA, GPIO_PIN_0 | GPIO_PIN_1, GPIO_AF2_TIM5); /* FR */
  Encoder_SetupPins(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_AF2_TIM4); /* RL */
  Encoder_SetupPins(GPIOA, GPIO_PIN_6 | GPIO_PIN_7, GPIO_AF2_TIM3); /* RR */

  Encoder_InitTimer(TIM2);
  Encoder_InitTimer(TIM5);
  Encoder_InitTimer(TIM4);
  Encoder_InitTimer(TIM3);

  WheelSpeed_ResetSampleBaseline();
}

void WheelSpeed_ResetSampleBaseline(void)
{
  encoder_previous[0] = (uint16_t)TIM2->CNT;
  encoder_previous[1] = (uint16_t)TIM5->CNT;
  encoder_previous[2] = (uint16_t)TIM4->CNT;
  encoder_previous[3] = (uint16_t)TIM3->CNT;
  speed_sample_tick = HAL_GetTick();
}

void WheelSpeed_ResetReference(void)
{
  uint32_t i;

  target_speed_counts_per_second = 0U;
  target_speed_accumulator = 0U;
  target_speed_sample_count = 0U;
  for (i = 0U; i < 4U; ++i)
  {
    pid_integral[i] = 0.0f;
    pid_previous_speed[i] = 0.0f;
  }
}

void WheelSpeed_ResetController(void)
{
  uint32_t i;

  /* Learn a fresh straight-line reference after every B1 start/resume. */
  WheelSpeed_ResetReference();
  for (i = 0U; i < 4U; ++i)
  {
    wheel_duty_percent[i] = feedforward_fallback_duty[i];
    motor_commanded_duty_percent[i] = feedforward_fallback_duty[i];
  }
  MotorControl_SetWheelDutyPercent(wheel_duty_percent[0], wheel_duty_percent[1],
                                   wheel_duty_percent[2], wheel_duty_percent[3]);
  WheelSpeed_ResetSampleBaseline();
}

static uint8_t FeedForward_GetDutyPercent(uint32_t wheel, uint32_t target_speed)
{
#if FEEDFORWARD_TABLE_VALID
  static const uint8_t pwm_points[FEEDFORWARD_POINT_COUNT] =
  {
    30U, 35U, 40U, 45U, 50U, 55U, 60U, 65U, 70U
  };
  uint32_t point;
  uint32_t first_speed = wheel_feedforward_counts_per_second[wheel][0];

  if (target_speed <= first_speed)
  {
    return pwm_points[0];
  }

  for (point = 1U; point < FEEDFORWARD_POINT_COUNT; ++point)
  {
    uint32_t lower_speed = wheel_feedforward_counts_per_second[wheel][point - 1U];
    uint32_t upper_speed = wheel_feedforward_counts_per_second[wheel][point];

    if ((upper_speed > lower_speed) && (target_speed <= upper_speed))
    {
      uint32_t speed_span = upper_speed - lower_speed;
      uint32_t target_offset = target_speed - lower_speed;
      uint32_t pwm_span = (uint32_t)pwm_points[point] - pwm_points[point - 1U];
      return (uint8_t)(pwm_points[point - 1U] +
                       (target_offset * pwm_span) / speed_span);
    }
  }

  return pwm_points[FEEDFORWARD_POINT_COUNT - 1U];
#else
  (void)target_speed;
  return feedforward_fallback_duty[wheel];
#endif
}

static float ClampPidValue(float value, float minimum, float maximum)
{
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

uint8_t WheelSpeed_Update(uint8_t apply_pid)
{
  TIM_TypeDef * const encoder_timers[4] = {TIM2, TIM5, TIM4, TIM3};
  uint32_t now = HAL_GetTick();
  uint32_t elapsed_ms = now - speed_sample_tick;
  uint32_t speeds[4];
  uint32_t total_speed = 0U;
  uint32_t target_speed;
  uint32_t i;

  if (elapsed_ms < SPEED_SAMPLE_PERIOD_MS)
  {
    return 0U;
  }

  speed_sample_tick = now;
  for (i = 0U; i < 4U; ++i)
  {
    uint16_t counter = (uint16_t)encoder_timers[i]->CNT;
    int16_t delta = (int16_t)(counter - encoder_previous[i]);
    uint32_t magnitude = (delta < 0) ? (uint32_t)(-(int32_t)delta) : (uint32_t)delta;

    encoder_previous[i] = counter;
    wheel_speed_counts_per_second[i] = (magnitude * 1000U) / elapsed_ms;
    speeds[i] = wheel_speed_counts_per_second[i];
    total_speed += speeds[i];
  }

  target_speed = total_speed / 4U;
  if ((apply_pid != 0U) && (target_speed_counts_per_second == 0U))
  {
    uint8_t all_wheels_moving = 1U;

    for (i = 0U; i < 4U; ++i)
    {
      if (speeds[i] == 0U)
      {
        all_wheels_moving = 0U;
      }
    }

    if (all_wheels_moving != 0U)
    {
      target_speed_accumulator += target_speed;
      ++target_speed_sample_count;
      if (target_speed_sample_count >= CALIBRATION_SAMPLE_COUNT)
      {
        target_speed_counts_per_second =
            (uint32_t)(target_speed_accumulator / target_speed_sample_count);
        for (i = 0U; i < 4U; ++i)
        {
          pid_integral[i] = 0.0f;
          pid_previous_speed[i] = (float)speeds[i];
        }
      }
    }
    else
    {
      /* Require five consecutive samples with all four encoders moving. */
      target_speed_accumulator = 0U;
      target_speed_sample_count = 0U;
    }
  }
  else if ((apply_pid != 0U) && (target_speed_counts_per_second > 0U))
  {
    float dt = (float)elapsed_ms / 1000.0f;

    for (i = 0U; i < 4U; ++i)
    {
      float error = (float)target_speed_counts_per_second - (float)speeds[i];
      float derivative = ((float)speeds[i] - pid_previous_speed[i]) / dt;
      float feedforward = (float)FeedForward_GetDutyPercent(i, target_speed_counts_per_second);
      float integral_candidate = pid_integral[i] + PID_KI_DUTY_PER_CPS_SEC * error * dt;
      float correction;
      float commanded_duty;

      integral_candidate = ClampPidValue(integral_candidate,
                                         -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);
      correction = PID_KP_DUTY_PER_CPS * error + integral_candidate -
                   PID_KD_DUTY_PER_CPS_RATE * derivative;
      correction = ClampPidValue(correction, -PID_OUTPUT_LIMIT, PID_OUTPUT_LIMIT);
      commanded_duty = ClampPidValue(feedforward + correction,
                                     (float)WHEEL_DUTY_MIN_PERCENT,
                                     (float)WHEEL_DUTY_MAX_PERCENT);

      /* Integrator is bounded to prevent windup when PWM reaches its limits. */
      pid_integral[i] = integral_candidate;
      pid_previous_speed[i] = (float)speeds[i];
      wheel_duty_percent[i] = (uint8_t)(commanded_duty + 0.5f);
      motor_commanded_duty_percent[i] = wheel_duty_percent[i];
    }

    MotorControl_SetWheelDutyPercent(wheel_duty_percent[0], wheel_duty_percent[1],
                                    wheel_duty_percent[2], wheel_duty_percent[3]);
  }
  else
  {
    if ((apply_pid == 0U) && (target_speed_counts_per_second == 0U))
    {
      /* Do not mix straight-line reference samples across turns or stops. */
      target_speed_accumulator = 0U;
      target_speed_sample_count = 0U;
    }
    for (i = 0U; i < 4U; ++i)
    {
      pid_previous_speed[i] = (float)speeds[i];
    }
  }

  return 1U;
}

uint32_t WheelSpeed_GetTargetCountsPerSecond(void)
{
  return target_speed_counts_per_second;
}

uint32_t WheelSpeed_GetCountsPerSecond(uint32_t wheel)
{
  return (wheel < 4U) ? wheel_speed_counts_per_second[wheel] : 0U;
}

void WheelSpeed_GetBaseDuties(uint8_t duties[4])
{
  uint32_t i;

  for (i = 0U; i < 4U; ++i)
  {
    duties[i] = wheel_duty_percent[i];
  }
}

void WheelSpeed_GetReportedDuties(uint8_t duties[4])
{
  uint32_t i;

  for (i = 0U; i < 4U; ++i)
  {
    duties[i] = motor_commanded_duty_percent[i];
  }
}

void WheelSpeed_SetReportedDuties(const uint8_t duties[4])
{
  uint32_t i;

  for (i = 0U; i < 4U; ++i)
  {
    motor_commanded_duty_percent[i] = duties[i];
  }
}
