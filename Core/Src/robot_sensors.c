#include "main.h"
#include "robot_sensors.h"

#define ULTRASONIC_SAMPLE_PERIOD_MS 100U
#define LINE_SENSOR_ACTIVE_LOW      1U /* Logic low / dark indicator means black line. */

static uint8_t line_sensor_pattern = 0U;
static uint16_t obstacle_distance_cm = 0xFFFFU;
static uint32_t ultrasonic_sample_tick = 0U;

static void DelayMicroseconds(uint32_t microseconds)
{
  uint32_t cycles_per_microsecond = SystemCoreClock / 1000000U;
  uint32_t start = DWT->CYCCNT;
  uint32_t delay_cycles = cycles_per_microsecond * microseconds;

  while ((uint32_t)(DWT->CYCCNT - start) < delay_cycles)
  {
  }
}

static uint16_t Ultrasonic_ReadDistanceCm(void)
{
  uint32_t cycles_per_microsecond = SystemCoreClock / 1000000U;
  uint32_t timeout_cycles = cycles_per_microsecond * 30000U;
  uint32_t start;
  uint32_t pulse_cycles;

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_RESET);
  DelayMicroseconds(2U);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_SET);
  DelayMicroseconds(10U);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_RESET);

  start = DWT->CYCCNT;
  while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_11) == GPIO_PIN_RESET)
  {
    if ((uint32_t)(DWT->CYCCNT - start) >= timeout_cycles)
    {
      return 0xFFFFU;
    }
  }

  start = DWT->CYCCNT;
  while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_11) == GPIO_PIN_SET)
  {
    if ((uint32_t)(DWT->CYCCNT - start) >= timeout_cycles)
    {
      return 0xFFFFU;
    }
  }

  pulse_cycles = (uint32_t)(DWT->CYCCNT - start);
  return (uint16_t)(((pulse_cycles / cycles_per_microsecond) + 29U) / 58U);
}

void RobotSensors_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  /* TCRT5000 digital outputs: OUT1..OUT5 on PB13, PB14, PB15, PB1, PB2. */
  gpio.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15 | GPIO_PIN_1 | GPIO_PIN_2;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &gpio);

  /* HC-SR04 trigger PC10 and echo PC11. */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_RESET);
  gpio.Pin = GPIO_PIN_10;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &gpio);

  gpio.Pin = GPIO_PIN_11;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &gpio);

  /* DWT cycle counter provides microsecond timing for the HC-SR04 echo. */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  obstacle_distance_cm = Ultrasonic_ReadDistanceCm();
  ultrasonic_sample_tick = HAL_GetTick();
}

void RobotSensors_Update(void)
{
  static const uint16_t line_pins[5] =
  {
    GPIO_PIN_13, GPIO_PIN_14, GPIO_PIN_15, GPIO_PIN_1, GPIO_PIN_2
  };
  uint32_t i;
  uint32_t now = HAL_GetTick();

  line_sensor_pattern = 0U;
  for (i = 0U; i < 5U; ++i)
  {
    GPIO_PinState state = HAL_GPIO_ReadPin(GPIOB, line_pins[i]);
#if LINE_SENSOR_ACTIVE_LOW
    if (state == GPIO_PIN_RESET)
#else
    if (state == GPIO_PIN_SET)
#endif
    {
      line_sensor_pattern |= (uint8_t)(1U << i);
    }
  }

  if ((uint32_t)(now - ultrasonic_sample_tick) >= ULTRASONIC_SAMPLE_PERIOD_MS)
  {
    obstacle_distance_cm = Ultrasonic_ReadDistanceCm();
    ultrasonic_sample_tick = HAL_GetTick();
  }
}

uint8_t RobotSensors_GetLinePattern(void)
{
  return line_sensor_pattern;
}

uint16_t RobotSensors_GetObstacleDistanceCm(void)
{
  return obstacle_distance_cm;
}

int16_t RobotSensors_GetLineError(void)
{
  int32_t weighted_sum = 0;
  uint32_t active_count = 0U;
  uint32_t i;

  /* No active sensor means the line is lost. All active sensors are centered. */
  if (line_sensor_pattern == 0U)
  {
    return INT16_MAX;
  }

  for (i = 0U; i < 5U; ++i)
  {
    if ((line_sensor_pattern & (1U << i)) != 0U)
    {
      weighted_sum += ((int32_t)i - 2) * 2;
      ++active_count;
    }
  }

  if (active_count == 0U)
  {
    return INT16_MAX;
  }

  return (int16_t)(weighted_sum / (int32_t)active_count);
}
