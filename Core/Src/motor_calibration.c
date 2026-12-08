#include "main.h"
#include "motor_calibration.h"
#include "motor_control.h"
#include "robot_config.h"
#include "wheel_speed.h"
#include <stdio.h>
#include <stddef.h>

#define CALIBRATION_PWM_MIN      30U
#define CALIBRATION_PWM_STEP     5U
#define CALIBRATION_SETTLE_MS    300U

static UART_HandleTypeDef *calibration_uart = NULL;
static uint8_t calibration_active = 0U;
static uint8_t calibration_wheel = 0U;
static uint8_t calibration_step = 0U;
static uint8_t calibration_samples = 0U;
static uint32_t calibration_step_tick = 0U;
static uint64_t calibration_speed_sum[4] = {0U, 0U, 0U, 0U};

static void Calibration_StartStep(void)
{
  int16_t wheel_commands[4] = {0, 0, 0, 0};
  uint8_t duty = (uint8_t)(CALIBRATION_PWM_MIN +
                           calibration_step * CALIBRATION_PWM_STEP);
  uint32_t i;

  wheel_commands[calibration_wheel] = (int16_t)duty;
  MotorControl_SetWheelSpeeds(wheel_commands[0], wheel_commands[1],
                              wheel_commands[2], wheel_commands[3]);
  for (i = 0U; i < 4U; ++i)
  {
    calibration_speed_sum[i] = 0U;
  }
  calibration_samples = 0U;
  calibration_step_tick = HAL_GetTick();
  WheelSpeed_ResetSampleBaseline();
}

void MotorCalibration_Init(UART_HandleTypeDef *uart)
{
  calibration_uart = uart;
}

void MotorCalibration_Start(void)
{
  static const char message[] =
      "FF,WHEEL,PWM,CPS; sequence FL,FR,RL,RR; PWM 30..70 step 5; raise wheels\r\n";
  uint32_t i;

  calibration_active = 1U;
  calibration_wheel = 0U;
  calibration_step = 0U;
  WheelSpeed_ResetReference();
  MotorControl_Stop();
  for (i = 0U; i < 4U; ++i)
  {
    calibration_speed_sum[i] = 0U;
  }
  (void)HAL_UART_Transmit(calibration_uart, (uint8_t *)message,
                          (uint16_t)(sizeof(message) - 1U), 100U);
  Calibration_StartStep();
}

void MotorCalibration_Abort(void)
{
  static const char message[] = "FF,ABORT\r\n";

  MotorControl_Stop();
  calibration_active = 0U;
  (void)HAL_UART_Transmit(calibration_uart, (uint8_t *)message,
                          (uint16_t)(sizeof(message) - 1U), 100U);
}

uint8_t MotorCalibration_IsActive(void)
{
  return calibration_active;
}

void MotorCalibration_Update(uint8_t sample_updated)
{
  uint32_t now = HAL_GetTick();

  if ((sample_updated == 0U) ||
      ((uint32_t)(now - calibration_step_tick) < CALIBRATION_SETTLE_MS))
  {
    return;
  }

  calibration_speed_sum[calibration_wheel] +=
      WheelSpeed_GetCountsPerSecond(calibration_wheel);
  ++calibration_samples;

  if (calibration_samples >= CALIBRATION_SAMPLE_COUNT)
  {
    static const char * const wheel_names[4] = {"FL", "FR", "RL", "RR"};
    uint8_t duty = (uint8_t)(CALIBRATION_PWM_MIN +
                             calibration_step * CALIBRATION_PWM_STEP);
    char row[96];
    int length = snprintf(row, sizeof(row), "FF,%s,%u,%lu\r\n",
                          wheel_names[calibration_wheel], (unsigned int)duty,
                          (unsigned long)(calibration_speed_sum[calibration_wheel] /
                                          calibration_samples));

    if ((length > 0) && ((size_t)length < sizeof(row)))
    {
      (void)HAL_UART_Transmit(calibration_uart, (uint8_t *)row,
                              (uint16_t)length, 100U);
    }

    ++calibration_step;
    if (calibration_step >= FEEDFORWARD_POINT_COUNT)
    {
      calibration_step = 0U;
      ++calibration_wheel;
    }

    if (calibration_wheel >= 4U)
    {
      static const char done[] = "FF,DONE\r\n";
      MotorControl_Stop();
      calibration_active = 0U;
      (void)HAL_UART_Transmit(calibration_uart, (uint8_t *)done,
                              (uint16_t)(sizeof(done) - 1U), 100U);
    }
    else
    {
      Calibration_StartStep();
    }
  }
}
