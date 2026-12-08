#include "robot_telemetry.h"
#include "wheel_speed.h"
#include <stdio.h>
#include <stddef.h>

static UART_HandleTypeDef *telemetry_uart = NULL;

void RobotTelemetry_Init(UART_HandleTypeDef *uart)
{
  telemetry_uart = uart;
}

uint8_t RobotTelemetry_TryReadByte(uint8_t *value)
{
  return (HAL_UART_Receive(telemetry_uart, value, 1U, 0U) == HAL_OK) ? 1U : 0U;
}

void RobotTelemetry_SendStatus(const char *status, uint8_t line_pattern,
                               uint16_t obstacle_distance_cm)
{
  char line[180];
  int length;
  uint8_t reported_duties[4];
  uint32_t speeds[4];
  uint32_t i;

  for (i = 0U; i < 4U; ++i)
  {
    speeds[i] = WheelSpeed_GetCountsPerSecond(i);
  }
  WheelSpeed_GetReportedDuties(reported_duties);

  if (obstacle_distance_cm == 0xFFFFU)
  {
    length = snprintf(line, sizeof(line),
                      "%s BLACK=%u%u%u%u%u US=--cm TARGET=%lu V=%lu,%lu,%lu,%lu c/s PWM=%u,%u,%u,%u%%\r\n",
                      status,
                      (unsigned int)(line_pattern & 1U),
                      (unsigned int)((line_pattern >> 1) & 1U),
                      (unsigned int)((line_pattern >> 2) & 1U),
                      (unsigned int)((line_pattern >> 3) & 1U),
                      (unsigned int)((line_pattern >> 4) & 1U),
                      (unsigned long)WheelSpeed_GetTargetCountsPerSecond(),
                      (unsigned long)speeds[0], (unsigned long)speeds[1],
                      (unsigned long)speeds[2], (unsigned long)speeds[3],
                      (unsigned int)reported_duties[0],
                      (unsigned int)reported_duties[1],
                      (unsigned int)reported_duties[2],
                      (unsigned int)reported_duties[3]);
  }
  else
  {
    length = snprintf(line, sizeof(line),
                      "%s BLACK=%u%u%u%u%u US=%ucm TARGET=%lu V=%lu,%lu,%lu,%lu c/s PWM=%u,%u,%u,%u%%\r\n",
                      status,
                      (unsigned int)(line_pattern & 1U),
                      (unsigned int)((line_pattern >> 1) & 1U),
                      (unsigned int)((line_pattern >> 2) & 1U),
                      (unsigned int)((line_pattern >> 3) & 1U),
                      (unsigned int)((line_pattern >> 4) & 1U),
                      (unsigned int)obstacle_distance_cm,
                      (unsigned long)WheelSpeed_GetTargetCountsPerSecond(),
                      (unsigned long)speeds[0], (unsigned long)speeds[1],
                      (unsigned long)speeds[2], (unsigned long)speeds[3],
                      (unsigned int)reported_duties[0],
                      (unsigned int)reported_duties[1],
                      (unsigned int)reported_duties[2],
                      (unsigned int)reported_duties[3]);
  }

  if ((length > 0) && ((size_t)length < sizeof(line)))
  {
    (void)HAL_UART_Transmit(telemetry_uart, (uint8_t *)line,
                            (uint16_t)length, 100U);
  }
}
