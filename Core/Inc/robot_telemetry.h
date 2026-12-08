#ifndef ROBOT_TELEMETRY_H
#define ROBOT_TELEMETRY_H

#include <stdint.h>
#include "stm32f4xx_hal.h"

void RobotTelemetry_Init(UART_HandleTypeDef *uart);
uint8_t RobotTelemetry_TryReadByte(uint8_t *value);
void RobotTelemetry_SendStatus(const char *status, uint8_t line_pattern,
                               uint16_t obstacle_distance_cm);

#endif /* ROBOT_TELEMETRY_H */
