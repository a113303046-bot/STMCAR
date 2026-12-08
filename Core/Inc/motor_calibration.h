#ifndef MOTOR_CALIBRATION_H
#define MOTOR_CALIBRATION_H

#include <stdint.h>
#include "stm32f4xx_hal.h"

void MotorCalibration_Init(UART_HandleTypeDef *uart);
void MotorCalibration_Start(void);
void MotorCalibration_Abort(void);
void MotorCalibration_Update(uint8_t sample_updated);
uint8_t MotorCalibration_IsActive(void);

#endif /* MOTOR_CALIBRATION_H */
