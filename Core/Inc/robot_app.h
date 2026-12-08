#ifndef ROBOT_APP_H
#define ROBOT_APP_H

#include "stm32f4xx_hal.h"

void RobotApp_Init(UART_HandleTypeDef *uart);
void RobotApp_Update(void);

#endif /* ROBOT_APP_H */
