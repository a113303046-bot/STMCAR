#ifndef ROBOT_SENSORS_H
#define ROBOT_SENSORS_H

#include <stdint.h>

void RobotSensors_Init(void);
void RobotSensors_Update(void);
uint8_t RobotSensors_GetLinePattern(void);
uint16_t RobotSensors_GetObstacleDistanceCm(void);
int16_t RobotSensors_GetLineError(void);

#endif /* ROBOT_SENSORS_H */
