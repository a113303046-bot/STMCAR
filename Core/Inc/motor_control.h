#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void MotorControl_Init(void);
void MotorControl_ForwardLowSpeed(void);
void MotorControl_ReverseLowSpeed(void);
void MotorControl_StrafeLeftLowSpeed(void);
void MotorControl_StrafeRightLowSpeed(void);
void MotorControl_SetWheelDutyPercent(uint8_t fl, uint8_t fr,
                                      uint8_t rl, uint8_t rr);
void MotorControl_SetWheelSpeeds(int16_t fl, int16_t fr,
                                 int16_t rl, int16_t rr);
void MotorControl_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CONTROL_H */
