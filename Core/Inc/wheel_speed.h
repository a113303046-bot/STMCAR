#ifndef WHEEL_SPEED_H
#define WHEEL_SPEED_H

#include <stdint.h>

void WheelSpeed_Init(void);
void WheelSpeed_ResetController(void);
void WheelSpeed_ResetReference(void);
void WheelSpeed_ResetSampleBaseline(void);
uint8_t WheelSpeed_Update(uint8_t apply_pid);
uint32_t WheelSpeed_GetTargetCountsPerSecond(void);
uint32_t WheelSpeed_GetCountsPerSecond(uint32_t wheel);
void WheelSpeed_GetBaseDuties(uint8_t duties[4]);
void WheelSpeed_GetReportedDuties(uint8_t duties[4]);
void WheelSpeed_SetReportedDuties(const uint8_t duties[4]);

#endif /* WHEEL_SPEED_H */
