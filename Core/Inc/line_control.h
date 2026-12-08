#ifndef LINE_CONTROL_H
#define LINE_CONTROL_H

#include <stdint.h>

void LineControl_ResetController(void);
void LineControl_ResetSearch(void);
void LineControl_StartSearch(void);
uint8_t LineControl_IsSearching(void);
void LineControl_UpdateSearch(void);
void LineControl_UpdateSearchDirection(int16_t line_error);
void LineControl_Follow(int16_t line_error, uint8_t sensor_pattern,
                        const uint8_t base_duties[4]);

#endif /* LINE_CONTROL_H */
