#include "main.h"
#include "user_button.h"

#define BUTTON_DEBOUNCE_MS 30U

uint8_t UserButton_GetPressedEvent(void)
{
  static uint8_t initialized = 0U;
  static uint8_t last_raw_pressed = 0U;
  static uint8_t stable_pressed = 0U;
  static uint32_t raw_changed_tick = 0U;
  uint8_t raw_pressed;
  uint32_t now = HAL_GetTick();

  /* The Nucleo B1 button is active low; debounce both press and release. */
  raw_pressed = (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET);

  if (initialized == 0U)
  {
    initialized = 1U;
    last_raw_pressed = raw_pressed;
    stable_pressed = raw_pressed;
    raw_changed_tick = now;
    return 0U;
  }

  if (raw_pressed != last_raw_pressed)
  {
    last_raw_pressed = raw_pressed;
    raw_changed_tick = now;
  }

  if ((raw_pressed != stable_pressed) &&
      ((now - raw_changed_tick) >= BUTTON_DEBOUNCE_MS))
  {
    stable_pressed = raw_pressed;
    return stable_pressed; /* Report only the debounced press edge. */
  }

  return 0U;
}
