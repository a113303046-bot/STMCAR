#include "main.h"
#include "line_control.h"
#include "motor_calibration.h"
#include "motor_control.h"
#include "robot_app.h"
#include "robot_sensors.h"
#include "robot_telemetry.h"
#include "user_button.h"
#include "wheel_speed.h"

#define ULTRASONIC_STOP_DISTANCE_CM 20U
#define LINE_CONTROL_PERIOD_MS      10U

static uint8_t robot_running = 0U;
static uint32_t line_control_tick = 0U;
static const char *drive_status = "PAUSED";

void RobotApp_Init(UART_HandleTypeDef *uart)
{
  MotorControl_Init();
  WheelSpeed_Init();
  RobotSensors_Init();
  RobotTelemetry_Init(uart);
  MotorCalibration_Init(uart);
}

static void RobotApp_HandleSerialCommand(void)
{
  uint8_t serial_byte;

  if (RobotTelemetry_TryReadByte(&serial_byte) == 0U)
  {
    return;
  }

  if (((serial_byte == 'c') || (serial_byte == 'C')) &&
      (MotorCalibration_IsActive() == 0U))
  {
    robot_running = 0U;
    LineControl_ResetSearch();
    drive_status = "CALIBRATION";
    MotorCalibration_Start();
  }
  else if (((serial_byte == 'x') || (serial_byte == 'X')) &&
           (MotorCalibration_IsActive() != 0U))
  {
    MotorCalibration_Abort();
    drive_status = "PAUSED";
  }
}

static void RobotApp_UpdateCalibration(void)
{
  uint8_t sample_updated = WheelSpeed_Update(0U);

  MotorCalibration_Update(sample_updated);
  if (MotorCalibration_IsActive() == 0U)
  {
    drive_status = "PAUSED";
  }
}

static void RobotApp_HandleButton(uint32_t now)
{
  if (UserButton_GetPressedEvent() == 0U)
  {
    return;
  }

  if (robot_running != 0U)
  {
    robot_running = 0U;
    LineControl_ResetSearch();
    drive_status = "PAUSED";
    LineControl_ResetController();
    MotorControl_Stop();
  }
  else
  {
    robot_running = 1U;
    LineControl_ResetSearch();
    line_control_tick = now - LINE_CONTROL_PERIOD_MS;
    LineControl_ResetController();
    WheelSpeed_ResetController();
  }
}

static uint8_t RobotApp_UpdateDriveState(int16_t line_error,
                                         uint8_t *equalize_wheel_speeds)
{
  uint16_t obstacle_distance_cm = RobotSensors_GetObstacleDistanceCm();

  *equalize_wheel_speeds = 0U;
  if (robot_running == 0U)
  {
    LineControl_ResetSearch();
    drive_status = "PAUSED";
    return 0U;
  }

  if ((obstacle_distance_cm != 0xFFFFU) &&
      (obstacle_distance_cm <= ULTRASONIC_STOP_DISTANCE_CM))
  {
    drive_status = "OBSTACLE";
    LineControl_ResetSearch();
    LineControl_ResetController();
    MotorControl_Stop();
    return 0U;
  }

  if (line_error == INT16_MAX)
  {
    drive_status = "SEARCH";
    if (LineControl_IsSearching() == 0U)
    {
      LineControl_StartSearch();
    }
    return 0U;
  }

  drive_status = "FOLLOWING";
  LineControl_UpdateSearchDirection(line_error);
  LineControl_ResetSearch();
  *equalize_wheel_speeds = (line_error == 0) ? 1U : 0U;
  return 1U;
}

void RobotApp_Update(void)
{
  uint32_t now = HAL_GetTick();
  int16_t line_error;
  uint8_t should_follow_line;
  uint8_t equalize_wheel_speeds;
  uint8_t sample_updated;
  uint8_t base_duties[4];

  RobotSensors_Update();
  RobotApp_HandleSerialCommand();

  if (MotorCalibration_IsActive() != 0U)
  {
    RobotApp_UpdateCalibration();
    return;
  }

  RobotApp_HandleButton(now);
  line_error = RobotSensors_GetLineError();
  should_follow_line = RobotApp_UpdateDriveState(line_error,
                                                  &equalize_wheel_speeds);

  sample_updated = WheelSpeed_Update(equalize_wheel_speeds);
  if (sample_updated != 0U)
  {
    RobotTelemetry_SendStatus(drive_status,
                              RobotSensors_GetLinePattern(),
                              RobotSensors_GetObstacleDistanceCm());
  }

  if ((should_follow_line != 0U) &&
      ((uint32_t)(now - line_control_tick) >= LINE_CONTROL_PERIOD_MS))
  {
    WheelSpeed_GetBaseDuties(base_duties);
    LineControl_Follow(line_error, RobotSensors_GetLinePattern(), base_duties);
    line_control_tick = HAL_GetTick();
  }
  else if (LineControl_IsSearching() != 0U)
  {
    LineControl_UpdateSearch();
  }
}
