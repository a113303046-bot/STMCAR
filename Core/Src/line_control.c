#include "main.h"
#include "line_control.h"
#include "motor_control.h"
#include "wheel_speed.h"

#define LINE_SENSOR_LEFT_MASK            0x03U
#define LINE_SENSOR_RIGHT_MASK           0x18U
#define LINE_DUTY_MIN_PERCENT            25U
#define LINE_DUTY_MAX_PERCENT            75U
#define LINE_EDGE_STEERING_DUTY           3
#define LINE_CORNER_SLOWDOWN_GAIN         1
#define LINE_PID_KP                       4.0f
#define LINE_PID_KI                       0.25f
#define LINE_PID_KD                       0.01f
#define LINE_PID_SAMPLE_TIME_SEC          0.01f
#define LINE_PID_INTEGRAL_LIMIT           10.0f
#define LINE_PID_OUTPUT_LIMIT             20.0f
#define LINE_SEARCH_STOP_BEFORE_REVERSE_MS 200U
#define LINE_SEARCH_REVERSE_MS            250U
#define LINE_SEARCH_INITIAL_SWEEP_MS      900U
#define LINE_SEARCH_SWEEP_MS              1800U
#define LINE_SEARCH_DUTY_PERCENT          50U
#define LINE_SEARCH_REVERSE_DUTY_PERCENT  43U

typedef enum
{
  LINE_SEARCH_PHASE_WAIT_REVERSE = 0,
  LINE_SEARCH_PHASE_REVERSE,
  LINE_SEARCH_PHASE_SWEEP
} LineSearchPhase;

static uint8_t line_search_active = 0U;
static LineSearchPhase line_search_phase = LINE_SEARCH_PHASE_WAIT_REVERSE;
static int8_t line_search_direction = -1;
static uint32_t line_search_phase_tick = 0U;
static uint32_t line_search_leg_tick = 0U;
static uint32_t line_search_leg_duration_ms = LINE_SEARCH_INITIAL_SWEEP_MS;
static float line_pid_integral = 0.0f;
static float line_pid_previous_error = 0.0f;
static uint8_t line_pid_initialized = 0U;

static uint8_t ClampLineDuty(int32_t duty)
{
  if (duty < LINE_DUTY_MIN_PERCENT) duty = LINE_DUTY_MIN_PERCENT;
  if (duty > LINE_DUTY_MAX_PERCENT) duty = LINE_DUTY_MAX_PERCENT;
  return (uint8_t)duty;
}

void LineControl_ResetController(void)
{
  line_pid_integral = 0.0f;
  line_pid_previous_error = 0.0f;
  line_pid_initialized = 0U;
}

void LineControl_ResetSearch(void)
{
  line_search_active = 0U;
  line_search_phase = LINE_SEARCH_PHASE_WAIT_REVERSE;
}

void LineControl_StartSearch(void)
{
  line_search_active = 1U;
  line_search_phase = LINE_SEARCH_PHASE_WAIT_REVERSE;
  line_search_phase_tick = HAL_GetTick();
  line_search_leg_duration_ms = LINE_SEARCH_INITIAL_SWEEP_MS;
  LineControl_ResetController();
  MotorControl_Stop();
}

uint8_t LineControl_IsSearching(void)
{
  return line_search_active;
}

void LineControl_UpdateSearchDirection(int16_t line_error)
{
  if (line_error != 0)
  {
    line_search_direction = (line_error < 0) ? -1 : 1;
  }
}

static void LineSearch_Command(void)
{
  int16_t duty = (int16_t)LINE_SEARCH_DUTY_PERCENT;
  int16_t fl = (line_search_direction < 0) ? -duty : duty;
  int16_t fr = (line_search_direction < 0) ? duty : -duty;
  int16_t rl = (line_search_direction < 0) ? -duty : duty;
  int16_t rr = (line_search_direction < 0) ? duty : -duty;
  const uint8_t reported_duties[4] =
  {
    LINE_SEARCH_DUTY_PERCENT, LINE_SEARCH_DUTY_PERCENT,
    LINE_SEARCH_DUTY_PERCENT, LINE_SEARCH_DUTY_PERCENT
  };

  WheelSpeed_SetReportedDuties(reported_duties);
  MotorControl_SetWheelSpeeds(fl, fr, rl, rr);
}

static void LineSearch_ReverseCommand(void)
{
  int16_t duty = (int16_t)LINE_SEARCH_REVERSE_DUTY_PERCENT;
  const uint8_t reported_duties[4] =
  {
    LINE_SEARCH_REVERSE_DUTY_PERCENT, LINE_SEARCH_REVERSE_DUTY_PERCENT,
    LINE_SEARCH_REVERSE_DUTY_PERCENT, LINE_SEARCH_REVERSE_DUTY_PERCENT
  };

  WheelSpeed_SetReportedDuties(reported_duties);
  MotorControl_SetWheelSpeeds(-duty, -duty, -duty, -duty);
}

void LineControl_UpdateSearch(void)
{
  uint32_t search_now = HAL_GetTick();

  if (line_search_active == 0U)
  {
    return;
  }

  if (line_search_phase == LINE_SEARCH_PHASE_WAIT_REVERSE)
  {
    if ((uint32_t)(search_now - line_search_phase_tick) >=
        LINE_SEARCH_STOP_BEFORE_REVERSE_MS)
    {
      LineSearch_ReverseCommand();
      line_search_phase = LINE_SEARCH_PHASE_REVERSE;
      line_search_phase_tick = HAL_GetTick();
    }
  }
  else if (line_search_phase == LINE_SEARCH_PHASE_REVERSE)
  {
    if ((uint32_t)(search_now - line_search_phase_tick) >= LINE_SEARCH_REVERSE_MS)
    {
      MotorControl_Stop();
      line_search_phase = LINE_SEARCH_PHASE_SWEEP;
      LineSearch_Command();
      line_search_leg_tick = HAL_GetTick();
    }
  }
  else if ((line_search_phase == LINE_SEARCH_PHASE_SWEEP) &&
           ((uint32_t)(search_now - line_search_leg_tick) >=
            line_search_leg_duration_ms))
  {
    line_search_direction = (int8_t)-line_search_direction;
    LineSearch_Command();
    line_search_leg_duration_ms = LINE_SEARCH_SWEEP_MS;
    line_search_leg_tick = HAL_GetTick();
  }
}

void LineControl_Follow(int16_t line_error, uint8_t sensor_pattern,
                        const uint8_t base_duties[4])
{
  int32_t error_magnitude = (line_error < 0) ? -(int32_t)line_error : line_error;
  float error = (float)line_error;
  float integral_candidate = line_pid_integral + error * LINE_PID_SAMPLE_TIME_SEC;
  float derivative = 0.0f;
  float steering_output;
  int32_t steering;
  int32_t corner_slowdown = error_magnitude * LINE_CORNER_SLOWDOWN_GAIN;
  uint8_t duties[4];

  if (integral_candidate > LINE_PID_INTEGRAL_LIMIT)
  {
    integral_candidate = LINE_PID_INTEGRAL_LIMIT;
  }
  else if (integral_candidate < -LINE_PID_INTEGRAL_LIMIT)
  {
    integral_candidate = -LINE_PID_INTEGRAL_LIMIT;
  }

  if (line_pid_initialized != 0U)
  {
    derivative = (error - line_pid_previous_error) / LINE_PID_SAMPLE_TIME_SEC;
  }
  else
  {
    line_pid_initialized = 1U;
  }

  steering_output = LINE_PID_KP * error +
                    LINE_PID_KI * integral_candidate +
                    LINE_PID_KD * derivative;
  if (steering_output > LINE_PID_OUTPUT_LIMIT)
  {
    steering_output = LINE_PID_OUTPUT_LIMIT;
  }
  else if (steering_output < -LINE_PID_OUTPUT_LIMIT)
  {
    steering_output = -LINE_PID_OUTPUT_LIMIT;
  }

  line_pid_integral = integral_candidate;
  line_pid_previous_error = error;
  steering = (int32_t)((steering_output >= 0.0f) ?
                       (steering_output + 0.5f) : (steering_output - 0.5f));

  /* If one outer sensor pair loses the line, nudge toward the side still on it. */
  if (((sensor_pattern & LINE_SENSOR_LEFT_MASK) == 0U) &&
      ((sensor_pattern & LINE_SENSOR_RIGHT_MASK) != 0U))
  {
    if (steering < LINE_EDGE_STEERING_DUTY)
    {
      steering = LINE_EDGE_STEERING_DUTY;
    }
  }
  else if (((sensor_pattern & LINE_SENSOR_RIGHT_MASK) == 0U) &&
           ((sensor_pattern & LINE_SENSOR_LEFT_MASK) != 0U))
  {
    if (steering > -LINE_EDGE_STEERING_DUTY)
    {
      steering = -LINE_EDGE_STEERING_DUTY;
    }
  }

  duties[0] = ClampLineDuty((int32_t)base_duties[0] - corner_slowdown + steering);
  duties[1] = ClampLineDuty((int32_t)base_duties[1] - corner_slowdown - steering);
  duties[2] = ClampLineDuty((int32_t)base_duties[2] - corner_slowdown + steering);
  duties[3] = ClampLineDuty((int32_t)base_duties[3] - corner_slowdown - steering);

  WheelSpeed_SetReportedDuties(duties);
  MotorControl_SetWheelSpeeds(duties[0], duties[1], duties[2], duties[3]);
}
