# Mecanum low speed control

## Code layout

- `Core/Src/main.c` initializes the STM32 clock and generated peripherals.
- `Core/Src/robot_app.c` coordinates the run/pause state and update loop.
- `Core/Src/robot_sensors.c` reads the line sensors and HC-SR04 distance.
- `Core/Src/wheel_speed.c` reads the encoders and controls wheel speed.
- `Core/Src/line_control.c` handles line following and line-loss search.
- `Core/Src/motor_calibration.c` streams feed-forward calibration data.
- `Core/Src/robot_telemetry.c` handles UART commands and status output.
- `Core/Src/user_button.c` debounces the Nucleo B1 button.
- `Core/Src/motor_control.c` owns motor direction pins and PWM outputs.

## Motor wiring

This project uses the wiring map from the supplied L298N guide. Motor outputs
are controlled independently by four TIM1 PWM channels and eight direction
GPIOs.

| Wheel | PWM / L298N enable | Direction input 1 | Direction input 2 |
| --- | --- | --- | --- |
| FL | PA11 / TIM1_CH4 / ENA | PC0 / IN1 | PC1 / IN2 |
| FR | PA10 / TIM1_CH3 / ENB | PC2 / IN3 | PC3 / IN4 |
| RR | PA8 / TIM1_CH1 / ENA | PB9 / IN1 | PB8 / IN2 |
| RL | PA9 / TIM1_CH2 / ENB | PC9 / IN3 | PC8 / IN4 |

## Operation

After reset, the robot is stopped. Press the STM32 Nucleo blue B1 button to
start or pause line following. The five TCRT5000 outputs are read from left to
right on PB13, PB14, PB15, PB1, and PB2. A detected black line is represented
by `1` in the terminal's `BLACK=xxxxx` field. The firmware treats a low sensor
output as black; change `LINE_SENSOR_ACTIVE_LOW` in
`Core/Src/robot_sensors.c` if your module uses the opposite polarity.

When a sensor sees black, its position contributes to the line error. The
controller steers to keep the line centered and reduces wheel duty as the
measured offset grows. If all sensors lose the line, the motors stop briefly,
then the line-search routine reverses and sweeps to find it. When all five
sensors report black, their average position is centered and the robot
continues straight.

Line steering updates at a 10 ms interval. Its PID settings are in
`Core/Src/line_control.c`: `Kp=4.0`, `Ki=0.25`, `Kd=0.01`, integral limit
10, and output limit 20 duty points. The controller also applies a small
edge-steering correction and reduces duty in tighter turns. Line-follow duties
are clamped to 25–75 percent.

The line-search routine waits 200 ms, reverses at 43% PWM for 250 ms, then
alternates pivot-search legs at 50% PWM. The first leg lasts 900 ms; following
legs last 1800 ms. Search and steering logic are both in
`Core/Src/line_control.c`.

The HC-SR04 uses PC10 for Trig and PC11 for Echo. A valid reading of 20 cm or
less stops the motors until the obstacle clears; the B1 run state remains
active. Distance is sampled every 100 ms.

## Wheel speed and calibration

TIM1 PWM runs at 1 kHz. On each B1 start or resume, the wheel-speed controller
starts from 43% duty and learns a shared counts-per-second target from five
consecutive valid samples while all wheels are moving. It applies per-wheel PID
correction on centered straight sections; steering corrections temporarily
override equal-speed control.

To collect PWM-to-speed calibration data, safely raise all wheels and send
`C` in Tera Term. The firmware tests one wheel at a time in FL, FR, RL, RR
order. For each wheel it applies 30% PWM, then increases by 5% through 70%,
and prints rows as `FF,WHEEL,PWM,CPS`. Each row averages five 100 ms samples
after a 300 ms settling period. Send `X` to abort. Copy the 36 `FF` rows into
the per-wheel `wheel_feedforward_counts_per_second` table in
`Core/Src/wheel_speed.c`, in PWM order 30, 35, ..., 70. Set
`FEEDFORWARD_TABLE_VALID` to `1U` after filling the table.

The live terminal line is sent over USART2 at 115200 baud and reports state,
line bits, distance, target counts/s, measured wheel counts/s, and commanded
PWM duty. In Tera Term, select **Serial** and the Nucleo ST-LINK virtual COM
port. Under **Setup > Serial port**, set 115200 baud, 8 data bits, no parity,
1 stop bit, and flow control **none**. The speed line refreshes every 100 ms.

## Sensor and encoder connections

Connect the module's five digital outputs (DO/S1-S5) left to right as follows:

| Sensor | Leftmost | 2 | Center | 4 | Rightmost |
| --- | --- | --- | --- | --- | --- |
| Module output | OUT1 | OUT2 | OUT3 | OUT4 | OUT5 |
| STM32 pin | PB13 | PB14 | PB15 | PB1 | PB2 |

Adjust the module's trim potentiometers until `BLACK=xxxxx` changes as the
sensor array crosses the track. The five outputs and STM32 must share ground.

The encoder input map used by `WheelSpeed_Init()` is:

| Wheel | Timer | Channel A | Channel B |
| --- | --- | --- | --- |
| FL | TIM2 | PA15 | PB3 |
| FR | TIM5 | PA0 | PA1 |
| RL | TIM4 | PB6 | PB7 |
| RR | TIM3 | PA6 | PA7 |

Connect the encoder outputs and board power/ground to these pins. PB3 is used
as an encoder input, so SWO trace is unavailable while this firmware runs. The
`.ioc` file does not configure the encoder timer channels;
`WheelSpeed_Init()` configures them directly.

Power the HC-SR04 and TCRT5000 board from the documented 5 V supply and share
ground with the Nucleo. HC-SR04 Echo is 5 V; put a divider or level shifter
between Echo and PC11. Verify the TCRT5000 output voltage and level-shift any
5 V output before it reaches the STM32.

`MotorControl_Init()` in `Core/Src/motor_control.c` configures the motor GPIOs
and TIM1 directly in firmware. Before powering the motors, remove the ENA/ENB
jumpers on both L298N boards; PWM must go to the enable pin, not the adjacent
+5 V pin. Keep the wheels off the floor for the first test. If any wheel's
electrical forward polarity is reversed, set its corresponding
`MOTOR_*_INVERT_DIRECTION` flag in `motor_control.c` to `1U`.
