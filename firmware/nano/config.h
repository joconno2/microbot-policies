// Settings for the motor board (Arduino Nano or Uno). Edit this file, not the sketch.
// After any change, upload the sketch again.
#ifndef MICROBOT_NANO_CONFIG_H
#define MICROBOT_NANO_CONFIG_H

// ---- 1. Which kind of motor driver do you have? ------------------------------
//
//   DRIVER_IN_IN     Two input pins per motor. Speed goes on one pin while the
//                    other stays low; swap them to reverse.
//                    Boards: DRV8833, L9110S (HG7881), MX1508, TB6612 with its
//                    PWMA and PWMB pins tied to 5 V.
//
//   DRIVER_PWM_DIR   One speed pin and two direction pins per motor.
//                    Boards: L298N (ENA, IN1, IN2), TB6612 (PWMA, AIN1, AIN2).
//
//   DRIVER_PWM_ONLY  One speed pin per motor, through a transistor or MOSFET.
//                    The motor only turns one way, so the robot cannot reverse
//                    or spin on the spot.
#define DRIVER_IN_IN 1
#define DRIVER_PWM_DIR 2
#define DRIVER_PWM_ONLY 3

#define MOTOR_DRIVER DRIVER_IN_IN

// ---- 2. Which Nano pins go to the driver? -------------------------------------
//
// One {a, b, c} group per motor. Motor 0 is the LEFT wheel, motor 1 the RIGHT.
//
//   DRIVER_IN_IN:    {IN1, IN2, 0}     both must be PWM pins
//   DRIVER_PWM_DIR:  {PWM, DIR1, DIR2} only the first must be a PWM pin
//   DRIVER_PWM_ONLY: {PWM, 0, 0}
//
// PWM pins on a Nano or Uno are 3, 5, 6, 9, 10 and 11. Use 3, 9, 10 and 11 for
// motor speed. Pins 5 and 6 run their PWM twice as fast as the others, and a
// motor on 5 or 6 will not match one on the other pins at low speed.
//
// Do not use pins 0 and 1 (USB), 2 (commands from the camera board), 4, or 13.
//
// Examples:
//   DRV8833 or L9110S:  { {9, 10, 0}, {3, 11, 0} }
//   L298N or TB6612:    { {9, 7, 8},  {3, 5, 6} }     ENA=9 IN1=7 IN2=8, ENB=3 IN3=5 IN4=6
//   two transistors:    { {9, 0, 0},  {3, 0, 0} }
#define N_MOTORS 2
#define MOTOR_PINS { {9, 10, 0}, {3, 11, 0} }

// ---- 3. Does a wheel turn the wrong way? ---------------------------------------
// Change that wheel's entry to -1. `python -m microbot checkup` tells you which.
#define MOTOR_SIGN { 1, 1 }

// ---- 4. How much power do the motors need to start moving? ---------------------
// Commands run from -127 to 127. Anything smaller than DEADBAND stops the motor.
// Above it, the PWM duty runs from MIN_PWM up to 255 (full power).
// If the robot hums but does not move at small commands, raise MIN_PWM.
// If it lurches at the smallest command, lower it.
#define DEADBAND 10
#define MIN_PWM 60

// ---- 5. Things you rarely need to change ---------------------------------------

// Commands from the camera board arrive on this pin.
#define LINK_RX_PIN 2
// Nothing is wired to this pin, but the serial library needs one set aside.
#define LINK_TX_PIN 4
#define LINK_BAUD 19200 // must equal MOTOR_BAUD in the camera board's config.h

// The motors stop if no command arrives for this many milliseconds, so a
// crashed or unplugged camera board cannot leave the robot driving.
#define WATCHDOG_MS 300

#endif
