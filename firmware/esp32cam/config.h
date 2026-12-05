// Settings for the camera board. Edit this file, not the sketch.
// After any change, upload the sketch again.
#ifndef MICROBOT_CONFIG_H
#define MICROBOT_CONFIG_H

// ---- 1. Which camera board do you have? ------------------------------------
#define BOARD_AI_THINKER 1 // AI-Thinker ESP32-CAM, and the many boards sold as "ESP32-CAM"
#define BOARD_WROVER_KIT 2 // Espressif ESP32-WROVER-KIT, Freenove ESP32-WROVER CAM
#define BOARD_XIAO_S3 3    // Seeed Studio XIAO ESP32S3 Sense
#define BOARD_S3_EYE 4     // Espressif ESP32-S3-EYE, Freenove ESP32-S3-WROOM CAM
#define BOARD_CUSTOM 99    // anything else: fill in the pins at the end of boards.h

#define BOARD BOARD_AI_THINKER

// ---- 2. Wi-Fi --------------------------------------------------------------
// 1: the robot makes its own Wi-Fi network. Join it from the laptop; the
//    robot's address is then 192.168.4.1. Works anywhere. This is the default.
// 0: the robot joins an existing network (home router, phone hotspot). Its
//    address is printed on the serial monitor at 115200 baud after a reset.
// The network name and password are in secrets.h either way.
#define WIFI_AP_MODE 1

// ---- 3. Camera orientation -------------------------------------------------
// Set to 1 if the picture from `python -m microbot frame` is upside down
// or mirrored.
#define CAM_VFLIP 0
#define CAM_HMIRROR 0

// ---- 4. Things you rarely need to change -----------------------------------

// The pin that carries motor commands to the Nano. Each board has a default
// in boards.h. Uncomment to use a different pin.
// #define MOTOR_TX_PIN 13
#define MOTOR_BAUD 19200 // must equal LINK_BAUD in the Nano's config.h

// Motors the Nano drives. A two-wheeled robot has 2.
#define N_MOTORS 2

// The policy reads a 160x120 gray picture. Leave these alone unless you also
// change frame_w and frame_h on the Python side.
#define FRAME_W 160
#define FRAME_H 120
#define FRAME_SIZE FRAMESIZE_QQVGA

// 1 freezes exposure and gain two seconds after power-on. Try it if the
// picture brightness visibly pumps up and down while the robot moves.
#define LOCK_EXPOSURE 0

// 1 starts the policy saved with `deploy --save` a few seconds after
// power-on, with no laptop. The robot will drive off as soon as it boots.
#define AUTORUN_ON_BOOT 0
#define AUTORUN_DELAY_MS 5000
#define AUTORUN_PERIOD_MS 100

#include "boards.h"

#endif
