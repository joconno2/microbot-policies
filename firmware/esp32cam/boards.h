// Camera pin maps for the boards config.h can select. The numbers are the
// ones in the CameraWebServer example that ships with the esp32 Arduino core.
//
// To add a board: pick BOARD_CUSTOM in config.h and fill in the last block
// from your board's documentation or from that example's camera_pins.h.
#ifndef BOARDS_H
#define BOARDS_H

#if BOARD == BOARD_AI_THINKER
#define CAM_PIN_PWDN 32
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 0
#define CAM_PIN_SIOD 26
#define CAM_PIN_SIOC 27
#define CAM_PIN_D7 35
#define CAM_PIN_D6 34
#define CAM_PIN_D5 39
#define CAM_PIN_D4 36
#define CAM_PIN_D3 21
#define CAM_PIN_D2 19
#define CAM_PIN_D1 18
#define CAM_PIN_D0 5
#define CAM_PIN_VSYNC 25
#define CAM_PIN_HREF 23
#define CAM_PIN_PCLK 22
#define DEFAULT_MOTOR_TX_PIN 14 // header pin "IO14"; free while the SD card slot is empty

#elif BOARD == BOARD_WROVER_KIT
#define CAM_PIN_PWDN -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 21
#define CAM_PIN_SIOD 26
#define CAM_PIN_SIOC 27
#define CAM_PIN_D7 35
#define CAM_PIN_D6 34
#define CAM_PIN_D5 39
#define CAM_PIN_D4 36
#define CAM_PIN_D3 19
#define CAM_PIN_D2 18
#define CAM_PIN_D1 5
#define CAM_PIN_D0 4
#define CAM_PIN_VSYNC 25
#define CAM_PIN_HREF 23
#define CAM_PIN_PCLK 22
#define DEFAULT_MOTOR_TX_PIN 14

#elif BOARD == BOARD_XIAO_S3
#define CAM_PIN_PWDN -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 10
#define CAM_PIN_SIOD 40
#define CAM_PIN_SIOC 39
#define CAM_PIN_D7 48
#define CAM_PIN_D6 11
#define CAM_PIN_D5 12
#define CAM_PIN_D4 14
#define CAM_PIN_D3 16
#define CAM_PIN_D2 18
#define CAM_PIN_D1 17
#define CAM_PIN_D0 15
#define CAM_PIN_VSYNC 38
#define CAM_PIN_HREF 47
#define CAM_PIN_PCLK 13
#define DEFAULT_MOTOR_TX_PIN 43 // the pad marked D6 / TX

#elif BOARD == BOARD_S3_EYE
#define CAM_PIN_PWDN -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 15
#define CAM_PIN_SIOD 4
#define CAM_PIN_SIOC 5
#define CAM_PIN_D7 16
#define CAM_PIN_D6 17
#define CAM_PIN_D5 18
#define CAM_PIN_D4 12
#define CAM_PIN_D3 10
#define CAM_PIN_D2 8
#define CAM_PIN_D1 9
#define CAM_PIN_D0 11
#define CAM_PIN_VSYNC 6
#define CAM_PIN_HREF 7
#define CAM_PIN_PCLK 13
#define DEFAULT_MOTOR_TX_PIN 14

#elif BOARD == BOARD_CUSTOM
// Fill these in for your board. -1 means "not connected".
#define CAM_PIN_PWDN -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK 0
#define CAM_PIN_SIOD 0
#define CAM_PIN_SIOC 0
#define CAM_PIN_D7 0
#define CAM_PIN_D6 0
#define CAM_PIN_D5 0
#define CAM_PIN_D4 0
#define CAM_PIN_D3 0
#define CAM_PIN_D2 0
#define CAM_PIN_D1 0
#define CAM_PIN_D0 0
#define CAM_PIN_VSYNC 0
#define CAM_PIN_HREF 0
#define CAM_PIN_PCLK 0
#define DEFAULT_MOTOR_TX_PIN 0 // any free output pin

#else
#error "Set BOARD in config.h to one of the BOARD_ names listed there."
#endif

#ifndef MOTOR_TX_PIN
#define MOTOR_TX_PIN DEFAULT_MOTOR_TX_PIN
#endif

#endif
