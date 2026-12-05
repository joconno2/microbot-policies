// Arduino Nano side of the robot: motor driver.
//
// Listens for motor packets from the ESP32-CAM (mb_link.h) and sets PWM.
// Stops the motors when packets stop coming. The USB serial port stays free
// for uploading and for the debug line printed once a second.

#include <Arduino.h>
#include <SoftwareSerial.h>

#include "config.h"
#include "mb_link.h"

// Receive only. SoftwareSerial still needs a transmit pin; LINK_TX_PIN stays unconnected.
static SoftwareSerial linkSerial(LINK_RX_PIN, LINK_TX_PIN);
static mb_link_rx_t rx;

static const uint8_t pins[N_MOTORS][3] = MOTOR_PINS;
static const int8_t sign[N_MOTORS] = MOTOR_SIGN;

static unsigned long lastPacket = 0, lastReport = 0;
static unsigned int packets = 0;
static bool stopped = true;

// Command magnitude 0..127 to PWM duty 0..255.
static uint8_t duty(uint8_t mag) {
  if (mag < DEADBAND) return 0;
  return (uint8_t)map(mag, DEADBAND, 127, MIN_PWM, 255);
}

static void setMotor(uint8_t m, int8_t cmd) {
  int16_t c = (int16_t)cmd * sign[m];
  uint8_t d = duty((uint8_t)min(abs(c), 127));

#if MOTOR_DRIVER == DRIVER_IN_IN
  if (c >= 0) {
    analogWrite(pins[m][0], d);
    analogWrite(pins[m][1], 0);
  } else {
    analogWrite(pins[m][0], 0);
    analogWrite(pins[m][1], d);
  }
#elif MOTOR_DRIVER == DRIVER_PWM_DIR
  digitalWrite(pins[m][1], c >= 0 ? HIGH : LOW);
  digitalWrite(pins[m][2], c >= 0 ? LOW : HIGH);
  analogWrite(pins[m][0], d);
#else
  analogWrite(pins[m][0], c > 0 ? d : 0);
#endif
}

static void stopAll() {
  for (uint8_t m = 0; m < N_MOTORS; m++) setMotor(m, 0);
  stopped = true;
}

void setup() {
  for (uint8_t m = 0; m < N_MOTORS; m++) {
    pinMode(pins[m][0], OUTPUT);
#if MOTOR_DRIVER != DRIVER_PWM_ONLY
    pinMode(pins[m][1], OUTPUT);
#endif
#if MOTOR_DRIVER == DRIVER_PWM_DIR
    pinMode(pins[m][2], OUTPUT);
#endif
  }
  stopAll();
  pinMode(LED_BUILTIN, OUTPUT);

  Serial.begin(115200);
  Serial.println(F("microbot nano"));
  linkSerial.begin(LINK_BAUD);
}

void loop() {
  while (linkSerial.available()) {
    uint8_t n = mb_link_feed(&rx, (uint8_t)linkSerial.read());
    if (!n) continue;
    for (uint8_t m = 0; m < N_MOTORS; m++) setMotor(m, m < n ? rx.cmd[m] : 0);
    lastPacket = millis();
    stopped = false;
    packets++;
  }

  unsigned long now = millis();
  if (!stopped && now - lastPacket > WATCHDOG_MS) stopAll();

  // LED on while packets are arriving.
  digitalWrite(LED_BUILTIN, (now - lastPacket < WATCHDOG_MS && lastPacket != 0) ? HIGH : LOW);

  if (now - lastReport >= 1000) {
    lastReport = now;
    Serial.print(F("packets/s "));
    Serial.print(packets);
    Serial.print(F("  last cmd"));
    for (uint8_t m = 0; m < N_MOTORS; m++) {
      Serial.print(' ');
      Serial.print(rx.cmd[m]);
    }
    Serial.println();
    packets = 0;
  }
}
