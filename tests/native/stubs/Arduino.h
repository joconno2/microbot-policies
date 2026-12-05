// Stand-in for the Arduino core, so the sketches compile and run on a laptop.
// Only what the two sketches use. Not a general Arduino emulator.
#ifndef ARDUINO_STUB_H
#define ARDUINO_STUB_H

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using std::max;
using std::min;

#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define LED_BUILTIN 13
#define SERIAL_8N1 0x800001c
#define F(x) x

unsigned long millis();
unsigned long micros();
void delay(unsigned long ms);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t value);
void analogWrite(uint8_t pin, int value);
bool psramFound();

inline long map(long x, long in_min, long in_max, long out_min, long out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// Debug serial: goes to stderr.
struct DebugSerial {
  void begin(unsigned long) {}
  void print(const char *s) { fputs(s, stderr); }
  void print(char c) { fputc(c, stderr); }
  void print(int v) { fprintf(stderr, "%d", v); }
  void print(unsigned int v) { fprintf(stderr, "%u", v); }
  void println() { fputc('\n', stderr); }
  template <typename T> void println(T v) { print(v); println(); }
  void printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
  }
};
extern DebugSerial Serial;

// The UART to the Nano: bytes are appended to the file named by MB_MOTOR_LOG.
struct MotorSerial {
  void begin(unsigned long baud, uint32_t config, int rx, int tx);
  size_t write(const uint8_t *buf, size_t n);
};
extern MotorSerial Serial1;

struct EspClass {
  uint32_t getFreeHeap() { return 123456; }
  void restart() { exit(3); }
};
extern EspClass ESP;

#endif
