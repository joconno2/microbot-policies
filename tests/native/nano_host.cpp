// Runs firmware/nano/nano.ino on a laptop with a fake clock and fake pins.
// Reads a script on stdin, one command per line:
//   rx <hex bytes>   bytes arriving on the link
//   wait <ms>        advance the clock, running loop() every millisecond
//   pins             print the PWM duty and digital level of pins 0..13
#include <cstdio>
#include <deque>
#include <string>

#include "Arduino.h"
#include "SoftwareSerial.h"

DebugSerial Serial;
std::deque<uint8_t> g_link_bytes;
static unsigned long fake_ms = 0;
static int pwm[20], level[20];

unsigned long millis() { return fake_ms; }
unsigned long micros() { return fake_ms * 1000; }
void delay(unsigned long ms) { fake_ms += ms; }
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t v) { if (pin < 20) level[pin] = v; }
void analogWrite(uint8_t pin, int v) { if (pin < 20) pwm[pin] = v; }
bool psramFound() { return false; }

#include "nano.ino"

int main() {
  setup();
  loop();
  char line[512];
  while (fgets(line, sizeof(line), stdin)) {
    std::string s(line);
    if (s.rfind("rx ", 0) == 0) {
      for (size_t i = 3; i + 1 < s.size(); i += 2) {
        if (s[i] == '\n' || s[i] == ' ') break;
        g_link_bytes.push_back((uint8_t)strtol(s.substr(i, 2).c_str(), nullptr, 16));
      }
      loop();
    } else if (s.rfind("wait ", 0) == 0) {
      long ms = atol(s.c_str() + 5);
      for (long i = 0; i < ms; i++) {
        fake_ms++;
        loop();
      }
    } else if (s.rfind("pins", 0) == 0) {
      printf("pwm");
      for (int i = 0; i < 14; i++) printf(" %d", pwm[i]);
      printf(" level");
      for (int i = 0; i < 14; i++) printf(" %d", level[i]);
      printf("\n");
      fflush(stdout);
    }
  }
  return 0;
}
