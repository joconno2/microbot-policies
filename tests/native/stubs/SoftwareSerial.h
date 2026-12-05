// SoftwareSerial stub: the test pushes bytes into a queue the sketch reads.
#ifndef SOFTWARESERIAL_STUB_H
#define SOFTWARESERIAL_STUB_H
#include <deque>
#include "Arduino.h"
extern std::deque<uint8_t> g_link_bytes;
class SoftwareSerial {
 public:
  SoftwareSerial(uint8_t, uint8_t) {}
  void begin(long) {}
  int available() { return (int)g_link_bytes.size(); }
  int read() {
    if (g_link_bytes.empty()) return -1;
    int b = g_link_bytes.front();
    g_link_bytes.pop_front();
    return b;
  }
};
#endif
