// WiFi stub: a real TCP server on 127.0.0.1, port from MB_PORT.
#ifndef WIFI_STUB_H
#define WIFI_STUB_H
#include "Arduino.h"

#define WIFI_AP 2
#define WIFI_STA 1
#define WL_CONNECTED 3

class WiFiClient {
  int fd = -1;
 public:
  WiFiClient() {}
  explicit WiFiClient(int f) : fd(f) {}
  bool connected();
  int available();
  int read(uint8_t *buf, size_t n);
  size_t write(const uint8_t *buf, size_t n);
  void stop();
  void setNoDelay(bool) {}
  operator bool() { return connected(); }
};

class WiFiServer {
  int fd = -1;
  uint16_t port;
 public:
  explicit WiFiServer(uint16_t p) : port(p) {}
  void begin();
  WiFiClient accept();
};

struct WiFiClass {
  void mode(int) {}
  bool softAP(const char *, const char *) { return true; }
  const char *softAPIP() { return "127.0.0.1"; }
  void begin(const char *, const char *) {}
  int status() { return WL_CONNECTED; }
  const char *localIP() { return "127.0.0.1"; }
  void setSleep(bool) {}
};
extern WiFiClass WiFi;
#endif
