// Runs firmware/esp32cam/esp32cam.ino on a laptop against stub hardware.
// Environment: MB_PORT (TCP port), MB_FRAME (raw gray frame file),
// MB_MOTOR_LOG (motor UART bytes are appended here), MB_NVS (flash directory).
#include <arpa/inet.h>
#include <chrono>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include "Arduino.h"
#include "Preferences.h"
#include "WiFi.h"
#include "esp_camera.h"

DebugSerial Serial;
MotorSerial Serial1;
EspClass ESP;
WiFiClass WiFi;

static const auto t_start = std::chrono::steady_clock::now();
unsigned long micros() {
  return (unsigned long)std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now() - t_start).count();
}
unsigned long millis() { return micros() / 1000; }
void delay(unsigned long ms) { usleep(ms * 1000); }
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t, uint8_t) {}
void analogWrite(uint8_t, int) {}
bool psramFound() { return false; }

static std::string env(const char *name) {
  const char *v = getenv(name);
  return v ? v : "";
}

void MotorSerial::begin(unsigned long, uint32_t, int, int) {}
size_t MotorSerial::write(const uint8_t *buf, size_t n) {
  FILE *f = fopen(env("MB_MOTOR_LOG").c_str(), "ab");
  if (!f) return n;
  fwrite(buf, 1, n, f);
  fclose(f);
  return n;
}

// ---- network ----
bool WiFiClient::connected() {
  if (fd < 0) return false;
  char c;
  ssize_t r = recv(fd, &c, 1, MSG_PEEK | MSG_DONTWAIT);
  if (r == 0) return false;
  if (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return false;
  return true;
}
int WiFiClient::available() {
  if (fd < 0) return 0;
  int n = 0;
  ioctl(fd, FIONREAD, &n);
  return n;
}
int WiFiClient::read(uint8_t *buf, size_t n) { return (int)recv(fd, buf, n, MSG_DONTWAIT); }
size_t WiFiClient::write(const uint8_t *buf, size_t n) {
  size_t sent = 0;
  while (sent < n) {
    ssize_t r = send(fd, buf + sent, n - sent, MSG_NOSIGNAL);
    if (r <= 0) break;
    sent += (size_t)r;
  }
  return sent;
}
void WiFiClient::stop() {
  if (fd >= 0) close(fd);
  fd = -1;
}
void WiFiServer::begin() {
  std::string p = env("MB_PORT");
  if (!p.empty()) port = (uint16_t)atoi(p.c_str());
  fd = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (bind(fd, (sockaddr *)&a, sizeof(a)) != 0 || listen(fd, 1) != 0) {
    perror("bind");
    exit(2);
  }
  fcntl(fd, F_SETFL, O_NONBLOCK);
  fprintf(stderr, "listening on %d\n", port);
}
WiFiClient WiFiServer::accept() {
  int c = ::accept(fd, nullptr, nullptr);
  return c >= 0 ? WiFiClient(c) : WiFiClient();
}

// ---- flash ----
static std::string nvs_path(const char *key) { return env("MB_NVS") + "/" + key; }
bool Preferences::begin(const char *, bool) { return true; }
size_t Preferences::getBytesLength(const char *key) {
  FILE *f = fopen(nvs_path(key).c_str(), "rb");
  if (!f) return 0;
  fseek(f, 0, SEEK_END);
  long n = ftell(f);
  fclose(f);
  return (size_t)n;
}
size_t Preferences::getBytes(const char *key, void *buf, size_t maxLen) {
  FILE *f = fopen(nvs_path(key).c_str(), "rb");
  if (!f) return 0;
  size_t n = fread(buf, 1, maxLen, f);
  fclose(f);
  return n;
}
size_t Preferences::putBytes(const char *key, const void *buf, size_t len) {
  FILE *f = fopen(nvs_path(key).c_str(), "wb");
  if (!f) return 0;
  size_t n = fwrite(buf, 1, len, f);
  fclose(f);
  return n;
}

// ---- camera ----
static uint8_t cam_buf[320 * 240];
static camera_fb_t cam_fb;
static int noop(sensor_t *, int) { return 0; }
static sensor_t cam_sensor = {noop, noop, noop, noop};
esp_err_t esp_camera_init(const camera_config_t *) { return ESP_OK; }
camera_fb_t *esp_camera_fb_get(void) {
  FILE *f = fopen(env("MB_FRAME").c_str(), "rb");
  if (!f) return nullptr;   // a missing file plays the part of a failed capture
  cam_fb.buf = cam_buf;
  cam_fb.len = fread(cam_buf, 1, sizeof(cam_buf), f);
  fclose(f);
  return &cam_fb;
}
void esp_camera_fb_return(camera_fb_t *) {}
sensor_t *esp_camera_sensor_get(void) { return &cam_sensor; }

#include "esp32cam.ino"

int main() {
  setup();
  for (;;) loop();
}
