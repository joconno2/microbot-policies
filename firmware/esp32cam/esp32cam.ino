// Camera board side of the robot.
//
// Grabs gray frames, runs the evolved policy on them (mb_policy.c), and sends
// motor commands to the Nano. A laptop talks to it over TCP to load policies,
// start episodes and pull frames (see mb_proto.h and microbot/robot.py).
//
// Settings are in config.h. Needs the "esp32" boards package by Espressif,
// version 2.0.5 or newer. Builds with 2.0.17 and 4.0.0.

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>

#include "esp_camera.h"
#include "esp_heap_caps.h"

#include "config.h"
#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "secrets.h not found, using the defaults in secrets.example.h"
#include "secrets.example.h"
#endif

#include "mb_link.h"
#include "mb_policy.h"
#include "mb_proto.h"

#define FRAME_BYTES ((uint32_t)FRAME_W * FRAME_H)
#define IO_BYTES (FRAME_BYTES + 64)

static WiFiServer server(MB_TCP_PORT);
static WiFiClient client;
static Preferences prefs;

static mb_policy_t *policy = NULL;  // about 31 kB, on the heap
static uint8_t *io = NULL;          // request payloads and frame copies
static uint8_t blob[MB_BLOB_MAX];   // the loaded policy as received, for SAVE
static uint16_t blobLen = 0;

static bool running = false;
static bool runForever = false;
static uint32_t runEnd = 0, nextStep = 0, periodMs = 100;

static bool driving = false;
static uint32_t driveEnd = 0;
static int8_t driveCmd[MB_LINK_MAX];
static uint8_t driveN = 0;

static uint32_t lastTx = 0;
static int8_t lastCmd[MB_LINK_MAX];
static uint8_t lastN = 0;
static uint32_t statSteps = 0, statSumUs = 0, statMaxUs = 0, camFail = 0;
static int8_t stepLog[MB_LOG_MAX][MB_MAX_OUT];
static uint16_t logN = 0;

// ---- motors -----------------------------------------------------------------

static void sendMotors(const int8_t *cmd, uint8_t n) {
  uint8_t pkt[MB_LINK_MAX_PACKET];
  uint8_t len = mb_link_encode(cmd, n, pkt);
  Serial1.write(pkt, len);
  lastTx = millis();
  if (cmd != lastCmd) memcpy(lastCmd, cmd, n);
  lastN = n;
}

static void stopMotors() {
  int8_t zero[MB_LINK_MAX] = {0, 0, 0, 0};
  sendMotors(zero, policy->loaded ? policy->n_out : N_MOTORS);
}

// ---- camera -----------------------------------------------------------------

static bool cameraBegin() {
  camera_config_t c = {};
  c.pin_pwdn = CAM_PIN_PWDN;
  c.pin_reset = CAM_PIN_RESET;
  c.pin_xclk = CAM_PIN_XCLK;
  c.pin_sccb_sda = CAM_PIN_SIOD;
  c.pin_sccb_scl = CAM_PIN_SIOC;
  c.pin_d7 = CAM_PIN_D7;
  c.pin_d6 = CAM_PIN_D6;
  c.pin_d5 = CAM_PIN_D5;
  c.pin_d4 = CAM_PIN_D4;
  c.pin_d3 = CAM_PIN_D3;
  c.pin_d2 = CAM_PIN_D2;
  c.pin_d1 = CAM_PIN_D1;
  c.pin_d0 = CAM_PIN_D0;
  c.pin_vsync = CAM_PIN_VSYNC;
  c.pin_href = CAM_PIN_HREF;
  c.pin_pclk = CAM_PIN_PCLK;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_GRAYSCALE;
  c.frame_size = FRAME_SIZE;
  c.jpeg_quality = 12;
  // Two buffers and GRAB_LATEST, so every control step sees a fresh frame.
  // The buffers are 19 kB each and go in internal RAM: the camera driver can
  // drop uncompressed frames written to PSRAM while Wi-Fi is on.
  c.fb_count = 2;
  c.grab_mode = CAMERA_GRAB_LATEST;
  c.fb_location = CAMERA_FB_IN_DRAM;

  if (esp_camera_init(&c) != ESP_OK) return false;

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, CAM_VFLIP);
    s->set_hmirror(s, CAM_HMIRROR);
  }
  return true;
}

#if LOCK_EXPOSURE
static void lockExposure() {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return;
  s->set_exposure_ctrl(s, 0);
  s->set_gain_ctrl(s, 0);
}
#endif

// Copy the newest camera frame into dst. False if the capture failed.
static bool grabFrame(uint8_t *dst) {
  camera_fb_t *fb = esp_camera_fb_get();
  bool ok = fb && fb->len == FRAME_BYTES;
  if (ok) memcpy(dst, fb->buf, FRAME_BYTES);
  else camFail++;
  if (fb) esp_camera_fb_return(fb);
  return ok;
}

// ---- episodes ---------------------------------------------------------------

static void startRun(uint32_t durationMs, uint32_t period) {
  mb_reset(policy);
  periodMs = period;
  runForever = (durationMs == 0);
  nextStep = millis();
  runEnd = nextStep + durationMs;
  statSteps = statSumUs = statMaxUs = 0;
  logN = 0;
  driving = false;
  running = true;
}

static void endRun() {
  running = false;
  stopMotors();
}

static void controlStep() {
  uint32_t t0 = micros();
  float out[MB_MAX_OUT] = {0, 0, 0, 0};
  int8_t cmd[MB_LINK_MAX] = {0, 0, 0, 0};

  camera_fb_t *fb = esp_camera_fb_get();
  if (fb && fb->len == FRAME_BYTES) {
    mb_step(policy, fb->buf, out);
    for (uint8_t j = 0; j < policy->n_out; j++) cmd[j] = (int8_t)lroundf(out[j] * 127.0f);
  } else {
    camFail++;  // no frame: motors get zeros for this step
  }
  if (fb) esp_camera_fb_return(fb);

  sendMotors(cmd, policy->n_out);

  if (logN < MB_LOG_MAX) {
    for (uint8_t j = 0; j < MB_MAX_OUT; j++) stepLog[logN][j] = cmd[j];
    logN++;
  }
  uint32_t us = micros() - t0;
  statSteps++;
  statSumUs += us;
  if (us > statMaxUs) statMaxUs = us;
}

// ---- protocol ---------------------------------------------------------------

static void putU16(uint8_t *b, uint16_t v) {
  b[0] = v & 0xFF;
  b[1] = v >> 8;
}

static void putU32(uint8_t *b, uint32_t v) {
  b[0] = v & 0xFF;
  b[1] = (v >> 8) & 0xFF;
  b[2] = (v >> 16) & 0xFF;
  b[3] = (v >> 24) & 0xFF;
}

static uint16_t getU16(const uint8_t *b) { return (uint16_t)(b[0] | (b[1] << 8)); }

static uint32_t getU32(const uint8_t *b) {
  return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

static bool readExact(uint8_t *dst, uint32_t n, uint32_t timeoutMs) {
  uint32_t got = 0, t0 = millis();
  while (got < n) {
    int avail = client.available();
    if (avail > 0) {
      int r = client.read(dst + got, min((uint32_t)avail, n - got));
      if (r > 0) {
        got += r;
        t0 = millis();
      }
    } else {
      if (!client.connected() || millis() - t0 > timeoutMs) return false;
      delay(1);
    }
  }
  return true;
}

static void sendHeader(uint8_t status, uint32_t len) {
  uint8_t h[5];
  h[0] = status;
  putU32(h + 1, len);
  client.write(h, 5);
}

static void respond(uint8_t status, const uint8_t *payload = NULL, uint32_t len = 0) {
  sendHeader(status, len);
  if (len) client.write(payload, len);
}

// Run the policy once on the frame in io, from a clean history.
// Leaves features and outputs (float32) in `out` and returns their byte count.
static uint32_t inferOnce(uint8_t *out) {
  float y[MB_MAX_OUT];
  mb_reset(policy);
  mb_step(policy, io, y);
  uint32_t nf = 4u * policy->n_feat, no = 4u * policy->n_out;
  memcpy(out, policy->feat, nf);
  memcpy(out + nf, y, no);
  mb_reset(policy);
  return nf + no;
}

static void handle(uint8_t cmd, uint32_t len) {
  static uint8_t small[4 * (MB_MAX_FEAT + MB_MAX_OUT)];

  switch (cmd) {
    case MB_CMD_PING: {
      uint8_t s[MB_STATUS_SIZE];
      s[0] = MB_FW_MAJOR;
      s[1] = MB_FW_MINOR;
      putU16(s + 2, FRAME_W);
      putU16(s + 4, FRAME_H);
      s[6] = policy->loaded;
      s[7] = running;
      s[8] = policy->loaded ? policy->n_out : 0;
      s[9] = 0;
      putU32(s + 10, statSteps);
      putU32(s + 14, statSteps ? statSumUs / statSteps : 0);
      putU32(s + 18, statMaxUs);
      putU32(s + 22, ESP.getFreeHeap());
      putU32(s + 26, camFail);
      respond(MB_ST_OK, s, sizeof(s));
      break;
    }

    case MB_CMD_LOAD: {
      if (running) return respond(MB_ST_BUSY);
      if (len > MB_BLOB_MAX) return respond(MB_ST_TOO_BIG);
      // Frame size sits at bytes 10..13 of the header. Checked first, so a
      // rejected upload never replaces the policy already loaded.
      if (len >= MB_BLOB_HEADER && (getU16(io + 10) != FRAME_W || getU16(io + 12) != FRAME_H))
        return respond(MB_ST_FRAME_SIZE);
      uint8_t rc = (uint8_t)mb_load(policy, io, len);
      if (rc != MB_OK) return respond(MB_ST_BAD_POLICY, &rc, 1);
      memcpy(blob, io, len);
      blobLen = (uint16_t)len;
      respond(MB_ST_OK);
      break;
    }

    case MB_CMD_RUN: {
      if (!policy->loaded) return respond(MB_ST_NO_POLICY);
      if (len != 6) return respond(MB_ST_BAD_ARG);
      uint16_t period = getU16(io + 4);
      if (period < 20 || period > 1000) return respond(MB_ST_BAD_ARG);
      startRun(getU32(io), period);
      respond(MB_ST_OK);
      break;
    }

    case MB_CMD_STOP:
      running = false;
      driving = false;
      stopMotors();
      respond(MB_ST_OK);
      break;

    case MB_CMD_FRAME:
      if (!grabFrame(io)) return respond(MB_ST_CAMERA);
      respond(MB_ST_OK, io, FRAME_BYTES);
      break;

    case MB_CMD_SNAP: {
      if (running) return respond(MB_ST_BUSY);
      if (!policy->loaded) return respond(MB_ST_NO_POLICY);
      if (!grabFrame(io)) return respond(MB_ST_CAMERA);
      uint32_t n = inferOnce(small);
      sendHeader(MB_ST_OK, FRAME_BYTES + n);
      client.write(io, FRAME_BYTES);
      client.write(small, n);
      break;
    }

    case MB_CMD_INFER: {
      if (running) return respond(MB_ST_BUSY);
      if (!policy->loaded) return respond(MB_ST_NO_POLICY);
      if (len != FRAME_BYTES) return respond(MB_ST_BAD_ARG);
      uint32_t n = inferOnce(small);
      respond(MB_ST_OK, small, n);
      break;
    }

    case MB_CMD_DRIVE: {
      if (running) return respond(MB_ST_BUSY);
      if (len < 3 || len > 2 + MB_LINK_MAX) return respond(MB_ST_BAD_ARG);
      driveN = (uint8_t)(len - 2);
      for (uint8_t i = 0; i < driveN; i++) driveCmd[i] = (int8_t)io[2 + i];
      driveEnd = millis() + getU16(io);
      driving = true;
      sendMotors(driveCmd, driveN);
      respond(MB_ST_OK);
      break;
    }

    case MB_CMD_LOG: {
      if (running) return respond(MB_ST_BUSY);
      uint8_t n_out = policy->loaded ? policy->n_out : 0;
      uint8_t h[3];
      putU16(h, logN);
      h[2] = n_out;
      sendHeader(MB_ST_OK, 3u + (uint32_t)logN * n_out);
      client.write(h, 3);
      for (uint16_t i = 0; i < logN; i++) client.write((const uint8_t *)stepLog[i], n_out);
      break;
    }

    case MB_CMD_SAVE:
      if (running) return respond(MB_ST_BUSY);  // a flash write would stall the control loop
      if (!policy->loaded) return respond(MB_ST_NO_POLICY);
      if (prefs.putBytes("policy", blob, blobLen) != blobLen) return respond(MB_ST_FLASH);
      respond(MB_ST_OK);
      break;

    default:
      respond(MB_ST_UNKNOWN);
  }
}

static void serviceClient() {
  if (!client.connected()) {
    client.stop();
    client = server.accept();
    if (!client.connected()) return;
    client.setNoDelay(true);
  }
  if (client.available() < 5) return;

  uint8_t h[5];
  if (!readExact(h, 5, 200)) return client.stop();
  uint32_t len = getU32(h + 1);
  if (len > IO_BYTES) {
    respond(MB_ST_TOO_BIG);
    return client.stop();
  }
  // A frame-sized upload would stall the control loop, so refuse it mid-run
  // before reading it.
  if (running && len > 64) {
    respond(MB_ST_BUSY);
    return client.stop();
  }
  if (!readExact(io, len, 3000)) return client.stop();
  handle(h[0], len);
}

// ---- setup and loop ---------------------------------------------------------

static void fatal(const char *msg) {
  Serial.println(msg);
  delay(5000);
  ESP.restart();
}

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("microbot esp32cam");

  Serial1.begin(MOTOR_BAUD, SERIAL_8N1, -1, MOTOR_TX_PIN);

  policy = (mb_policy_t *)heap_caps_malloc(sizeof(mb_policy_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  io = (uint8_t *)malloc(IO_BYTES);
  if (!policy || !io) fatal("out of memory");
  memset(policy, 0, sizeof(mb_policy_t));
  stopMotors();

  if (!cameraBegin()) fatal("camera init failed");

  prefs.begin("microbot", false);
  size_t stored = prefs.getBytesLength("policy");
  if (stored > 0 && stored <= MB_BLOB_MAX) {
    prefs.getBytes("policy", blob, stored);
    blobLen = (uint16_t)stored;
    bool sizeOk = stored >= MB_BLOB_HEADER && getU16(blob + 10) == FRAME_W && getU16(blob + 12) == FRAME_H;
    if (sizeOk) mb_load(policy, blob, blobLen);
    Serial.printf("stored policy: %s\n", policy->loaded ? "loaded" : "rejected");
  }

#if WIFI_AP_MODE
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(WIFI_SSID, WIFI_PASS)) fatal("access point failed; the password needs 8 or more characters");
  Serial.print("access point up, address ");
  Serial.println(WiFi.softAPIP());
#else
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  if (WiFi.status() != WL_CONNECTED) fatal("wifi connect failed");
  Serial.print("joined wifi, address ");
  Serial.println(WiFi.localIP());
#endif
  WiFi.setSleep(false);
  server.begin();

#if LOCK_EXPOSURE
  delay(2000);
  lockExposure();
#endif

#if AUTORUN_ON_BOOT
  if (policy->loaded) {
    delay(AUTORUN_DELAY_MS);
    startRun(0, AUTORUN_PERIOD_MS);
  }
#endif
}

void loop() {
  serviceClient();

  uint32_t now = millis();
  if (running) {
    if (!runForever && (int32_t)(now - runEnd) >= 0) {
      endRun();
    } else if ((int32_t)(now - nextStep) >= 0) {
      controlStep();
      nextStep += periodMs;
      if ((int32_t)(millis() - nextStep) > 0) nextStep = millis();  // fell behind, do not burst
    } else if (now - lastTx >= 100) {
      sendMotors(lastCmd, lastN);  // long control periods: keep the Nano's watchdog fed
    }
  } else if (driving) {
    if ((int32_t)(now - driveEnd) >= 0) {
      driving = false;
      stopMotors();
    } else if (now - lastTx >= 50) {
      sendMotors(driveCmd, driveN);
    }
  } else if (now - lastTx >= 100) {
    stopMotors();  // keeps the Nano's watchdog fed with zeros
  }
  delay(1);
}
