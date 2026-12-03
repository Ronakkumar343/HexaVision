/**
 * HexaVision bench bring-up self-test (Dec 3, runbook steps 1-5)
 * Flash this INSTEAD of the full merge firmware during bench bring-up.
 * One subsystem at a time, driven over serial at 115200. Every step prints
 * machine lines "BENCH|step=N|name=slug|result=PASS|FAIL|detail=..." that
 * tools/bench_log_check.py parses into a pass/fail table.
 *
 * Commands (one letter + newline):
 *   h  help
 *   w  WDT forced stall (6 s delay -> panic reset). PASS shows in the NEXT
 *      boot banner when the reset cause reads watchdog (runbook step 1).
 *   2  I2C scan + config + 60 s poll (runbook step 2). Expect exactly
 *      0x40 (PCA9685) and 0x68 (MPU-6050), 50 Hz PWM set, no bus lockout.
 *   3  servos one at a time (runbook step 3). Staggered enable, channel
 *      centered, PCA register readback within +/-10 us, 60 deg sweep each.
 *      OPERATOR still listens for stall buzz and meters the rail sag
 *      (<0.3 V) - the sketch cannot hear the buzz.
 *   4  camera alone (runbook step 4). QVGA RGB565, 10 frames, each must be
 *      320*240*2 = 153600 bytes; dumps 8 pixels + HSV buckets of frame 10
 *      for the printed-chart spot check.
 *   5  vision stream (runbook step 5). SoftAP hexavision (192.168.4.1),
 *      TCP 3333: 4-byte big-endian length + JPEG per frame, ~5 fps.
 *      Pair with viewer/laptop_viewer.py for the frames/resyncs/missed line.
 *
 * Bench wiring per PINMAP.md: I2C SDA 21 / SCL 22 (bench harness), camera
 * XCLK 15, D0..D7 33..40, VSYNC 21, HREF 41, PCLK 42, battery ADC 1.
 */
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_camera.h>
#include "esp_task_wdt.h"
#include "hsv_lut.h"

#define SDA_PIN 21
#define SCL_PIN 22
#define PCA_ADDR 0x40
#define MPU_ADDR 0x68
#define PWM_FREQ 50
#define OSC_FREQ 25000000.0
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500
#define BAT_ADC_PIN 1

#define PWDN_GPIO  -1
#define RESET_GPIO -1
#define XCLK_GPIO  15
#define SIOD_GPIO  4
#define SIOC_GPIO  5
#define D0_GPIO 33
#define D1_GPIO 34
#define D2_GPIO 35
#define D3_GPIO 36
#define D4_GPIO 37
#define D5_GPIO 38
#define D6_GPIO 39
#define D7_GPIO 40
#define VSYNC_GPIO 21
#define HREF_GPIO  41
#define PCLK_GPIO  42

static void bench_line(int step, const char* name, const char* result, const char* detail) {
  Serial.printf("BENCH|step=%d|name=%s|result=%s|detail=%s\n", step, name, result, detail);
}

static float bat_volts() {
  // Divider per base firmware: 2S pack scaled to ADC range. Value is the
  // pack-side proxy; the operator meters the buck output rail directly.
  analogReadResolution(12);
  uint32_t acc = 0;
  for (int i = 0; i < 16; i++) acc += analogRead(BAT_ADC_PIN);
  return (acc / 16) * 3.3f / 4095.0f * 5.7f;   // 100k/22k top-bottom -> x5.727
}

void pca_write_ch(uint8_t ch, uint16_t off_counts) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);
  Wire.write(0x00); Wire.write(0x00);
  Wire.write(off_counts & 0xFF);
  Wire.write(off_counts >> 8);
  Wire.endTransmission();
}

static uint16_t pca_read_off(uint8_t ch) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x08 + 4 * ch);            // LED0_OFF_L
  Wire.endTransmission(false);
  Wire.requestFrom((int)PCA_ADDR, 2);
  if (Wire.available() < 2) return 0xFFFF;
  uint16_t lo = Wire.read(), hi = Wire.read();
  return lo | (hi << 8);
}

static uint16_t deg_to_counts(float deg) {
  uint16_t us = SERVO_MIN_US + (uint16_t)((SERVO_MAX_US - SERVO_MIN_US) * deg / 180.0f);
  return (uint16_t)(us * (PWM_FREQ * 4096.0f) / 1000.0f / 1000.0f);
}

static void wdt_arm() {
  esp_task_wdt_deinit();                 // reconfigure from scratch
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = 5000;
  cfg.idle_core_mask = 0;                // idle tasks NOT fed: a hung loop resets
  cfg.trigger_panic = true;
  esp_task_wdt_init(&cfg);
  esp_task_wdt_add(NULL);
}

void setup() {
  Serial.begin(115200);
  delay(400);
  esp_reset_reason_t r = esp_reset_reason();
  const char* cause =
    r == ESP_RST_TASK_WDT ? "ESP_RST_TASK_WDT" :
    r == ESP_RST_WDT      ? "ESP_RST_WDT" :
    r == ESP_RST_POWERON  ? "ESP_RST_POWERON" :
    r == ESP_RST_SW       ? "ESP_RST_SW" : "OTHER";
  Serial.printf("\n=== HexaVision bench self-test ===\n");
  Serial.printf("reset_cause=%s\n", cause);
  // Runbook step 1 verdict: a 'w' command panic-reset must land here as a
  // watchdog cause. Any watchdog cause right after a stall test = PASS.
  if (r == ESP_RST_TASK_WDT || r == ESP_RST_WDT) {
    bench_line(1, "wdt_forced_stall", "PASS", "reset cause reads watchdog");
  }
  wdt_arm();
  Serial.printf("commands: w=WDT stall  2=I2C  3=servos  4=camera  5=stream  h=help\n");
}

static void step2_i2c() {
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  int found[120] = {}; int n = 0;
  for (uint8_t a = 8; a < 120; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { found[n++] = a; Serial.printf("i2c found 0x%02X\n", a); }
  }
  bool ok = (n == 2 && found[0] == 0x40 && found[1] == 0x68);
  char d[96]; snprintf(d, sizeof(d), "found=%d expect=0x40,0x68", n);
  bench_line(2, "i2c_scan", ok ? "PASS" : "FAIL", d);
  if (!ok) return;
  // MPU-6050 WHO_AM_I (0x75) must read 0x68
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x75); Wire.endTransmission(false);
  Wire.requestFrom((int)MPU_ADDR, 1);
  uint8_t who = Wire.available() ? Wire.read() : 0;
  snprintf(d, sizeof(d), "mpu_who=0x%02X expect=0x68", who);
  bench_line(2, "mpu_who_am_i", who == 0x68 ? "PASS" : "FAIL", d);
  // PCA9685 -> 50 Hz: sleep, prescale = round(osc/(4096*freq))-1 = 121, wake, autoinc
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x00); Wire.write(0x10); Wire.endTransmission(); // SLEEP
  Wire.beginTransmission(PCA_ADDR); Wire.write(0xFE); Wire.write(121);  Wire.endTransmission(); // PRE_SCALE
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x00); Wire.write(0x20); Wire.endTransmission(); // WAKE+AI
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x00); Wire.endTransmission(false);
  Wire.requestFrom((int)PCA_ADDR, 1);
  uint8_t mode1 = Wire.available() ? Wire.read() : 0xFF;
  snprintf(d, sizeof(d), "pca_mode1=0x%02X prescale_set=121(50Hz)", mode1);
  bench_line(2, "pca_50hz", ((mode1 & 0x10) == 0) ? "PASS" : "FAIL", d);
  // 60 s poll, no lockout: MODE1 + MPU PWR_MGMT_1 every 5 s
  uint32_t t0 = millis(); int polls = 0, lock = 0;
  while (millis() - t0 < 60000) {
    Wire.beginTransmission(PCA_ADDR); Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) lock++;
    Wire.requestFrom((int)PCA_ADDR, 1); if (Wire.available()) Wire.read();
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B);
    if (Wire.endTransmission(false) != 0) lock++;
    Wire.requestFrom((int)MPU_ADDR, 1); if (Wire.available()) Wire.read();
    polls++;
    delay(5000);
  }
  snprintf(d, sizeof(d), "polls=%d lockouts=%d over_60s", polls, lock);
  bench_line(2, "i2c_poll_60s", lock == 0 ? "PASS" : "FAIL", d);
}

static void step3_servos() {
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  bench_line(3, "servo_rail_note", "INFO", "legs OFF ground; operator meters buck rail, listens for buzz");
  Serial.printf("battery_pack=%.2fV (ADC proxy)\n", bat_volts());
  int bad = 0;
  for (uint8_t ch = 0; ch < 12; ch++) {           // staggered enable, one at a time
    uint16_t want = deg_to_counts(90.0f);         // center = 90 deg per calibration
    pca_write_ch(ch, want);
    delay(700);                                   // let it settle before the next channel
    uint16_t got = pca_read_off(ch);
    int32_t diff_us = (got == 0xFFFF) ? 9999 :
      (int32_t)((int)got - (int)want) * 1000000L / (int32_t)(PWM_FREQ * 4096L);
    bool inband = diff_us >= -10 && diff_us <= 10;
    if (!inband) bad++;
    char d[80]; snprintf(d, sizeof(d), "ch%u center reg_off=%u diff=%ld us", ch, got, (long)diff_us);
    bench_line(3, "servo_center", inband ? "PASS" : "FAIL", d);
    for (float a = 60.0f; a <= 120.0f; a += 1.5f) { pca_write_ch(ch, deg_to_counts(a)); delay(25); }
    for (float a = 120.0f; a >= 60.0f; a -= 1.5f) { pca_write_ch(ch, deg_to_counts(a)); delay(25); }
    pca_write_ch(ch, want);
    Serial.printf("ch%u swept 60..120 deg; battery_pack=%.2fV\n", ch, bat_volts());
    delay(500);
  }
  bench_line(3, "servo_all12", bad == 0 ? "PASS" : "FAIL",
             bad == 0 ? "12/12 readback in +/-10 us" : "out-of-band channels above");
}

static bool cam_init() {
  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0; cfg.ledc_timer = LEDC_TIMER_0;
  cfg.pin_pwdn = PWDN_GPIO; cfg.pin_reset = RESET_GPIO;
  cfg.pin_xclk = XCLK_GPIO; cfg.pin_sccb_sda = SIOD_GPIO; cfg.pin_sccb_scl = SIOC_GPIO;
  cfg.pin_d7 = D7_GPIO; cfg.pin_d6 = D6_GPIO; cfg.pin_d5 = D5_GPIO; cfg.pin_d4 = D4_GPIO;
  cfg.pin_d3 = D3_GPIO; cfg.pin_d2 = D2_GPIO; cfg.pin_d1 = D1_GPIO; cfg.pin_d0 = D0_GPIO;
  cfg.pin_vsync = VSYNC_GPIO; cfg.pin_href = HREF_GPIO; cfg.pin_pclk = PCLK_GPIO;
  cfg.xclk_freq_hz = 20000000;
  cfg.pixel_format = PIXFORMAT_RGB565;
  cfg.frame_size = FRAMESIZE_QVGA;
  cfg.fb_count = 1;
  cfg.fb_location = CAMERA_FB_IN_PSRAM;
  return esp_camera_init(&cfg) == ESP_OK;
}

static void step4_camera() {
  if (!cam_init()) { bench_line(4, "camera_init", "FAIL", "esp_camera_init nonzero"); return; }
  bench_line(4, "camera_init", "PASS", "QVGA RGB565 fb in PSRAM");
  int good = 0;
  camera_fb_t* fb = nullptr;
  for (int i = 0; i < 10; i++) {
    uint32_t t0 = millis();
    fb = esp_camera_fb_get();
    if (!fb) { bench_line(4, "frame_grab", "FAIL", "fb null"); continue; }
    bool sized = (fb->len == 320u * 240u * 2u);
    if (sized) good++;
    char d[64]; snprintf(d, sizeof(d), "frame %d len=%u ms=%lu", i + 1, (unsigned)fb->len, (unsigned long)(millis() - t0));
    bench_line(4, "frame_size", sized ? "PASS" : "FAIL", d);
    esp_camera_fb_return(fb);
  }
  // spot-check dump: 8 pixels of a fresh frame with their HSV buckets
  fb = esp_camera_fb_get();
  if (fb) {
    uint16_t* px = (uint16_t*)fb->buf;
    char d[160]; int p = 0;
    for (int i = 0; i < 8; i++)
      p += snprintf(d + p, sizeof(d) - p, "%d:0x%04X:b%u ", i, px[i], HSV_LUT[px[i]]);
    bench_line(4, "hsv_spotcheck", "INFO", d);
    esp_camera_fb_return(fb);
  }
  char d[48]; snprintf(d, sizeof(d), "%d/10 frames 153600B", good);
  bench_line(4, "camera_10frames", good == 10 ? "PASS" : "FAIL", d);
}

static void step5_stream() {
  if (!cam_init()) { bench_line(5, "camera_init", "FAIL", "esp_camera_init nonzero"); return; }
  WiFi.mode(WIFI_AP);
  WiFi.softAP("hexavision", "hexavision1");       // softAP 192.168.4.1, viewer connects here
  WiFiServer srv(3333);
  srv.begin();
  uint32_t frames = 0, missed = 0;
  WiFiClient cli;
  uint32_t last_line = millis();
  while (true) {
    if (!cli || !cli.connected()) { cli = srv.available(); if (cli) cli.setTimeout(2000); }
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { missed++; continue; }
    size_t jpg_len = 0;
    uint8_t* jpg = nullptr;
    if (cli && cli.connected()) {
      if (!frame2jpg(fb, 12, &jpg, &jpg_len)) { missed++; esp_camera_fb_return(fb); continue; }
      uint8_t hdr[4] = { (uint8_t)(jpg_len >> 24), (uint8_t)(jpg_len >> 16), (uint8_t)(jpg_len >> 8), (uint8_t)jpg_len };
      cli.write(hdr, 4); cli.write(jpg, jpg_len);
      free(jpg); frames++;
    }
    esp_camera_fb_return(fb);
    delay(190);                                    // ~5 fps
    if (millis() - last_line > 60000) {
      char d[64]; snprintf(d, sizeof(d), "frames=%lu missed=%lu since start", (unsigned long)frames, (unsigned long)missed);
      bench_line(5, "stream_status", "INFO", d);
      last_line = millis();
    }
  }
}

static void step1_wdt() {
  bench_line(1, "wdt_forced_stall", "INFO", "stalling 6 s now: board WILL panic-reset, PASS shows in next banner");
  delay(6000);                                     // WDT (5 s) fires mid-delay
}

void loop() {
  static uint32_t hb = 0;
  if (millis() - hb > 2000) { Serial.printf("HB t=%lu\n", (unsigned long)millis() / 1000); hb = millis(); }
  esp_task_wdt_reset();
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case 'h': Serial.printf("w=WDT stall 2=I2C 3=servos 4=camera 5=stream\n"); break;
    case 'w': step1_wdt(); break;
    case '2': step2_i2c(); break;
    case '3': step3_servos(); break;
    case '4': step4_camera(); break;
    case '5': step5_stream(); break;
    default: break;
  }
}
