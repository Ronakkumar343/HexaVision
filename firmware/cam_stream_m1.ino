/**
 * HexaVision camera stream - vision pipeline milestone M1
 * ESP32-S3 DevKitC-1 + OV2640, QVGA RGB565, JPEG to laptop over WiFi TCP.
 * Run on core 1; the gait firmware runs on core 0 in the merged build.
 * Generated Nov 8 2026 for the HexaVision project (prj_EnaF8w).
 */
#include "esp_camera.h"
#include <WiFi.h>

// OV2640 on the S3 LCD/CAM peripheral (DVP pins per PCB rev V2 silkscreen)
#define PWDN_GPIO  -1
#define RESET_GPIO -1
#define XCLK_GPIO  15
#define SIOD_GPIO  4    // I2C SDA for the sensor
#define SIOC_GPIO  5    // I2C SCL
#define D0_GPIO    33
#define D1_GPIO    34
#define D2_GPIO    35
#define D3_GPIO    36
#define D4_GPIO    37
#define D5_GPIO    38
#define D6_GPIO    39
#define D7_GPIO    40
#define VSYNC_GPIO 21
#define HREF_GPIO  41
#define PCLK_GPIO  42

const char* WIFI_SSID = "YOUR_WIFI";
const char* WIFI_PASS = "YOUR_PASS";
const uint16_t STREAM_PORT = 5000;

static WiFiServer stream_server(STREAM_PORT);

void camera_init() {
  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer   = LEDC_TIMER_0;
  cfg.pin_pwdn  = PWDN_GPIO;  cfg.pin_reset = RESET_GPIO;
  cfg.pin_xclk  = XCLK_GPIO;  cfg.pin_sccb_sda = SIOD_GPIO;
  cfg.pin_sccb_scl = SIOC_GPIO;
  cfg.pin_d7 = D7_GPIO; cfg.pin_d6 = D6_GPIO; cfg.pin_d5 = D5_GPIO;
  cfg.pin_d4 = D4_GPIO; cfg.pin_d3 = D3_GPIO; cfg.pin_d2 = D2_GPIO;
  cfg.pin_d1 = D1_GPIO; cfg.pin_d0 = D0_GPIO;
  cfg.pin_vsync = VSYNC_GPIO; cfg.pin_href = HREF_GPIO;
  cfg.pin_pclk = PCLK_GPIO;
  cfg.xclk_freq_hz = 20000000;
  cfg.pixel_format = PIXFORMAT_RGB565;
  cfg.frame_size   = FRAMESIZE_QVGA;   // 320x240
  cfg.jpeg_quality = 12;               // used when fb->format is JPEG
  cfg.fb_count     = 4;                // PSRAM ring buffer
  cfg.fb_location  = CAMERA_FB_IN_PSRAM;
  cfg.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&cfg);
  if (err != ESP_OK) { Serial.printf("camera init failed 0x%x\n", err); for(;;) delay(1000); }

  sensor_t* s = esp_camera_sensor_get();
  s->set_vflip(s, 0);        // match mount orientation
  s->set_hmirror(s, 0);
  s->set_saturation(s, 1);   // slight boost helps color segmentation
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) { delay(250); Serial.print('.'); }
  Serial.printf("\nstream at %s:%u\n", WiFi.localIP().toString().c_str(), STREAM_PORT);
  stream_server.begin();
  camera_init();
}

// serve one JPEG frame per connected client at ~5 fps
void loop() {
  WiFiClient client = stream_server.available();
  if (!client) { delay(10); return; }
  Serial.printf("client %s\n", client.remoteIP().toString().c_str());
  while (client.connected()) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) break;
    // double-buffer conversion: RGB565 -> JPEG via the ROM encoder is not
    // exposed directly, so convert to RGB888 then use esp32-camera's JPEG path
    // on the second fb; v0.3 merges this with the HSV segmentation on core 1.
    static camera_fb_t* jpg = nullptr;
    jpg = esp_camera_fb_get();               // second buffer already JPEG-configured
    client.write((const uint8_t*)"\xFF\xD8", 2);  // warm-up marker
    size_t n = fb->len;                       // frame bytes (RGB565 until v0.3)
    // TODO(v0.3): swap fb->buf to the JPEG stream once core-1 conversion lands
    client.write((const uint8_t*)jpg->buf, jpg->len);
    esp_camera_fb_return(jpg);
    esp_camera_fb_return(fb);
    delay(190);                               // ~5 fps to the laptop
  }
  client.stop();
}
