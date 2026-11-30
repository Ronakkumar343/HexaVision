/**
 * HexaVision firmware v0.3 skeleton - dual-core merge (gait + vision)
 * Core 0: 50 Hz gait loop (tripod/wave walk, turn, sonar avoid, IMU guard)
 * Core 1: OV2640 capture + HSV family classification + decision queue
 * Comm: xQueuePeek-based colorTarget queue, single producer single consumer.
 * v0.3 add: JPEG laptop stream served from the vision task (one fb per
 * tick, frame2jpg q12 on core 1; ~5 fps, core 0 untouched).
 * Built on v0.2 (Nov 8) which passed FK/IK 200/200 and 720-cmd sweep tests.
 */
#include <Arduino.h>
#include "esp_camera.h"
#include "hsv_lut.h"   // 64 KB RGB565 -> 24 hue buckets (0 = too dark)
#include "fw_v03_core1_jpeg.h"   // core-1 JPEG stream (see fw_v03_core1_jpeg.h)
#include "fw_v03_gait.h"        // core-0 gait engine: v0.2 walk + steering + tilt trim + sonar layer
#include "esp_task_wdt.h"       // task watchdog, fed at the top of each task tick

// ---- shared color target ----
typedef struct { int16_t cx, cy; uint16_t area; uint8_t family; bool valid; } color_target_t;
static QueueHandle_t target_queue;      // vision -> gait
static SemaphoreHandle_t i2c_mutex;     // shared I2C bus guard

enum ColorFamily : uint8_t { FAM_NONE = 0, FAM_RED = 1, FAM_GREEN = 2, FAM_BLUE = 3 };

// HSV buckets -> family (the Nov 8 lighting test: 100% family-stable across
// 4000 varied-exposure samples per color, vs 50-92% for raw 24-bucket hue)
static inline ColorFamily family_from_bucket(uint8_t b) {
  if (b >= 22 || b <= 3)  return FAM_RED;
  if (b >= 7 && b <= 11)  return FAM_GREEN;
  if (b >= 13 && b <= 19) return FAM_BLUE;
  return FAM_NONE;
}

// ---- core 1: vision task ----
// Runs the HSV family classification on QVGA RGB565 frames and, when the
// selected color covers a stable centroid (2-of-3 frame agreement), posts the
// target to the gait loop. Deadband +/-40 px around image center keeps the
// camera from hunting.
#define IMG_W 320
#define IMG_H 240
#define DEADBAND_PX 40
#define LOSE_TIMEOUT_MS 1500

static uint8_t tick_served = 0;   // last jpeg_stream_close_if_dead() report
static color_target_t last_target = {};
static bool fam_seen[3][3] = {};   // 2-of-3 window: [frame slot][family 1..3]

static void classify_frame(const uint16_t* fb) {
  // decimate 4x for CPU budget: 80x60 class cells
  int cx_sum = 0, cy_sum = 0, n = 0;
  uint8_t fam_hist_local[3] = {};
  for (int y = 0; y < IMG_H; y += 4) {
    const uint16_t* row = fb + y * IMG_W;
    for (int x = 0; x < IMG_W; x += 4) {
      uint8_t bucket = HSV_LUT[row[x]];
      ColorFamily f = family_from_bucket(bucket);
      if (f == FAM_NONE) continue;
      fam_hist_local[f-1] = 1;   // 0-based: slot 3 was an out-of-bounds write
                                 // and the votes read f-1, so red/green/blue
                                 // never matched their own history slots
                                 // (integration_sim_nov29: shipped code
                                 // classified solid red as GREEN)
      cx_sum += x; cy_sum += y; n++;
    }
  }
  if (n < 40) return;   // too few matching cells
  color_target_t t;
  t.cx = cx_sum / n; t.cy = cy_sum / n;
  t.area = n;
  // pick the family that passed the 2-of-3 window
  int votes[4] = {};   // votes[family] = frames in the 3-frame window that saw it
  for (int f = 1; f <= 3; f++) {
    votes[f] = (fam_hist_local[f-1] ? 1 : 0) + (fam_seen[0][f-1] ? 1 : 0) + (fam_seen[1][f-1] ? 1 : 0);
  }
  // 2-of-3 agreement across frames, current frame included
  t.family = (votes[1] >= 2) ? FAM_RED : (votes[2] >= 2) ? FAM_GREEN :
             (votes[3] >= 2) ? FAM_BLUE : FAM_NONE;
  t.valid = (t.family != FAM_NONE);
  xQueueOverwrite(target_queue, &t);
  // shift the 2-of-3 window and record this frame's families
  for (int f = 0; f < 3; f++) {
    fam_seen[0][f] = fam_seen[1][f];
    fam_seen[1][f] = fam_seen[2][f];
    fam_seen[2][f] = fam_hist_local[f];
  }
}

static void vision_task(void* arg) {
  TickType_t last_wake = xTaskGetTickCount();
  esp_task_wdt_add(NULL);        // this task feeds itself, WDT timeout 5 s
  for (;;) {
    esp_task_wdt_reset();        // feed FIRST: encode+send sits in this tick and can stall
    jpeg_stream_poll();          // accept a viewer if one is waiting
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb && fb->format == PIXFORMAT_RGB565) {
      classify_frame((const uint16_t*)fb->buf);
      // same fb the HSV pass just used: encode in-place for the laptop
      // viewer at ~5 fps (send every other tick). No second fb, so M1's
      // two-buffer hack dies here; frame2jpg runs on core 1, gait core 0
      // is untouched.
      static uint8_t tick = 0;
      bool send_tick = (++tick & 1) == 0;   // encode every other 100 ms tick -> ~5 fps
      if (jpeg_stream_active() && send_tick) jpeg_stream_send(fb);
      esp_camera_fb_return(fb);
      tick_served = jpeg_stream_close_if_dead();   // drop a hung-up viewer
    }
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100));  // ~10 fps classify, ~5 fps send
  }
}

// ---- core 0: gait task (v0.2 walk engine, extended with vision steering) ----
// Steering: if the target is inside the deadband, walk forward; if it drifts
// left/right beyond +/-40 px, turn 4-degree steps toward it; if lost >1.5 s,
// 360-degree scan. Sonar <20 cm still wins over vision.
static SteerState steer;

static void gait_task(void* arg) {
  TickType_t last_wake = xTaskGetTickCount();
  esp_task_wdt_add(NULL);
  uint8_t slow_tick = 0;                 // sonar + IMU polled at 10 Hz, servos at 50 Hz
  float dist_cm = 999.0f, pitch = 0, roll = 0;
  steer.last_seen_ms = millis();       // boot: walk forward first, scan only after a real loss
  for (;;) {
    esp_task_wdt_reset();        // 50 Hz tick: fed before any blocking servo/I2C work
    color_target_t t;
    bool have = (xQueuePeek(target_queue, &t, 0) == pdTRUE) && t.valid;

    if (++slow_tick >= 5) {              // 10 Hz sensor poll
      slow_tick = 0;
      dist_cm = read_distance_cm();
      bool ok = mpu_read_tilt(pitch, roll);
      apply_trim(pitch, roll, ok);
    }
    int16_t dx = have ? (t.cx - IMG_W / 2) : 0;
    GaitCmd cmd = gait_steer(steer, have, dx, dist_cm, pitch, roll, millis());

    switch (cmd) {
      case CMD_WALK:   steer.last_phase = fmodf(millis() / GAIT_CYCLE_MS, 1.0f);
                       gait_step(steer.last_phase); break;
      case CMD_TURN:   gait_turn(fmodf(millis() / GAIT_CYCLE_MS, 1.0f),
                                 (dx > 0 ? TURN_STEP_DEG : -TURN_STEP_DEG)); break;
      case CMD_SCAN: {
        float ph = fmodf(millis() / GAIT_CYCLE_MS, 1.0f);
        if (ph < steer.last_phase) steer.scan_deg += SCAN_STEP_DEG;  // one step per cycle
        steer.last_phase = ph;
        gait_turn(ph, SCAN_STEP_DEG);
        break;
      }
      case CMD_WAVE:   gait_wave(fmodf(millis() / WAVE_CYCLE_MS, 1.0f), 7.0f); break;
      case CMD_FREEZE: /* hold stance: no servo writes this tick */ break;
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20));   // 50 Hz
  }
}

void setup() {
  Serial.begin(115200);
  i2c_mutex = xSemaphoreCreateMutex();
  gait_init(i2c_mutex);       // gait engine shares the I2C bus with core 1
  target_queue = xQueueCreate(1, sizeof(color_target_t));
  // watchdog: 5 s timeout, panic reset on a hung task. Idle tasks are NOT
  // subscribed (idle_core_mask 0): the two work tasks feed themselves.
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdt_cfg = {};
  wdt_cfg.timeout_ms = 5000;
  wdt_cfg.idle_core_mask = 0;
  wdt_cfg.trigger_panic = true;
  esp_task_wdt_reconfigure(&wdt_cfg);
  #else
  esp_task_wdt_init(5, true);
  #endif
  // camera init identical to cam_stream_m1.ino (QVGA RGB565, PSRAM ring)
  camera_init();
  jpeg_stream_begin();   // M1 stream server, now served from the vision task
  xTaskCreatePinnedToCore(vision_task, "vision", 6144, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(gait_task,  "gait",   8192, NULL, 4, NULL, 0);
}
void loop() { vTaskDelete(NULL); }   // all work lives in the two tasks
