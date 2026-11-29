/**
 * HexaVision firmware v0.3 skeleton - dual-core merge (gait + vision)
 * Core 0: 50 Hz gait loop (tripod/wave walk, turn, sonar avoid, IMU guard)
 * Core 1: OV2640 capture + HSV family classification + decision queue
 * Comm: xQueuePeek-based colorTarget queue, single producer single consumer.
 * Built on v0.2 (Nov 8) which passed FK/IK 200/200 and 720-cmd sweep tests.
 */
#include <Arduino.h>
#include "esp_camera.h"
#include "hsv_lut.h"   // 64 KB RGB565 -> 24 hue buckets (0 = too dark)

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
      fam_hist_local[f] = 1;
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
  for (;;) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb && fb->format == PIXFORMAT_RGB565) {
      classify_frame((const uint16_t*)fb->buf);
      esp_camera_fb_return(fb);
    }
    vTaskDelay(pdMS_TO_TICKS(100));   // ~10 fps classification budget
  }
}

// ---- core 0: gait task (v0.2 walk engine, extended with vision steering) ----
// Steering: if the target is inside the deadband, walk forward; if it drifts
// left/right beyond +/-40 px, turn 4-degree steps toward it; if lost >1.5 s,
// 360-degree scan. Sonar <20 cm still wins over vision.
static void gait_task(void* arg) {
  TickType_t last_wake = xTaskGetTickCount();
  int32_t last_seen = 0;
  for (;;) {
    color_target_t t;
    bool have = (xQueuePeek(target_queue, &t, 0) == pdTRUE);
    if (have && t.valid) last_seen = xTaskGetTickCount();
    bool lost = (xTaskGetTickCount() - last_seen) > pdMS_TO_TICKS(LOSE_TIMEOUT_MS);

    // ... v0.2 gait step here (tripod cycle, 24 deg swing lift, 4 deg turn
    // steps), with heading chosen by the target offset vs deadband ...

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20));   // 50 Hz
  }
}

void setup() {
  Serial.begin(115200);
  i2c_mutex = xSemaphoreCreateMutex();
  target_queue = xQueueCreate(1, sizeof(color_target_t));
  // camera init identical to cam_stream_m1.ino (QVGA RGB565, PSRAM ring)
  xTaskCreatePinnedToCore(vision_task, "vision", 6144, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(gait_task,  "gait",   8192, NULL, 4, NULL, 0);
}
void loop() { vTaskDelete(NULL); }   // all work lives in the two tasks
