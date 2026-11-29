# KiCad rev V3 pin map groundwork (Nov 14 evening block)

Source of truth: the pin defines in firmware/*.ino, read today. This file
does two things: the conflict table the rev V3 schematic has to resolve, and
a proposed allocation. The proposed rows are marked PROPOSED; they get a
final read-through against the firmware before anything gets routed.

## Current pin usage, as written in the firmware

| Signal | GPIO | File |
|---|---|---|
| I2C SDA (PCA9685 + MPU-6050) | 21 | hexavision_fw.ino |
| I2C SCL | 22 | hexavision_fw.ino |
| battery divider (ADC) | 1 | hexavision_fw.ino |
| sonar TRIG | 4 | hexavision_fw_v05_sonar.ino |
| sonar ECHO (10k/20k divider) | 5 | hexavision_fw_v05_sonar.ino |
| camera XCLK | 15 | cam_stream_m1.ino |
| camera SCCB SDA (SIOD) | 4 | cam_stream_m1.ino |
| camera SCCB SCL (SIOC) | 5 | cam_stream_m1.ino |
| camera D0..D7 | 33..40 | cam_stream_m1.ino |
| camera VSYNC | 21 | cam_stream_m1.ino |
| camera HREF | 41 | cam_stream_m1.ino |
| camera PCLK | 42 | cam_stream_m1.ino |

## Conflicts the modules never hit on the bench

The three bench harnesses were wired independently, so the overlap never
fired, but on one rev V3 board these collide:

| GPIO | Claimed by | Claimed by |
|---|---|---|
| 4 | camera SCCB SDA | sonar TRIG |
| 5 | camera SCCB SCL | sonar ECHO |
| 21 | base I2C SDA | camera VSYNC |

## PROPOSED rev V3 allocation (needs Ronak's sign-off)

- One shared I2C bus for PCA9685 + MPU-6050 + OV2640 SCCB: SDA GPIO8,
  SCL GPIO9. Frees 4, 5 and 21; the camera keeps its bench wiring.
- Sonar stays TRIG 4 / ECHO 5 with the existing divider.
- Camera stays XCLK 15, D0..D7 = 33..40, VSYNC 21, HREF 41, PCLK 42 so
  cam_stream_m1 carries over unchanged.
- Battery divider stays GPIO1.
- PCA9685 /OE wired to a spare GPIO so servos are disabled until the
  firmware enables them (power-on jerk guard).
- VERIFY before routing: D0..D7 include GPIO 35..37, which overlap the
  octal-PSRAM pins on some ESP32-S3 modules. The custom PCB picks the
  module, so check the chosen module's datasheet and pick a variant whose
  PSRAM does not sit on 35..37, or re-map those three camera data pins.
