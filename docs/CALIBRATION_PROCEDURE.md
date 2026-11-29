# HexaVision Bench Calibration Procedure (before first power-up)

## 1. Bench check, no battery
1. USB power only. Confirm the ESP32-S3 boots and the serial monitor opens at 115200.
2. Confirm the PCA9685 ACKs on I2C at 0x40 and the MPU-6050 at 0x68.
3. All 12 servos unplugged at this stage: check 5 V rail stays at 5.9 +/- 0.1 V.

## 2. Servo electrical check
4. Plug in one servo at a time on the bench supply (2 A limit), command neutral 90
   via the serial test mode. Confirm no brownout (rail stays above 5.5 V).
5. Note each servo's idle current; anything over 150 mA at rest goes back.

## 3. Mechanical neutral
6. With the servo horn screws LOOSE, command all servos to neutral.
7. Tighten horns at: hips 90 deg (leg pointing straight out sideways), femurs
   28 deg below horizontal (the neutral stance angle from ASSEMBLY.md).
8. Cycle power and re-command neutral: legs must return to the same pose.

## 4. Trim pass
9. For each leg, lift and set down on a flat plate; the 6 foot pads must all
   touch. Shim trims into the ServoCal table (cal[] in hexavision_fw.ino).
10. Save trims to NVS with the serial 'w' command, power cycle, verify.

## 5. First walk
11. Prop the robot on a stand: run the tripod cycle in the air for 2 full
    cycles, watch for binding or a leg moving wrong.
12. Ground test on the demo mat, 2 cycle lengths, catch at the far end.
13. Sonar test: hand in front, walk must freeze under 20 cm.
