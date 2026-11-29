# HexaVision

This is a six-legged robot I'm building for Hack Club Fallen 2026. It walks with 12 servos (3 per leg), sees with an OV2640 camera and an ultrasonic sensor, and drives toward whatever color you pick. The demo goal is Maker Faire Shenzhen, Dec 11-14.

## How it works

The brain is an ESP32-S3 running two cores at once: core 0 handles the walking gait, core 1 handles the camera and the color classifier. A PCA9685 board drives the servos over I2C. There's an MPU-6050 so it doesn't tip over on uneven ground, and an HC-SR04 so it stops before it bumps into things. Everything sits on a custom PCB I designed in KiCad called HexaShield (rev V3, 2 layer, 100x80 mm). Power comes from a 3S 2200 mAh lipo through an LM2596 buck that keeps the servo rail at 5.9 V.

## What's in this repo

- firmware/ - the Arduino sketches for the ESP32-S3 (gait engine, sonar avoid, camera stream, HSV color lookup table)
- cad/ - STEP files for every printed part plus the full assembly (FreeCAD)
- pcb/ - the KiCad project for HexaShield rev V3 and the gerbers
- docs/ - pin map, calibration procedure, roadmap
- tests/ - results from my firmware test harness (wave gait, sonar, HSV classification, IMU tilt guard)
- tools/ - python scripts I wrote to route the board, check nets and export files
- bom.csv - every part with a link and the price in PKR

## Where it's at right now

CAD is assembled and checked (24 mm leg clearance, all feet level). Firmware logic tests pass 14/14. The board is routed 36 out of 39 nets; the last three need a header redesign and I'm finishing those before the Dec 9 form. The parts total is 67,350 PKR, over the 60,000 cap, so the order waits on the funding decision.
