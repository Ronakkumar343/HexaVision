# HexaVision

A six-legged robot I'm building for Hack Club Fallen 2026 (project
prj_EnaF8w). It walks forward, backward and sideways, sees obstacles with
an ultrasonic sensor, spots colored objects with its camera, and drives
toward the color you pick. Demo target: Maker Faire Shenzhen, Dec 11-14.

## What it is and how it works

- 12x DS3218MG servos (3 per leg, 6 legs) driven by a PCA9685 over I2C
- ESP32-S3 as the brain, dual core: core 0 runs the gait, core 1 runs vision
- OV2640 camera, RGB565 frames at about 10 fps for the color classifier
- HC-SR04 sonar for obstacle stop/avoid, MPU-6050 IMU for tilt guard
- 3S 2200 mAh pack, LM2596 buck holding the servo rail at 5.9 V
- Custom HexaShield PCB (rev V3, 2-layer 2oz, 100x80 mm) carries it all

## Why I made it

I wanted a robot that doesn't just drive around wheels: six legs can climb
small stuff and keep its balance, and adding vision means it can actually
react to what it sees instead of bumping into it. Also building it for the
Fallen funding program and for my MIT portfolio, one honest hour at a time.

## Screenshots

Full 3D assembly:
![assembly iso](images/01_assembly_iso.png)
![assembly side](images/02_assembly_side.png)
![assembly front](images/03_assembly_front.png)

PCB and electronics:
![pcb full](images/05_pcb_full.png)
![schematic](images/06_schematic.png)
![board iso](images/07_board_iso.png)
![vision frame budget](images/04_vision_frame_budget.png)

Wiring / pinout: see docs/PINMAP.md for the full rev V3 pin allocation and
the conflict table it resolves.

## Repo layout

- firmware/ - ESP32-S3 Arduino sketches (gait, sonar, camera, vision LUT)
- cad/ - STEP files per part plus the full v2.4d assembly (.FCStd + .step)
- pcb/ - HexaShield rev V3 KiCad sources (.kicad_pro/.sch/.pcb/.prl) + gerbers.zip
- kicad_libs/ - the symbol libraries the schematic pulls from
- bom.csv - bill of materials, one link per part, prices in PKR
- BOM.md - the same bill of materials as a viewable table, prices in USD
  with the exchange rate noted and one source link per part
- docs/ - pinmap, calibration procedure, submission checklist, roadmap
- tests/ - logged results from the firmware test harness
- tools/ - the scripts that built the board (router, net checker, exporters)

## Status

CAD v2.4d assembled and checked (24 mm leg clearance, all feet level).
Firmware logic suite passing (14/14 checks: wave gait, sonar avoid, HSV
classification, IMU tilt guard, power budget). BOM refreshed Nov 29 with real
Daraz cart prices and delivery to Mithi: 50,961 PKR for the 16 items sitting
in the cart (4 of 12 servos included), about 9,000 under the 60,000 cap, but
the complete build with all 12 servos, PCB fab and the ESP32-S3 module reads
78,961, about 19,000 over, so the servo gap needs a decision before ordering.
The same BOM in USD lives in BOM.md: 297.32 USD for the complete build at the
Dec 5 rate.
