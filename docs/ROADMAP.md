# HEXAVISION ROADMAP (written Nov 8, 2026 afternoon)

Done so far: CAD validated (24 mm clearance, level feet), firmware v0.2
logic-validated, v0.3 studies finished today (wave gait, HSV family fix,
dual-core skeleton, heading controller, PCB rev V2 checks, show loop,
servo calibration module). Site: 44 XP, 33 days left.

## Milestones
- Nov 8-10: order decision for the 12 servos + PCA9685 + chassis (BOM
  PKR 38,750). Hardware lead time is the critical path: JLCPCB fab is
  7-12 days, AliExpress servo shipping to Pakistan 10-15 days.
- Nov 10-14: PCB rev V2 files finalized, order placed as soon as the
  budget question comes back from the Fallen team (email sent Nov 8).
- Nov 14-25: firmware v0.3 merge completed on hardware; camera milestone
  M1 (cam_stream) wired on a bench; HSV LUT bench-calibrated per the
  calibration procedure.
- Nov 25 - Dec 1: integration - walk + turn + vision + sonar on the real
  bot; endurance test (target: one full Maker Faire day on the 3S pack
  with 30% reserve).
- Dec 1-8: show polish (show_loop), journal finalization, final form
  submission (site deadline Dec 9).
- Dec 9-10: travel prep, packing list, spare battery pack, spare servo.
- Dec 11-14: Maker Faire Shenzhen.

## The one risk
Hardware money and shipping lead time. Everything software-side can be
finished by Nov 25 even without the parts, but the assembled robot needs
parts in hand by ~Nov 20 to leave a week of integration.
