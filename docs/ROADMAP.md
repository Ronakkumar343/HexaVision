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

## Overnight leg Nov 29->30 (waves 23:00-06:10 PKT, Fo)

Timer: session 1 (evening 18:05-19:12) banked 0.22h; session 2 (22:53-04:53) counted 6h, wrapped honest 1.35h; session 3 (05:20-06:09) counted 0.8h, wrapped honest 0.23h. ~1.8h honest work banked across the combined Nov 29+30 entry.

Work done overnight, commits pushed to origin/main:
- 53eb1a3: README + submission checklist synced to bom.csv totals (50,961 PKR in-cart w/ delivery, 78,961 full build).
- 670ab6f: tools path repair (net checker, gerber exporter, A* router back on pcb/), net checker re-run 40/40 PASS (ERC-clean), router re-run from committed board 35/39 w/ rip-up evidence.
- af7fe67: docs/SHOWOFF_SHORTLIST.md (5 picks prepped for the Fallen show-off step).
- b5cafac: docs/ROUTING_BLOCKERS.md (36/39 committed state, why CAM_D3/EN_RC fail from scratch, J5 camera-header redesign is the fix, I2C_SCL follows) + checklist pointer fix.
- 95dc2d8: docs/FUNDING_LEVERS.md (4 levers for the ~28,000 PKR servo gap; Ronak's pick pending).

Checks that held: repo_audit.py 11/11 PASS, integration sim re-run byte-matches the Nov 29 stored results (reproducible post-restore).

Pending: journal for the combined Nov 29+30 entry is STAGED, not posted - Ronak's 2-3 lines in his own words come first. 8 shots in journal_shots_nov30_overnight (01-08).
