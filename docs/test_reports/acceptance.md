# Acceptance report (Gate 3)

Release candidate for `v1.0.0`. Every business requirement and KPI of the [BRD](../brd.md), with its result and
where the evidence is. "Accepted" means: not fully
measured, and accepted like that by the systems engineer (D-051).

## KPIs
| KPI | Target | Result | |
|---|---|---|---|
| KPI-1 Detection rate | 85% over 3 runs | not measured (D-043). Two single runs: 30 of 30 hazards both times | Deferred |
| KPI-2 False alerts | 2 per run, over 3 runs | not measured (D-043). Two single runs: 1 each | Deferred |
| KPI-3 Map accuracy | 90% within 1 m | not measured, there is no map (D-043) | Deferred |
| KPI-4 Safety stop | 10 of 10 approaches blocked | 10 of 10: forward, backward, left and right ([M5](M5.md)) | PASS |
| KPI-5 Any robot | 0 code changes | 0 lines of code changed in detection, mapping, safety, teleop and operator for the rover; both robots pass the system check in two worlds ([M5](M5.md)) | PASS |
| KPI-6 Setup | 30 minutes, one command | one command: done. Time: not measured with a person. The image builds in about 14 minutes on the project computer. Accepted without the timed run (D-051) | Accepted |
| KPI-7 On time | Musts done by day 5 (2026-12-15) | started 2026-12-11; the last Must closed on 2026-12-14, day 4 | PASS |

## Business requirements
| ID | Requirement | Priority | Evidence | |
|---|---|---|---|---|
| BR-01 | Drive with the joystick | Must | [M1](M1.md): all directions, 3 of 3. [M5](M5.md): the demo driven by hand with the DualSense, in Docker. Not done: the whole test route by hand with the operator screen on a second device; accepted without it (D-051) | Accepted |
| BR-02 | Live video | Must | [M5](M5.md): longest gap on the test route 0.15 s (limit 2 s) | PASS |
| BR-03 | Terrain with 3 zones and hazards | Must | [M2](M2.md): flat, rolling, steep; 30 hazards; rocks over the whole map. The steep zone is an artificial embankment (#21) | PASS |
| BR-04 | Hazard alerts | Must | [Model card](../model_card.md): at least 91% found per class on the test images (target 85%). [M5](M5.md): alert within 0.97 s (limit 1.5 s) | PASS |
| BR-05 | Hazard map | Won't (this phase) | D-043 | Deferred |
| BR-06 | Won't walk onto a hazard | Should | KPI-4 | PASS |
| BR-07 | Video, alerts and safety state on one screen | Should | [M5](M5.md): all 5 states shown. Not checked on a second device; accepted without it (D-051) | Accepted |
| BR-08 | Report where the robot can move | Should, deferred | D-043. Findings so far: #23 and the speed tests in [M5](M5.md) | Deferred |
| BR-09 | Any robot | Must | KPI-5 | PASS |
| BR-10 | Easy setup | Should | KPI-6 | Accepted |
| BR-11 | Demo video, README, architecture overview | Must | [README](../../README.md) and diagram: done. [Four clips](../../README.md#videos): the Go2 and the rover find a mine and are blocked before it (D-051) | PASS |
| BR-12 | Model trained on simulated images | Could | [M3](M3.md), [model card](../model_card.md) | PASS |
| BR-13 | Tested on real mine photos | Could | Not done (#28) | Not done |
| BR-14 | Physical Go2 | Won't (this phase) | | Deferred |

The project succeeds when every Must passes and BR-06, BR-07 and BR-10 pass too (BRD, changed by D-043).

## Known limits
- A mine the camera never saw is not on the list, so the robot can still step onto it backwards or sideways.
- The detector still takes a rock for a mine now and then. The robot then won't walk at that rock until a restart.
- Position comes from the simulator, **for the simulation only. A real robot needs accurate GNSS** (D-044).
- The Go2 fell in 1 of 10 starts, without a drive command (#23), and it can fall on long slopes of 7 degrees or
  more, at any speed. Above 0.4 m/s it also falls in the hills of the demo world, so that is its limit.
- The video shakes a little with the steps (#10).
- The safety filter does not notice when the emergency-stop signal itself is missing (#11).
- The detector was trained on green ground only.
