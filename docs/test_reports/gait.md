# Walk tuning: test report

| | |
|---|---|
| Purpose | Less body shake, so a steadier camera (#10), before M4 (D-042) |
| Date | 2026-12-13 |
| Tested on | `v0.3.0`, full system headless, detector off |
| Machine | 24 cores, NVIDIA RTX 4060 Laptop GPU, on mains power; real-time factor 0.84 to 0.95 |

## Method
Each walk is a set of values for the walking controller, which was restarted with them inside the
running simulation. The robot walked a 2 m circle around the spawn point at 0.30 m/s, through the
safety filter, steered by the simulator's true position.

- **Shake:** how fast the body rolls and pitches (root mean square, deg/s), from the true pose at 50 Hz.
- **Bounce:** how much the body height varies (standard deviation, mm), without slow changes.
- **Bar:** crossing a 30 cm deep bar on the ground, back and forth; stopped at the first failure.

The scripts are not in the repository: they are Python ROS nodes, and new nodes are C++ (D-028).

## Result: three walks, 10 minutes each (three fresh starts of 200 s)
| | Upstream | **Chosen** | Middle |
|---|---|---|---|
| Foot lift / foot push | 4 cm / 1 cm | **2 cm / 0** | 3.5 cm / 0 |
| Shake, roll / pitch | 52.7 / 37.9 | **32.0 / 22.2** (39% / 41% less) | 40.7 / 29.2 (23% / 23% less) |
| Bounce | 4.8 mm | 4.6 mm | 7.5 mm |
| Speed | 0.31 m/s | 0.30 m/s | 0.30 m/s |
| Falls | 0 | 0 | 0 |
| 2 cm bar | 6 of 6 | 6 of 6 | 6 of 6 |
| 3 cm bar | 6 of 6 | **stuck on the first try** | 6 of 6 |
| 4 cm bar | crossed once, then fell | not tried | not tried |

## Pass marks
| Mark set in the plan | Chosen walk |
|---|---|
| At least 25% less shake | Met |
| 0.27 m/s or more | Met |
| No more falls than before | Met |
| Crosses every bar the upstream walk crosses | **Not met** (3 cm) |
| Standing height unchanged | Not measured; the body height setting is unchanged |
| Detector still at 5 Hz or more | Not measured; nothing in the detector changed |

No walk met every mark. The systems engineer chose the smoothest one, and asked for no further
simulator tests.

## Other settings tried (40 s each)
| Setting | Shake, roll / pitch |
|---|---|
| Foot lift 2 cm, push 0.5 cm / 1 cm | 35 / 25, 38 / 28 |
| Foot lift 2.5 cm, push 0.5 cm | 42 / 31 |
| Foot lift 3 cm, push 0 | 40 to 41 / 30 (stuck on the 3 cm bar) |
| Foot lift 7 cm | 60 / 50 |
| Feet 1 to 2 cm forward or back | no better |
| Quicker steps (0.20 s) or slower (0.35 s) | 70 / 60, 71 / 46 |
| Joints more damped, or stiffer and more damped | 68 / 42, 67 / 42 |

## Open points
- The upstream walk fell once on open ground, 4.5 s into another run (#23). The chosen walk did not
  fall, but one fall is too few to call it safer.
- Not tested: the 22 deg embankment, and the chosen walk over the whole test route.
- The camera still shakes. Steadying the video in software is the next step if it is needed (#10).
