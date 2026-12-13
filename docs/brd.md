# Business Requirements Document: Hazard Reconnaissance Quadruped (HRQ)

Dec 9, 2026 · @ali

## Document control

This BRD is the reference against which the HRQ project is accepted or rejected at the end of the 5-day delivery window. The success criteria in this document are the only measure of project success; later technical documents (system requirements, architecture, test plan) must trace back to the business requirement IDs here.

| Field | Value |
| --- | --- |
| Project | Hazard Reconnaissance Quadruped (HRQ) |
| Document | Business Requirements Document (BRD) |
| Version | 0.1 (draft for customer review) |
| Author role | Systems engineer (requirements owner) |
| Customer | Humanitarian demining operator (customer interview held before this draft) |
| Next documents | System Requirements Specification (SRS), architecture description, acceptance test plan |

## Background and problem statement

The customer needs a way to survey ground for explosive hazards without putting a person on that ground. Today, surveying a suspected hazardous area means sending trained staff into it on foot, which is slow, expensive and puts lives at risk.

A legged robot can walk uneven ground that wheeled robots struggle with, and can carry a camera into the area while the operator stays at a safe standoff distance. Before investing in hardware, the customer wants proof that the full concept works end to end: an operator drives the robot remotely, sees what it sees, is alerted to likely hazards, and receives a map of where those hazards are.

The customer also does not want a one-off demo. The same software should later move to a real robot, or to a different robot platform, with minimal rework.

**Problem to solve:** demonstrate, in simulation and within 5 days, a remotely operated quadruped that detects and maps surface hazards, built on a reusable, robot-independent software foundation.

## Business objectives

The project commits to five objectives. Each one is measured by the success criteria later in this document.

| ID | Objective | Why it matters to the customer |
| --- | --- | --- |
| BO-1 | Keep the operator out of the hazard area by giving full remote control and live video of the robot | Removes people from the most dangerous part of survey work |
| BO-2 | Alert the operator automatically when a likely hazard appears in the camera view | Reduces reliance on the operator spotting small objects on a video feed |
| BO-3 | Produce a map of detected hazards with their estimated positions (deferred to the extension, D-043) | Gives clearance teams a usable output, not just a video recording |
| BO-4 | Prove the robot can move across varied, rough terrain and identify where its mobility limits are | Tells the customer which ground types the concept is suited for |
| BO-5 | Build the software so it can move to a real robot or another platform without rewriting the core | Protects the customer's investment beyond this proof of concept |

## Stakeholders and users

The operator is the primary user; the customer's program lead is the person who accepts the project.

| Stakeholder | Role | What they need from HRQ |
| --- | --- | --- |
| Customer program lead | Sponsor, accepts the deliverable | Evidence that the concept works and can grow into a real system |
| Robot operator | Primary user | Simple joystick control, clear video, alerts they can trust, a safe-stop they do not have to think about |
| Clearance team lead | Consumer of the output | A hazard map with positions they can plan clearance around |
| Future integration engineer | Maintainer | Clear structure and documentation to add a new robot, sensor or detection model |
| Systems engineer (author) | Requirements owner, delivery lead | A fixed, testable definition of done |

## Scope

HRQ is a simulation-only proof of concept. Anything that needs physical hardware or field-grade accuracy is out of scope for this phase and listed below as a future phase.

**In scope**

- Simulated Unitree Go2 quadruped in a large outdoor world with rough terrain zones of increasing difficulty
- Joystick teleoperation of the robot
- Live video stream from a robot-mounted camera to the operator
- Automatic detection of surface hazards (simulated landmines and similar objects) in the video
- A list of detected hazards with their estimated positions, used by the safety stop
- An automatic safety stop that prevents the robot from walking onto a detected hazard, in any direction
- An operator view that shows video, alerts and the safety state together
- Packaging, documentation and a recorded demonstration

**Out of scope (future phases)**

- Operation of a physical robot
- A hazard map for the operator and clearance teams (BR-05), and a mobility report per terrain zone (BR-08), deferred on 2026-12-13 (D-043)
- Buried-object detection (ground-penetrating radar, metal detectors, thermal sensing)
- Field-grade detection accuracy or certification for live demining
- Autonomous navigation or area coverage planning
- Terrain-adaptive (learned) locomotion
- Multi-robot operation

## Business requirements

The project is accepted only if every Must requirement passes its acceptance criterion; Should requirements are expected, and Could requirements are optional extras. Each requirement traces to a business objective (BO) above.

| ID | Requirement | Objective | Priority | Acceptance criterion |
| --- | --- | --- | --- | --- |
| BR-01 | The operator can drive the robot with a handheld joystick: forward, backward, sideways and turning | BO-1 | Must | The operator completes the full test route using only the joystick |
| BR-02 | The operator sees live video from a camera on the robot | BO-1 | Must | Video stays live for the whole test route, with no gap longer than 2 seconds |
| BR-03 | The simulated world contains large outdoor terrain with zones of increasing difficulty and placed hazards | BO-4 | Must | At least 3 zones (flat, rolling hills, steep slope) with rocks scattered over the whole world, and at least 10 hazards placed along the route (D-032) |
| BR-04 | The system alerts the operator when a likely hazard is in the camera view | BO-2 | Must | At least 85% of hazards within the detector's working range are found on the test images (M3 result: 94 to 99% per class), and the alert appears on the operator screen. KPI-1 and KPI-2 on the test route are deferred (D-043) |
| BR-05 | Each detected hazard is placed on a map at its estimated position | BO-3 | Won't (this phase), was Must | Deferred to the extension (D-043). This phase only keeps a list of positions for the safety stop |
| BR-06 | The robot refuses to walk onto a detected hazard in whichever direction it is driven, while still allowing the operator to turn and walk away | BO-1, BO-2 | Should | Meets KPI-4 |
| BR-07 | The operator sees video, alerts and the safety state together in one view (the hazard map is deferred, D-043) | BO-1, BO-3 | Should | A single operator screen shows all three during the demo |
| BR-08 | The project reports where the robot can and cannot move reliably | BO-4 | Should, deferred (D-043) | A pass or fail result is recorded for each terrain zone, with the failure mode described |
| BR-09 | Detection, mapping and safety work on any robot that provides a camera and position data, without code changes | BO-5 | Must | Meets KPI-5 |
| BR-10 | A new user can install and run the full demo from the documentation alone | BO-5 | Should | Meets KPI-6 |
| BR-11 | The project is delivered with a demo video, a README and an architecture overview | All | Must | All three delivered by the end of day 5 |
| BR-12 | The detection model is trained on images generated from the project's own simulation | BO-2 | Could | The trained model scores higher than the off-the-shelf model on KPI-1 |
| BR-13 | Detection is evaluated on a public dataset of real landmine images | BO-2 | Could | Results on the real-image dataset are reported in the README |
| BR-14 | The system operates a physical Unitree Go2 | BO-5 | Won't (this phase) | Deferred to a future phase |

## Success criteria and KPIs

HRQ is a success when all Must requirements pass, at least 3 of the 4 Should requirements pass, and everything is delivered by the end of day 5. BR-08 is one of those four and is deferred (D-043), so BR-06, BR-07 and BR-10 must all pass. KPI-1, KPI-2 and KPI-3 are deferred too and are reported as not measured. The KPIs below are the measurable thresholds behind those requirements; targets are proposed in this draft and confirmed with the customer at sign-off.

All KPIs are measured on a fixed **test route**: a predefined walk through every terrain zone that passes every placed hazard at least once. Each test is run 3 times, and the simulation provides the true hazard positions to score against.

| KPI | Measures | Target | How it is measured |
| --- | --- | --- | --- |
| KPI-1 (deferred) | Detection rate | At least 85% of hazards that enter the camera view trigger an alert | Alerts counted against hazards passed, averaged over 3 runs |
| KPI-2 (deferred) | False alerts | No more than 2 false alerts per run | Alerts with no hazard present, averaged over 3 runs |
| KPI-3 (deferred) | Map accuracy | At least 90% of mapped hazards within 1.0 m of their true position | Map positions compared with true positions from the simulation |
| KPI-4 | Safety stop | 100% of approaches within 1.5 m of a detected hazard are blocked, in every direction of travel | 10 deliberate approach attempts toward hazards: forward, backward and sideways |
| KPI-5 | Platform independence | Zero code changes to detection, mapping and safety when switching to a second robot configuration | The system runs with a second configuration (different camera and topic names) by changing configuration files only |
| KPI-6 | Ease of setup | Full demo running within 30 minutes on a clean machine, started with one command | A setup run that follows only the README |
| KPI-7 | Delivery on time | All Must requirements met by the end of day 5 | Checked against the requirements table at the final review |

## Assumptions and constraints

The 5-day, part-time schedule is the binding constraint: it is why the project reuses existing open-source components wherever they exist and builds only what is missing.

**Constraints**

- Delivery window: 5 calendar days, part-time availability
- Platform: ROS 2 Jazzy with Gazebo Harmonic, chosen for team familiarity and native ROS 2 integration
- Hardware: one workstation with a mid-range NVIDIA GPU; NVIDIA Isaac Sim is excluded because the GPU does not meet its requirements
- Development approach: AI-assisted development (Claude Code) for implementation, with the systems engineer owning requirements, design decisions and verification
- Licensing: reused components must allow the customer to extend the system later; any copyleft license (for example GPL-3.0) is flagged before it is adopted

**Assumptions**

- The open-source Unitree Go2 package for ROS 2 Jazzy and Gazebo Harmonic (khaledgabr77/unitree\_go2\_ros2) runs as documented and provides walking control
- Simulated hazards are surface-laid and visible to an ordinary color camera
- Detection performance in simulation demonstrates the concept only; it does not predict performance on real ground
- The robot's position comes from the simulator. This is for the simulation only: a real robot will use GNSS, accurate to a few centimetres (RTK) and with a heading source, for the safety stop to work at 1.5 m (D-044)
- A standard USB or Bluetooth game controller is available for teleoperation

## Risks and mitigations

The two highest risks are the robot's walking on rough terrain and the detector's accuracy on simulated objects; both have a fallback that keeps the Must requirements achievable.

| Risk | Likelihood | Impact | Mitigation and fallback |
| --- | --- | --- | --- |
| The walking controller does not adapt to terrain, so the robot stumbles or falls in rocky or steep zones | High | Medium | Expected limitation; recorded as a finding under BR-08. The test route avoids zones the robot cannot cross. Terrain-adaptive walking is a future phase |
| A detector trained on real photos does not recognize simulated hazard models | High | High | Train on images captured in the simulation (BR-12). Fallback: detect distinct stand-in objects with an off-the-shelf model so the full pipeline is still demonstrated |
| A large world with a live camera runs too slowly on the available GPU | Medium | Medium | Limit the world to about 200 m by 200 m and use simple models; reduce camera resolution if needed |
| Setup of the reused Go2 package takes longer than planned | Medium | High | Day 1 is reserved for this; if the package is not walking by the end of day 1, scope is cut to the Must requirements only |
| A reused component's license restricts later commercial use | Low | Medium | Check licenses before adoption; prefer writing a small in-house component where a dependency is copyleft |
| Part-time availability shortens the working days | Medium | High | Must requirements are done first; Could requirements are only started after all Must requirements pass |

## Deliverables and milestones

The project delivers six items by the end of day 5, with three gates where progress is checked against this BRD.

| Day | Phase | Work | Gate at end of day |
| --- | --- | --- | --- |
| 1 | Foundation | Go2 sim running, joystick control, camera and video, package skeleton | Gate 1: robot walks on joystick, video live |
| 2 | World | Terrain zones, hazard models, test route fixed, zone walk tests | |
| 3 | Detection | Detector node, sim image capture, model fine-tune, KPI-1/KPI-2 check | Gate 2: alerts fire on simulated hazards |
| 4 | Map and safety | Hazard list, safety stop in every direction, KPI-4 check (D-043) | |
| 5 | Operator view and delivery | Operator view, Docker and README, second robot profile, demo video, acceptance run | Gate 3: acceptance review against KPIs |

If Gate 1 fails, scope is cut to the Must requirements only. If Gate 2 fails, the stand-in object fallback from the risk table is used.

| Deliverable | Covers |
| --- | --- |
| Source repository with ROS 2 packages and configuration per robot | BR-01 to BR-07, BR-09 |
| Simulated world with terrain zones, hazards and the fixed test route | BR-03, BR-08 |
| Detection model with test results | BR-04, BR-12, BR-13 |
| README, architecture overview and a guide to adding a new robot | BR-09, BR-10, BR-11 |
| Demo video, 3 minutes or less | BR-11 |
| Acceptance report scoring every KPI | All |

## Glossary

| Term | Meaning |
| --- | --- |
| BRD | Business Requirements Document: what the customer needs and how success is judged |
| SRS | System Requirements Specification: the technical requirements derived from this BRD |
| Teleoperation | Driving a robot remotely, here with a joystick |
| Hazard | A surface-laid landmine or similar explosive object, represented in simulation by a 3D model |
| Test route | The fixed walk through all terrain zones used to measure every KPI |
| Standoff distance | The safe distance between the operator and the hazard area |
| ROS 2 | Robot Operating System 2, the software framework that connects the system's parts |
| Gazebo | The open-source robot simulator used for the world and the robot |
| MoSCoW | Prioritization scheme: Must, Should, Could, Won't |

## Sign-off

Approval of this BRD fixes the scope and success criteria for the 5-day delivery. Changes after sign-off need agreement from both parties.

| Role | Name | Decision | Date |
| --- | --- | --- | --- |
| Customer program lead |  | Pending |  |
| Systems engineer | @ali | Pending |  |
