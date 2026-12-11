# hrq_bringup

Launch files, one configuration profile per robot (`config/robots/<robot>.yaml`), and the developer view layouts. Robot-specific package.

Status: skeleton (M1 T1). Implemented in M1 (T5).

## Topics
Defaults from the SyRS "Interface requirements". Every name is a parameter or a remap.

Starts the other packages; topics are set through the robot profile and launch arguments.

## Parameters
None yet. Every tunable value will be a ROS parameter with its default in `config/*.yaml`.
