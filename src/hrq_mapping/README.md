# hrq_mapping

Turns detections into a list of confirmed hazards with positions. The safety filter uses the list to
block walking towards them. Robot-agnostic.

The full hazard map (markers, CSV export, map accuracy) is deferred until the project is extended
(D-043).

## Node `hazard_list` (C++)
For every `/hrq/detections` message (`include/hrq_mapping/hazard_list.hpp` holds the logic, ROS-free):

1. Find the depth image of the same moment, and take the median depth in the middle of each box.
2. Turn box and depth into a position: camera parameters, camera mount (TF), then the robot position
   at the moment of the image. Boxes without depth or farther than `max_range_m` are skipped.
3. Sightings within `merge_radius_m` of each other are one hazard, whatever their class. After
   `confirm_count` sightings it goes on the list and stays there until the node restarts.
4. Publish the list, also when it is empty. If depth, camera parameters, the camera mount or the
   robot position are missing, nothing is published, so the safety filter notices and blocks.

A false detection seen `confirm_count` times in one spot stays on the list until a restart.

## Robot position: GNSS on a real robot
`pose_topic` is the simulator's true pose. **That is for the simulation only: a real robot will use
GNSS** (D-044), published as `nav_msgs/Odometry` and set by `topics.pose` in the robot profile. The
code doesn't change. The 1.5 m safety stop needs accurate GNSS (RTK, a few centimetres; plain GNSS is
off by metres) and a heading source.

The message's `header.frame_id` becomes the frame of the hazard positions, and its `child_frame_id`
is the robot frame the camera mount is looked up from.

```bash
ros2 launch hrq_mapping mapping.launch.py
ros2 topic echo /hrq/hazards
```

## Topics
| Topic (default) | Direction | Type | QoS / rate |
|---|---|---|---|
| `/hrq/detections` | in | vision_msgs/Detection2DArray | reliable |
| `/camera/depth/image_raw` | in | sensor_msgs/Image (32FC1, m) | reliable, depth 1 (D-014) |
| `/camera/camera_info` | in | sensor_msgs/CameraInfo | sensor data |
| `/odom/ground_truth` | in | nav_msgs/Odometry | sensor data |
| `/tf`, `/tf_static` | in | TF2 | camera mount only |
| `/hrq/hazards` | out | hrq_interfaces/HazardArray | reliable + transient_local; once per detector message |

## Parameters
`config/hazard_list.yaml` (no defaults in code: the node refuses to start without them):

| Parameter | Default | Meaning |
|---|---|---|
| `detections_topic`, `depth_topic`, `camera_info_topic`, `pose_topic`, `hazards_topic` | see above | topics |
| `max_range_m` | 5.0 | ignore detections farther from the camera |
| `merge_radius_m` | 0.75 | sightings closer than this are one hazard |
| `confirm_count` | 12 | sightings before a hazard goes on the list |
| `box_centre_fraction` | 0.5 | part of the box used for the depth |
| `depth_tolerance_s` | 0.02 | largest time gap between a detection and its depth image |
| `pose_tolerance_s` | 0.05 | largest time gap between an image and the robot position |
| `pose_history_s` | 3.0 | how long robot positions are kept |

Launch arguments: `config`; `depth_topic`, `camera_info_topic` and `pose_topic` override the file.
`hrq_bringup` sets those three from the robot profile.
