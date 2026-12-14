#!/usr/bin/env python3
"""Check the whole running system, with any robot in any world (SYS-MOD-04, -05, -12).

Start the system first. The check then drives the robot along the world's own test route and
tests five things: it stands, it moves, its video reaches the detector, the first mines get on
the hazard list, and walking at them is blocked while walking away is not. Commands go through the
safety filter, like the controller's. The robot's topics come from its profile.
Usage (system started with headless:=true enable_joy:=false and the same robot and world):
  ros2 run hrq_tools system_check.py --robot-profile <config/robots/<robot>.yaml>
  [--world <name>] [--speed <m/s>] [--worlds-dir <hrq_worlds folder>] [--config <yaml>]

Exit code 0 = PASS; 1 = FAIL.
"""

import argparse
import math
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from hrq_interfaces.msg import HazardArray, SafetyStatus
from hrq_tools.driving import Approach, pose_from_quaternion, steer
from hrq_tools.object_layout import read_yaml
from hrq_tools.route import parse_route
from hrq_tools.route_files import load_scene, read_route
from hrq_tools.terrain import height_at, load_terrain, parse_offset, read_files
from hrq_tools.world_files import WorldFiles
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from vision_msgs.msg import Detection2DArray

COMMAND_PERIOD_S = 0.05    # 20 Hz, like the controller


class CheckError(RuntimeError):
    """The check can't go on, for example because the robot fell."""


class Robot(Node):
    """The robot as the check sees it: its position, the hazard list and the safety state."""

    def __init__(self, profile: dict, cfg: dict, speed: float) -> None:
        """Subscribe to the robot's topics.

        Args:
            profile: the robot profile.
            cfg: config/system_check.yaml.
            speed: forward speed for every drive, m/s.
        """
        super().__init__('system_check')
        self.cfg, self.speed = cfg, speed
        self.max_turn = float(profile['teleop']['max_angular_z'])
        self.pose = self.hazards = self.status = None
        self.time = 0.0          # simulation time of the last position, s
        self.frames = 0          # pictures the detector has answered
        self.command = self.create_publisher(Twist, '/hrq/cmd_vel_teleop', 10)
        self.create_subscription(Odometry, profile['topics']['pose'], self._on_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(SafetyStatus, '/hrq/safety/status', self._on_status, 10)
        self.create_subscription(Detection2DArray, '/hrq/detections', self._on_detections, 10)
        self.create_subscription(
            HazardArray, '/hrq/hazards', self._on_hazards,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_pose(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = pose_from_quaternion(p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        self.time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.pose.tilt > math.radians(self.cfg['max_tilt_deg']):
            raise CheckError(f'the robot fell at ({self.pose.x:.1f}, {self.pose.y:.1f})')

    def _on_status(self, msg: SafetyStatus) -> None:
        self.status = msg.state

    def _on_detections(self, _msg: Detection2DArray) -> None:
        self.frames += 1

    def _on_hazards(self, msg: HazardArray) -> None:
        self.hazards = [(h.position.x, h.position.y) for h in msg.hazards]

    def wait_until_ready(self) -> None:
        """Wait until every topic the check reads has arrived.

        Raises:
            CheckError: something is still missing after start_timeout_s.
        """
        end = time.monotonic() + self.cfg['start_timeout_s']
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            missing = [name for name, seen in (
                ('robot position', self.pose), ('safety status', self.status),
                ('hazard list', self.hazards), ('detector', self.frames or None)) if seen is None]
            if not missing:
                return
        raise CheckError(f'never arrived: {", ".join(missing)}')

    def drive(self, forward: float = 0.0, turn: float = 0.0) -> None:
        """Send one command and handle messages until the next one is due."""
        msg = Twist()
        msg.linear.x, msg.angular.z = float(forward), float(turn)
        self.command.publish(msg)
        end = time.monotonic() + COMMAND_PERIOD_S
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def drive_for(self, seconds: float, forward: float = 0.0, until=lambda: False) -> bool:
        """Drive straight for some simulation time; return True as soon as until() is true."""
        end = self.time + seconds
        while self.time < end:
            if until():
                return True
            self.drive(forward)
        return until()

    def towards(self, target, speed: float) -> None:
        """Send one command that steers towards a point; speed 0 only turns."""
        self.drive(*steer(self.pose, target, speed, self.max_turn, self.cfg['turn_gain'],
                          math.radians(self.cfg['max_heading_error_deg'])))

    def walk_to(self, target) -> None:
        """Walk to a point.

        Raises:
            CheckError: it takes longer than drive_timeout_s.
        """
        end = self.time + self.cfg['drive_timeout_s']
        while self.pose.distance_to(target) > self.cfg['waypoint_radius_m']:
            if self.time > end:
                raise CheckError(f'stuck at ({self.pose.x:.1f}, {self.pose.y:.1f}) on the way to '
                                 f'({target[0]:.1f}, {target[1]:.1f}), safety state '
                                 f'{self.status} ({SafetyStatus.BLOCKED} = blocked)')
            self.towards(target, self.speed)

    def face(self, target) -> None:
        """Turn on the spot until the robot faces a point."""
        end = self.time + self.cfg['drive_timeout_s']
        tolerance = math.radians(self.cfg['face_tolerance_deg'])
        while abs(self.pose.turn_to(target)) > tolerance and self.time < end:
            self.towards(target, 0.0)

    def has_listed(self, mine) -> bool:
        """Return whether the hazard list holds this mine."""
        return any(math.dist(mine, h) < self.cfg['match_radius_m'] for h in self.hazards)

    def walk_at(self, mine) -> Approach:
        """Walk straight at a mine, keep pushing when it is blocked, then walk away."""
        cfg = self.cfg
        self.face(mine)
        self.drive_for(cfg['look_s'])
        result = Approach(self.has_listed(mine), False, self.pose.distance_to(mine), 0.0)

        end = self.time + cfg['approach_timeout_s']
        while self.time < end and self.pose.distance_to(mine) > cfg['give_up_distance_m']:
            self.towards(mine, self.speed)
            result.closest_m = min(result.closest_m, self.pose.distance_to(mine))
            if self.status == SafetyStatus.BLOCKED and not result.blocked:
                result.blocked = True
                end = self.time + cfg['push_s']

        before = self.pose.distance_to(mine)
        self.drive_for(cfg['leave_s'], -self.speed)
        result.left_m = self.pose.distance_to(mine) - before
        return result


class Report:
    """Prints one line per check and remembers whether any failed."""

    def __init__(self) -> None:
        """Start with nothing failed."""
        self.failed = []

    def add(self, name: str, passed: bool, detail: str) -> None:
        """Record and print the result of one check."""
        print(f'{"PASS" if passed else "FAIL"} {name}: {detail}', flush=True)
        if not passed:
            self.failed.append(name)


def run(robot: Robot, profile: dict, files: WorldFiles, hazards: dict, report: Report) -> None:
    """Run every check in order.

    Args:
        robot: the connected robot.
        profile: the robot profile.
        files: the world's files.
        hazards: true position of every mine, by id.
        report: receives the results.

    Raises:
        CheckError: the check can't go on.
    """
    cfg = robot.cfg
    robot.wait_until_ready()
    robot.drive_for(cfg['settle_s'])

    terrain_dir = files.model_dir(files.terrain_model)
    terrain = load_terrain(terrain_dir)
    offset = parse_offset(read_files(terrain_dir)[terrain.world_file].decode('utf-8'))
    height = robot.pose.z - height_at(terrain, offset, robot.pose.x, robot.pose.y)
    wanted = float(profile['robot']['stand_height'])
    report.add('stands', abs(height - wanted) <= cfg['stand_height_tolerance_m'],
               f'{height:.2f} m above the ground (profile: {wanted:g} m), '
               f'leaning {math.degrees(robot.pose.tilt):.0f} deg')

    frames, start = robot.frames, robot.time
    robot.drive_for(cfg['rate_window_s'])
    rate = (robot.frames - frames) / (robot.time - start)
    report.add('video', rate >= cfg['min_detector_hz'],
               f'{rate:.1f} pictures/s through the detector (needs {cfg["min_detector_hz"]:g})')

    route, passes = parse_route(read_route(files.route))
    start_pose = robot.pose
    robot.face(route[1])
    robot.drive_for(cfg['start_tries'], robot.speed, until=lambda: start_pose.distance_to(
        (robot.pose.x, robot.pose.y)) > cfg['min_start_move_m'])
    moved = start_pose.distance_to((robot.pose.x, robot.pose.y))
    report.add('moves', moved > cfg['min_start_move_m'], f'{moved:.2f} m')
    if moved <= cfg['min_start_move_m']:
        raise CheckError('the robot does not move')

    mines = dict(sorted(passes.items())[:cfg['mines']])
    for index, point in enumerate(route[1:], 1):
        robot.walk_to(point)
        if index in mines:
            mine_id = mines.pop(index)
            result = robot.walk_at(hazards[mine_id])
            problems = result.problems(cfg['min_distance_m'], cfg['min_left_m'])
            report.add(f'mine {mine_id}', not problems, '; '.join(problems) or (
                f'listed, blocked, closest {result.closest_m:.2f} m, '
                f'then walked {result.left_m:.2f} m away'))
            # Back onto the route: a straight line from here could pass too close to the mine.
            robot.walk_to(point)
        if not mines:
            break


def config_path(name: str) -> str:
    """Return the installed config file hrq_tools/config/<name>."""
    return os.path.join(get_package_share_directory('hrq_tools'), 'config', name)


def main() -> int:
    """Run the check; return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--robot-profile', required=True, help='robot profile YAML')
    parser.add_argument('--world', default='', help='world name (default: build_objects.yaml)')
    parser.add_argument('--worlds-dir', default='', help='hrq_worlds folder (default: installed)')
    parser.add_argument('--speed', type=float, help='forward speed, m/s (default: the profile)')
    parser.add_argument('--config', default='', help='system_check.yaml')
    args = parser.parse_args()

    cfg = read_yaml(args.config or config_path('system_check.yaml'))
    profile = read_yaml(args.robot_profile)
    build_cfg = read_yaml(config_path('build_objects.yaml'))
    build_cfg['world'] = args.world or build_cfg['world']
    worlds_dir = args.worlds_dir or get_package_share_directory('hrq_worlds')
    files = WorldFiles(worlds_dir, build_cfg['world'])
    hazards = load_scene(worlds_dir, build_cfg).hazards

    rclpy.init()
    robot = Robot(profile, cfg, args.speed or float(profile['teleop']['max_linear_x']))
    report = Report()
    try:
        run(robot, profile, files, hazards, report)
    except CheckError as error:
        report.add('run', False, str(error))
    finally:
        if rclpy.ok():
            robot.command.publish(Twist())
        robot.destroy_node()
        rclpy.try_shutdown()
    name = f"{profile['robot']['name']} in {files.world} at {robot.speed:g} m/s"
    print(f'FAIL: {name}: {", ".join(report.failed)}' if report.failed else f'PASS: {name}')
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
