"""A free camera in a headless Gazebo that a script moves from pose to pose (BR-12).

Uses Gazebo's own transport (no ROS). The simulator runs in its own transport partition, so it
never mixes with another one on the machine, and only this process is stopped at the end.

Requests (spawn, move) go through a helper process: Gazebo's Python request call blocks the
interpreter, so in a process that also receives images the two can wait for each other forever.
"""

import multiprocessing
import os
import signal
import subprocess
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node
from hrq_tools.labelling import Camera
import numpy as np

NAME = 'hrq_capture_camera'
REQUESTS = {'create': EntityFactory, 'set_pose': Pose}      # world service -> message type
SDF = """<sdf version="1.9"><model name="{name}"><static>true</static><link name="link">
<sensor name="rgbd" type="rgbd_camera"><camera><horizontal_fov>{fov}</horizontal_fov>
<image><width>{width}</width><height>{height}</height></image>
<clip><near>{near}</near><far>{far}</far></clip></camera>
<always_on>1</always_on><update_rate>{rate}</update_rate><topic>{name}</topic>
</sensor></link></model></sdf>"""


class SimError(RuntimeError):
    """Gazebo didn't start, or stopped answering."""


def _serve_requests(pipe) -> None:
    """Forward (service, request) pairs to Gazebo and answer True or False (helper process)."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)      # the parent decides when to stop
    node = Node()
    while True:
        try:
            service, kind, data, timeout_ms = pipe.recv()
        except EOFError:
            return
        request = REQUESTS[kind]()
        request.ParseFromString(data)
        done, reply = node.request(service, request, type(request), Boolean, timeout_ms)
        pipe.send(bool(done and reply.data))


class SimCamera:
    """Runs one world headless and returns matching colour and depth images per pose."""

    def __init__(self, world_path: str, world: str, resource_dir: str, camera: Camera,
                 near_far_m: Tuple[float, float], rate_hz: float, settle_frames: int,
                 timeout_s: float, log_path: str) -> None:
        self.world, self.camera = world, camera
        self.settle_frames, self.timeout_s = settle_frames, timeout_s
        self._frames: Dict[str, List[Tuple[float, Image]]] = {'image': [], 'depth_image': []}
        self._lock = threading.Condition()
        self._process: Optional[subprocess.Popen] = None
        # Both this process and Gazebo read these at start.
        os.environ['GZ_PARTITION'] = f'hrq_capture_{os.getpid()}'
        os.environ['GZ_IP'] = '127.0.0.1'
        paths = [resource_dir, os.environ.get('GZ_SIM_RESOURCE_PATH', '')]
        os.environ['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(p for p in paths if p)
        context = multiprocessing.get_context('spawn')
        self._pipe, far_end = context.Pipe()
        self._helper = context.Process(target=_serve_requests, args=(far_end,), daemon=True)
        self._helper.start()
        far_end.close()
        with open(log_path, 'w', encoding='utf-8') as log:
            self._process = subprocess.Popen(
                ['gz', 'sim', '-s', '-r', '--headless-rendering', world_path],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            self._connect(SDF.format(
                name=NAME, fov=camera.horizontal_fov, width=camera.width, height=camera.height,
                near=near_far_m[0], far=near_far_m[1], rate=rate_hz))
        except BaseException:
            self.close()
            raise

    def __enter__(self) -> 'SimCamera':
        return self

    def __exit__(self, *_) -> None:
        self.close()

    def _request(self, service: str, request) -> bool:
        """Send one request through the helper process; return whether Gazebo accepted it."""
        self._pipe.send((f'/world/{self.world}/{service}', service, request.SerializeToString(),
                         5000))
        if not self._pipe.poll(10.0):
            raise SimError(f'no answer from Gazebo to {service}')
        return self._pipe.recv()

    def _connect(self, sdf: str) -> None:
        """Wait for the world, then add the camera and wait for its first pictures."""
        self._node = Node()
        service, end = f'/world/{self.world}/create', time.monotonic() + self.timeout_s
        while service not in self._node.service_list():
            if self._process.poll() is not None or time.monotonic() > end:
                raise SimError(f'Gazebo did not start the world {self.world}')
            time.sleep(0.5)
        for topic in self._frames:
            self._node.subscribe(Image, f'/{NAME}/{topic}',
                                 lambda msg, topic=topic: self._receive(topic, msg))
        request = EntityFactory()
        request.sdf = sdf
        if not self._request('create', request):
            raise SimError('Gazebo refused the camera model')
        self._next_pair(0)

    def _receive(self, topic: str, msg: Image) -> None:
        """Keep the last pictures of a topic (called from the Gazebo thread)."""
        with self._lock:
            frames = self._frames[topic]
            frames.append((msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, msg))
            del frames[:-20]
            self._lock.notify_all()

    def _next_pair(self, skip: int) -> Tuple[Image, Image]:
        """Return the colour and depth image of one moment, after skipping some frames."""
        with self._lock:
            for frames in self._frames.values():
                frames.clear()
            end = time.monotonic() + self.timeout_s
            while True:
                depth = dict(self._frames['depth_image'])
                for stamp, image in self._frames['image'][skip:]:
                    if stamp in depth:
                        return image, depth[stamp]
                if not self._lock.wait(end - time.monotonic()) or time.monotonic() > end:
                    raise SimError('no camera images from Gazebo')

    def capture(self, position: Sequence[float],
                quaternion: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
        """Move the camera and return (RGB image, depth image in m) from the new pose."""
        pose = Pose()
        pose.name = NAME
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in position)
        (pose.orientation.w, pose.orientation.x, pose.orientation.y,
         pose.orientation.z) = (float(v) for v in quaternion)
        if not self._request('set_pose', pose):
            raise SimError('Gazebo refused the camera pose')
        # Frames rendered before the move may still arrive: skip some.
        image, depth = self._next_pair(self.settle_frames)
        shape = (self.camera.height, self.camera.width)
        return (np.frombuffer(image.data, np.uint8).reshape(*shape, 3),
                np.frombuffer(depth.data, np.float32).reshape(shape))

    def close(self) -> None:
        """Stop this Gazebo and its helper, and nothing else."""
        if self._process is None:
            return
        self._pipe.close()
        self._helper.join(5)
        if self._helper.is_alive():
            self._helper.kill()
        for sig, wait_s in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
            try:
                os.killpg(self._process.pid, sig)
            except ProcessLookupError:
                break
            try:
                self._process.wait(wait_s)
            except subprocess.TimeoutExpired:
                continue
            time.sleep(0.5)
        self._process = None
