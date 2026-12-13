"""HRQ hazard detector launch.

Robot-agnostic: values come from the config file; the robot profile passes the image topic
(SYS-MOD-03). If `gpu_lib_dir` exists (see scripts/setup_gpu.sh), its GPU build of ONNX Runtime
is used instead of the CPU-only system one (SYS-ENV-05); no rebuild needed.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

OVERRIDES = ('image_topic', 'model_path', 'device')


def _detector(context):
    """Start the detector, with the GPU libraries when they are installed."""
    gpu_dir = os.path.expanduser(LaunchConfiguration('gpu_lib_dir').perform(context))
    env = {}
    if gpu_dir and os.path.isdir(gpu_dir):
        paths = [gpu_dir, os.environ.get('LD_LIBRARY_PATH', '')]
        env['LD_LIBRARY_PATH'] = os.pathsep.join(p for p in paths if p)
        note = LogInfo(msg=f'detector: GPU build of ONNX Runtime from {gpu_dir}')
    else:
        note = LogInfo(msg='detector: CPU build of ONNX Runtime (for the GPU, run '
                           'hrq_perception setup_gpu.sh once)')
    return [note, Node(
        package='hrq_perception', executable='detector_node', name='detector',
        output='screen', additional_env=env,
        parameters=[LaunchConfiguration('config'),
                    {name: ParameterValue(LaunchConfiguration(name), value_type=str)
                     for name in OVERRIDES}])]


def generate_launch_description() -> LaunchDescription:
    """Start the detector with the given camera and model."""
    default_config = os.path.join(
        get_package_share_directory('hrq_perception'), 'config', 'detector.yaml')
    with open(default_config, encoding='utf-8') as handle:
        defaults = yaml.safe_load(handle)['/**']['ros__parameters']
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Detector parameter file'),
        *[DeclareLaunchArgument(name, default_value=defaults[name],
                                description=f'Overrides {name} from the config file')
          for name in OVERRIDES],
        DeclareLaunchArgument('gpu_lib_dir', default_value='~/hrq_data/onnxruntime-gpu/lib',
                              description='Folder with the GPU build of ONNX Runtime and cuDNN'),
        OpaqueFunction(function=_detector),
    ])
