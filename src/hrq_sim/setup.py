"""Python package setup of hrq_sim."""

from glob import glob

from setuptools import find_packages, setup

package_name = 'hrq_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.*')),
        ('share/' + package_name + '/launch', glob('launch/*.*')),
        ('share/' + package_name + '/urdf', glob('urdf/*.*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='3loli4500',
    maintainer_email='noreply@example.com',
    description=(
        'Starts Gazebo, spawns the robot, adds the camera to the upstream robot model, '
        'and connects Gazebo to ROS 2. Robot-specific package.'
    ),
    license='TBD (see docs/decisions.md D-009)',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
