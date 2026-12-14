"""Python package setup of hrq_tools."""

from glob import glob

from setuptools import find_packages, setup

package_name = 'hrq_tools'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.*')),
        ('lib/' + package_name, glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='3loli4500',
    maintainer_email='noreply@example.com',
    description=(
        'Data capture, automatic labelling, model training, route driving and KPI '
        'evaluation scripts.'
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
