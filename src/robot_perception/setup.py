# Amaç: robot_perception ament_python paketinin kurulum ve veri dosyası tanımları.
# Sahibi: perception-engineer
# Kontrat: docs/INTERFACES.md §1, §4; docs/DECISIONS.md D-009, D-013

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'robot_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='perception-engineer',
    maintainer_email='team@teknofest-forklift.local',
    description='Klasik deterministik ArUco + RGB-D palet algilama paketi.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pallet_detector_node = robot_perception.pallet_detector_node:main',
        ],
    },
)
