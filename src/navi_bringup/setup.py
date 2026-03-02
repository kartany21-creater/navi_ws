from setuptools import setup
import os
from glob import glob

package_name = 'navi_bringup'

def recursive_glob(rootdir, patterns):
    matches = []
    for pattern in patterns:
        matches.extend(glob(os.path.join(rootdir, '**', pattern), recursive=True))
    return matches

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),

        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),

        # maps はサブフォルダも含めて全部入れる（pgm/yaml など）
        (os.path.join('share', package_name, 'maps'),
            recursive_glob('maps', ['*.yaml', '*.pgm'])),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Navigation bringup',
    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'cmd_vel_fsm_node = navi_bringup.cmd_vel_fsm_node:main',
            'purepursuit = navi_bringup.purepursuit:main',
            'turn_controller_node = navi_bringup.turn_controller_node:main',
            'turn_controller_node2 = navi_bringup.turn_controller_node2:main',
            'cmd_vel_and_state_csv_logger = navi_bringup.cmd_vel_and_state_csv_logger:main',
        ],
    },
)

