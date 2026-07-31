import glob

from setuptools import find_packages, setup

package_name = 'produce_picker_eval'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob.glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob.glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='kwinzunz@uwaterloo.ca',
    description=(
        'Ground-truth pose measurement (off-robot ArUco cube + EE grid array) for '
        'evaluating the Husky/Kinova state estimator.'
    ),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'make_targets = produce_picker_eval.make_targets:main',
            'calib_capture = produce_picker_eval.calib_capture:main',
            'calib_solve = produce_picker_eval.calib_solve:main',
            'focus_tune = produce_picker_eval.focus_tune:main',
            'calibrate_constellation = produce_picker_eval.calibrate_constellation:main',
            'constellation_capture = produce_picker_eval.constellation_capture:main',
            'pose_eval = produce_picker_eval.pose_eval:main',
            'bag_health_check = produce_picker_eval.bag_health_check:main',
            'aruco_detector = produce_picker_eval.aruco_detector:main',
            'ground_truth_pose_node = produce_picker_eval.ground_truth_pose_node:main',
        ],
    },
)
