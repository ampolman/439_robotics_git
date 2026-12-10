import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'aruco_ball_picker'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        # config/ holds params.yaml and your calibration pickles (cam_matrix.p, dist_matrix.p)
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Maintainer',
    maintainer_email='user@example.com',
    description='ArUco marker frame + blue ball detection',
    license='MIT',
    #tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_node = aruco_ball_picker.aruco_node:main',
            'ball_node = aruco_ball_picker.ball_node:main',
            'color_ball_picker = aruco_ball_picker.color_ball_picker:main',
            'ball_thrower = aruco_ball_picker.ball_thrower:main'
        ],
    },
)
