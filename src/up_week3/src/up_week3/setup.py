from glob import glob
import os

from setuptools import setup

package_name = 'up_week3'

setup(
    name=package_name,
    version='0.3.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'models'),
         glob('models/*.urdf')),
        (os.path.join('share', package_name, 'models', 'auv'),
         glob('models/auv/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='idil',
    maintainer_email='idilo.sincero@gmail.com',
    description='Under Pressure AUV week-3 autonomy stack',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'state_estimator = up_week3.state_estimator:main',
            'odom_source = up_week3.odom_source:main',
            'maze_explorer = up_week3.maze_explorer:main',
            'mission_evaluator = up_week3.mission_evaluator:main',
        ],
    },
)
