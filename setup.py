from glob import glob
import os

from setuptools import setup

package_name = 'demo_gnss'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='재호 정',
    maintainer_email='wogh8615@gmail.com',
    description='Odometry-based demo NavSatFix publisher for ROS 2 Humble.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'demo_gnss_from_odom = demo_gnss.demo_gnss_from_odom:main',
        ],
    },
)
