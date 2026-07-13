from setuptools import setup
from glob import glob
import os

package_name = 'localization_yuan'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@example.com',
    description='GPS and IMU status localization for yuan outdoor patrol',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gps_imu_localization_yuan = localization_yuan.gps_imu_localization_yuan:main',
        ],
    },
)
