from glob import glob
from setuptools import find_packages, setup

package_name = 'livox_flir_sync'
setup(
    name=package_name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/scripts', glob('scripts/*.sh')),
        ('share/' + package_name + '/firmware/mid360_flir_clock',
         glob('firmware/mid360_flir_clock/*.ino')),
    ],
    install_requires=['setuptools', 'pyserial>=3.3'], zip_safe=True,
    maintainer='Tien-Dat Nguyen', maintainer_email='maintainer@example.com',
    description='ESP32 PPS/GPRMC and FLIR trigger companion for Livox MID-360',
    license='MIT', tests_require=['pytest'],
    entry_points={'console_scripts': ['sync_node = livox_flir_sync.sync_node:main']},
)
