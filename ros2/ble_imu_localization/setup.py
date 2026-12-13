from glob import glob
from setuptools import setup

PACKAGE = 'ble_imu_localization'

setup(
    name=PACKAGE,
    version='1.0.0',
    # localization is a link to the repository's src/localization: one copy of the filter.
    packages=[PACKAGE, 'localization'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/'+PACKAGE]),
        ('share/'+PACKAGE, ['package.xml']),
        ('share/'+PACKAGE+'/launch', glob('launch/*.py')),
        ('share/'+PACKAGE+'/config', glob('config/*')),
        ('share/'+PACKAGE+'/worlds', glob('worlds/*.sdf')),
        ('share/'+PACKAGE+'/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='rivindu02',
    description='BLE + IMU + wheel localization nodes',
    license='MIT',
    entry_points={'console_scripts': [
        'fusion_node = ble_imu_localization.fusion_node:main',
        'gazebo_sensors = ble_imu_localization.gazebo_sensors_node:main',
        'truth_recorder = ble_imu_localization.truth_recorder_node:main',
        'ble_scanner = ble_imu_localization.ble_scanner_node:main',
    ]},
)
