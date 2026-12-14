"""Real robot: BLE scanner and fusion. Your IMU and wheel drivers run separately.

  ros2 launch ble_imu_localization robot.launch.py beacons_file:=/path/ble_beacons.json \
      calibration_file:=/path/calibration.json imu_topic:=/imu/data wheel_topic:=/wheel/twist

The fusion node needs sensor_msgs/Imu and geometry_msgs/TwistStamped (wheel speed in
linear.x, yaw rate in angular.z). Keep the robot still for 2 s after start.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    share = FindPackageShare('ble_imu_localization').perform(context)
    fusion = {'record_dir': arg('record_dir')}
    for name in ['config_file', 'calibration_file']:
        if arg(name):
            fusion[name] = arg(name)
    return [
        Node(package='ble_imu_localization', executable='ble_scanner', namespace='localization',
             parameters=[{'beacons_file': arg('beacons_file')}], output='screen'),
        Node(package='ble_imu_localization', executable='fusion_node', name='ble_imu_fusion', namespace='localization',
             parameters=[share+'/config/fusion.yaml', fusion], output='screen',
             remappings=[('imu', arg('imu_topic')), ('wheel_twist', arg('wheel_topic'))]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('beacons_file', description='Beacon address or name to ID map (JSON)'),
        DeclareLaunchArgument('calibration_file', default_value='', description='Output of scripts/calibrate_ble.py'),
        DeclareLaunchArgument('config_file', default_value='', description='Beacon map coordinates and filter settings'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('wheel_topic', default_value='/wheel/twist'),
        DeclareLaunchArgument('record_dir', default_value='', description='Folder to save events and estimates'),
        OpaqueFunction(function=nodes),
    ])
