"""Gazebo (Ignition Fortress) world, bridges, simulated sensors, fusion and truth recording.

  ros2 launch ble_imu_localization gazebo.launch.py gui:=false duration:=120 \
      scenario:=beacon_outage record_dir:=/tmp/run1

The launch ends when the fusion node stops (after duration seconds of simulation time,
or never if duration is 0).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, Shutdown, OpaqueFunction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ROBOT = '/model/localization_robot'
BRIDGES = [
    '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
    '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
    ROBOT+'/wheel_odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
    ROBOT+'/ground_truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
    ROBOT+'/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
]


def nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    share = FindPackageShare('ble_imu_localization').perform(context)
    sim = {'use_sim_time': True}
    pose_error = [float(v) for v in arg('initial_pose_error').split(',')]
    from localization.events import load_config
    start = load_config(share+'/config/localization.json')['start']
    fusion = Node(package='ble_imu_localization', executable='fusion_node', name='ble_imu_fusion',
                  namespace='localization', output='screen',
                  parameters=[share+'/config/fusion.yaml', sim, {
                      'record_dir': arg('record_dir'), 'duration_s': float(arg('duration')),
                      'override_initial_pose': any(pose_error),
                      'initial_pose': [a+b for a, b in zip(start, pose_error)]}])
    gazebo = ['ign', 'gazebo', '-r', '-v', '2', share+'/worlds/localization_lab.sdf']
    if arg('gui') != 'true':
        gazebo.insert(2, '-s')
    return [
        ExecuteProcess(cmd=gazebo, output='log'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=BRIDGES, output='log',
             remappings=[('/imu', '/localization/gz_imu'),
                         (ROBOT+'/wheel_odometry', '/localization/gz_wheel_odometry'),
                         (ROBOT+'/ground_truth', '/localization/ground_truth'),
                         (ROBOT+'/cmd_vel', '/localization/cmd_vel')]),
        Node(package='ble_imu_localization', executable='gazebo_sensors', namespace='localization',
             parameters=[sim, {'scenario': arg('scenario'), 'seed': int(arg('seed'))}], output='screen'),
        Node(package='ble_imu_localization', executable='truth_recorder', namespace='localization',
             parameters=[sim, {'record_dir': arg('record_dir')}], output='log'),
        fusion,
        RegisterEventHandler(OnProcessExit(target_action=fusion, on_exit=[Shutdown(reason='fusion node finished')])),
        Node(package='rviz2', executable='rviz2', arguments=['-d', share+'/rviz/localization.rviz'],
             parameters=[sim], condition=IfCondition(arg('gui')), output='log'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo client and RViz'),
        DeclareLaunchArgument('duration', default_value='0', description='Simulation seconds to run; 0 runs until stopped'),
        DeclareLaunchArgument('scenario', default_value='nominal',
                              description='nominal, beacon_outage, miscalibration or wheel_slip'),
        DeclareLaunchArgument('seed', default_value='7', description='Seed for simulated encoder and radio noise'),
        DeclareLaunchArgument('initial_pose_error', default_value='0,0,0',
                              description='x,y,yaw added to the configured start to test wrong-start recovery'),
        DeclareLaunchArgument('record_dir', default_value='', description='Folder for the recording; empty records nothing'),
        OpaqueFunction(function=nodes),
    ])
