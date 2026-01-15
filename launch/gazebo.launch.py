import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import FindExecutable

def generate_launch_description():

    pkg_share = FindPackageShare('test_robot').find('test_robot')
    urdf_file = os.path.join(pkg_share,'urdf', 'robot.xacro')
    world_file = os.path.join(pkg_share,'worlds','rubicon.sdf')

    gz_model_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value= os.path.join(pkg_share,'worlds','rubicon.sdf')
    )

    robot_description = Command([
        FindExecutable(name='xacro'),
        ' ',
        urdf_file
    ])
    
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),'launch','gz_sim.launch.py'
            ])
        ]),
        
        launch_arguments = {'gz_args': f'-r {world_file}'}.items()
    )

    #robot state publisher
    robot_state_publisher = Node (
        package = 'robot_state_publisher',
        executable= 'robot_state_publisher',
        name = 'robot_state_publisher',
        output='screen',
        parameters=[{'robot_description' : robot_description}]
    )

    #spwan the robot
    spawn_robot=TimerAction(
        period= 5.0, # wait for 5 seconds
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-name', 'mobile_robot',
                    '-x', '2.5',
                    '-y', '0.0',
                    '-z', '3.0',
                    '-R','0.0',
                    '-P','0.0',
                    '-Y','0.785',
                    '-topic', 'robot_description'
                ],
        parameters=[{'use_sim_time': True}],
                output='screen'
            )
        ]
    )

    # topics bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry',
            '/imu/data@sensor_msgs/msg/Imu@gz.msgs.IMU',
            '/gps/fix@sensor_msgs/msg/NavSatFix@gz.msgs.NavSat',
            '/joint_states@sensor_msgs/msg/JointState@gz.msgs.Model',
            '/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V'
        ],
        output = 'screen'
    )

    #gps to xy converter
    gps_converter = Node(
        package='test_robot',
        executable='gps_to_xy_converter',
        name='gps_to_xy_converter',
        output='screen'
    )

    # robot navigator
    navigator= Node(
        package= 'test_robot',
        executable='robot_navigator',
        name= 'robot_navigator',
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        spawn_robot,
        bridge,
        gps_converter,
        navigator
    ])
