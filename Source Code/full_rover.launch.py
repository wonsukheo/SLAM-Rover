import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('rover_bringup')
    nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    slam_params = os.path.join(pkg_share, 'config', 'mapper_params.yaml')

    # 1. Joy Node
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen'
    )

    # 2. RPLidar Node
    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('rplidar_ros'), 'launch', 'rplidar.launch.py')
        ])
    )

    # 3. Rover Master Node
    rover_master = Node(
        package='rover_bringup',
        executable='rover_master_node.py',
        name='rover_master_node',
        output='screen'
    )
    # 3.2 Web GUI Node
    rover_gui = Node(
            package='rover_bringup',
            executable='rover_gui_node.py',
            name='rover_gui_node',
            output='screen'
        )
    
    # 4. Static TFs (Lidar and Ultrasonic Sensors)
    static_tf_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0.03', '0.0', '0.18', '0', '0', '0', 'base_link', 'laser'],
        output='screen'
    )

    static_tf_ultrasonic_left = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        # X=0.3m (front), Y=0.15m (left), Z=0.15m (height), Yaw=0.26 rad (angled left)
        arguments=['0.3', '0.15', '0.15', '0.26', '0.0', '0.0', 'base_link', 'ultrasonic_left_link'],
        output='screen'
    )

    static_tf_ultrasonic_right = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        # X=0.3m (front), Y=-0.15m (right), Z=0.15m (height), Yaw=-0.26 rad (angled right)
        arguments=['0.3', '-0.15', '0.15', '-0.26', '0.0', '0.0', 'base_link', 'ultrasonic_right_link'],
        output='screen'
    )

    # 5. Rosbridge WebSocket Server (Lightweight network bridge - loads at 5 seconds)
    rosbridge_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource([
                    os.path.join(get_package_share_directory('rosbridge_server'), 'launch', 'rosbridge_websocket_launch.xml')
                ]),
                launch_arguments={'port': '9090'}.items()
            )
        ]
    )   

    # 6. SLAM Toolbox (Heavy CPU spike - delayed to 15 seconds)
    slam_toolbox_launch = TimerAction(
        period=15.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_sync_launch.py')
                ]),
                launch_arguments={'slam_params_file': slam_params}.items()
            )
        ]
    )
    # 7. Nav2 Navigation Stack (Massive CPU spike - delayed to 25 seconds)
    nav2_launch = TimerAction(
        period=25.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
                ]),
                launch_arguments={
                    'use_sim_time': 'false',
                    'params_file': nav2_params
                }.items()
            )
        ]
    )

    return LaunchDescription([
        joy_node,
        rplidar_launch,
        rover_master,
        rover_gui,
        static_tf_laser,
        static_tf_ultrasonic_left,
        static_tf_ultrasonic_right,
        slam_toolbox_launch,
        rosbridge_launch,
        nav2_launch
    ])