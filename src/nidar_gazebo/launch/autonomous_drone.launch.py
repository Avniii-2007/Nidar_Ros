import glob
import os
import shutil
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    pkg_share = get_package_share_directory('nidar_gazebo')
    models_dir = os.path.join(pkg_share, 'models')
    world_path = os.path.join(pkg_share, 'worlds', 'nidar_arena.sdf')
    bridge_config = os.path.join(pkg_share, 'config', 'ros_gz_bridge.yaml')
    slam_config = os.path.join(pkg_share, 'config', 'slam_toolbox_params.yaml')
    rviz_config = os.path.join(pkg_share, 'config', 'nidar_gcs.rviz')

    px4_build_dir = os.environ.get('PX4_BUILD_DIR', '/home/shubham/PX4-Autopilot/build/px4_sitl_default')
    px4_bin = os.path.join(px4_build_dir, 'bin', 'px4')
    px4_rootfs = os.path.join(px4_build_dir, 'rootfs')
    os.makedirs(px4_rootfs, exist_ok=True)
    for fname in ('parameters.bson', 'parameters_backup.bson'):
        fpath = os.path.join(px4_rootfs, fname)
        if os.path.exists(fpath):
            os.remove(fpath)

    micro_xrce_bin = shutil.which('MicroXRCEAgent') or '/home/shubham/.local/bin/MicroXRCEAgent'
    local_lib_dir = os.path.expanduser('~/.local/lib')
    env_ld_path = SetEnvironmentVariable(
        name='LD_LIBRARY_PATH',
        value=[local_lib_dir, ':', os.environ.get('LD_LIBRARY_PATH', '')],
    )

    current_display = os.environ.get('DISPLAY', '')
    if not current_display and os.path.exists('/tmp/.X11-unix/X0'):
        current_display = ':0'

    current_xauth = os.environ.get('XAUTHORITY', '')
    if not current_xauth:
        matches = glob.glob('/run/user/1000/.mutter-Xwaylandauth.*')
        current_xauth = matches[0] if matches else '/home/shubham/.Xauthority'

    default_headless = 'true'

    env_display = SetEnvironmentVariable(name='DISPLAY', value=current_display)
    env_xauth = SetEnvironmentVariable(name='XAUTHORITY', value=current_xauth)
    env_egl = SetEnvironmentVariable(
        name='__EGL_VENDOR_LIBRARY_FILENAMES',
        value='/usr/share/glvnd/egl_vendor.d/10_nvidia.json',
    )
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[models_dir, ':', os.environ.get('GZ_SIM_RESOURCE_PATH', '')],
    )

    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value=default_headless,
        description='Set to true for headless server mode, or false for 3D GUI',
    )
    auto_start_arg = DeclareLaunchArgument(
        'auto_start',
        default_value='true',
        description='Set to true for drone to auto-takeoff and begin mission on startup',
    )
    target_altitude_arg = DeclareLaunchArgument(
        'target_altitude',
        default_value='1.22',
        description='Target cruising altitude in meters (default: 1.22m / 4.0 ft)',
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='false',
        description='Set to true to launch RViz2 3D visualization',
    )

    # 1. Gazebo Sim with 3D Arena & PX5 Drone (PX4 motor actuators)
    gz_sim_gui = ExecuteProcess(
        condition=UnlessCondition(LaunchConfiguration('headless')),
        cmd=['gz', 'sim', '-r', world_path],
        output='screen',
    )

    gz_sim_headless = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('headless')),
        cmd=['gz', 'sim', '-r', '-s', world_path],
        output='screen',
    )

    # 2. Micro-XRCE-DDS Agent (Bridges PX4 uORB <-> ROS 2 px4_msgs over UDP 8888)
    micro_xrce_agent = ExecuteProcess(
        cmd=[micro_xrce_bin, 'udp4', '-p', '8888'],
        output='screen',
    )

    # 3. PX4 SITL Flight Controller (GPS-denied indoor EKF2 + Downward ToF + 2D LiDAR ObstacleDistance)
    px4_sitl_env = {
        'PX4_GZ_STANDALONE': '1',
        'PX4_GZ_WORLD': 'nidar_airmouse_arena',
        'PX4_GZ_MODEL_NAME': 'px5_drone',
        'PX4_SYS_AUTOSTART': '4001',
        # GPS-denied indoor EKF2 configuration: fuse Downward ToF (height) + Gazebo Odometry (XY/vel/yaw)
        'PX4_PARAM_EKF2_GPS_CTRL': '0',
        'PX4_PARAM_EKF2_EV_CTRL': '13',
        'PX4_PARAM_EKF2_HGT_REF': '2',
        'PX4_PARAM_EKF2_RNG_CTRL': '2',
        'PX4_PARAM_EKF2_RNG_A_HMAX': '5.0',
        'PX4_PARAM_EKF2_MIN_RNG': '0.05',
        # Allow indoor arming & offboard without GPS or RC transmitter
        'PX4_PARAM_COM_ARM_WO_GPS': '1',
        'PX4_PARAM_COM_RCL_EXCEPT': '4',
        'PX4_PARAM_NAV_RCL_ACT': '0',
        'PX4_PARAM_NAV_DLL_ACT': '0',
        'PX4_PARAM_COM_OF_LOSS_T': '2.0',
        # Disable host wall-clock timesync so Gazebo sim clock matches use_sim_time without jump warnings
        'PX4_PARAM_UXRCE_DDS_SYNCT': '0',
        # Hover throttle & indoor velocity/safety limits (1.5 kg px5_drone + CP_DIST for 1m corridors)
        'PX4_PARAM_MPC_THR_HOVER': '0.60',
        'PX4_PARAM_MPC_XY_VEL_MAX': '0.85',
        'PX4_PARAM_MPC_Z_VEL_MAX_UP': '1.00',
        'PX4_PARAM_MPC_Z_VEL_MAX_DN': '0.60',
        'PX4_PARAM_CP_DIST': '0.26',
        # Match PX4 4001 mixer geometry/KM & rate damping to px5_drone (0.1315m arms, iyy=0.07, izz=0.0977)
        'PX4_PARAM_CA_ROTOR0_PX': '0.1315',
        'PX4_PARAM_CA_ROTOR0_PY': '0.1315',
        'PX4_PARAM_CA_ROTOR0_KM': '0.016',
        'PX4_PARAM_CA_ROTOR1_PX': '-0.1315',
        'PX4_PARAM_CA_ROTOR1_PY': '-0.1315',
        'PX4_PARAM_CA_ROTOR1_KM': '0.016',
        'PX4_PARAM_CA_ROTOR2_PX': '0.1315',
        'PX4_PARAM_CA_ROTOR2_PY': '-0.1315',
        'PX4_PARAM_CA_ROTOR2_KM': '-0.016',
        'PX4_PARAM_CA_ROTOR3_PX': '-0.1315',
        'PX4_PARAM_CA_ROTOR3_PY': '0.1315',
        'PX4_PARAM_CA_ROTOR3_KM': '-0.016',
        'PX4_PARAM_MC_ROLLRATE_D': '0.004',
        'PX4_PARAM_MC_PITCHRATE_D': '0.006',
        'PX4_PARAM_MC_YAW_P': '1.5',
        'PX4_PARAM_MC_YAWRATE_P': '0.28',
        'PX4_PARAM_MC_YAWRATE_I': '0.04',
        'PX4_PARAM_MC_YAWRATE_MAX': '65.0',
    }
    px4_sitl_proc = ExecuteProcess(
        cmd=[px4_bin, '-d'],
        cwd=px4_build_dir,
        additional_env=px4_sitl_env,
        output='screen',
    )

    # 4. ROS-Gazebo Transport Bridge (LiDAR 1, LiDAR 2 ToF, Camera, IMU, Odometry, Clock)
    ros_gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args', '-p', f'config_file:={bridge_config}'],
        output='screen',
    )

    # 5. Static TF Transforms
    # Base link -> LiDAR 1 (Horizontal 360 LaserScan)
    tf_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--x', '0', '--y', '0', '--z', '0.08', '--yaw', '0', '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_frame'],
        output='screen',
    )

    # Base link -> LiDAR 2 (Downward ToF Altimeter)
    tf_tf02 = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--x', '0', '--y', '0', '--z', '-0.05', '--yaw', '0', '--pitch', '1.5708', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'tf02_link'],
        output='screen',
    )

    # Base link -> Forward RGB Camera (26 deg downward pitch)
    tf_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--x', '0.18', '--y', '0', '--z', '0.02', '--yaw', '0', '--pitch', '0.45', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'camera_link'],
        output='screen',
    )

    # 6. Real-time 2D SLAM Mapping Node (slam_toolbox with ROS 2 Jazzy Lifecycle Auto-Activation)
    slam_node = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        parameters=[
            slam_config,
            {'use_sim_time': True},
        ],
        output='screen',
    )

    configure_slam_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )

    activate_slam_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                LogInfo(msg='[NIDAR SLAM] slam_toolbox auto-activating for 2D mapping...'),
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(slam_node),
                    transition_id=Transition.TRANSITION_ACTIVATE,
                )),
            ],
        )
    )

    # 7. PX4 Offboard + Dual-LiDAR Drone Autonomy Controller Node
    autonomy_node = Node(
        package='nidar_gazebo',
        executable='drone_autonomy_controller.py',
        parameters=[{
            'auto_start': LaunchConfiguration('auto_start'),
            'target_altitude': LaunchConfiguration('target_altitude'),
            'max_horizontal_speed': 0.55,
            'wall_safety_dist': 0.48,
            'emergency_dist': 0.25,
            'stop_on_all_survivors': True,
            'use_sim_time': True,
        }],
        output='screen',
    )

    # 8. Survivor Detection & Localization Node
    survivor_node = Node(
        package='nidar_gazebo',
        executable='survivor_detector.py',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # 9. Ground Control Station (GCS) & Mission Planner Web Server Node (http://localhost:8080)
    gcs_node = Node(
        package='nidar_gazebo',
        executable='mission_planner_gcs.py',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # 10. RViz2 (Optional)
    rviz_node = Node(
        condition=IfCondition(LaunchConfiguration('rviz')),
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        env_display,
        env_xauth,
        env_egl,
        env_ld_path,
        gz_resource_path,
        headless_arg,
        auto_start_arg,
        target_altitude_arg,
        rviz_arg,
        gz_sim_gui,
        gz_sim_headless,
        micro_xrce_agent,
        px4_sitl_proc,
        ros_gz_bridge_node,
        tf_laser,
        tf_tf02,
        tf_camera,
        slam_node,
        configure_slam_event,
        activate_slam_event,
        autonomy_node,
        survivor_node,
        gcs_node,
        rviz_node,
    ])
