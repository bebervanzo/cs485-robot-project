import os
from pathlib import Path

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_pal.include_utils import include_scoped_launch_py_description


# TIAGO / PMB2 configuration used by the supplied simulation.
BASE_TYPE = 'pmb2'
ARM_TYPE = 'tiago-arm'
END_EFFECTOR = 'pal-hey5'
FT_SENSOR = 'schunk-ft'
WRIST_MODEL = 'wrist-2017'
CAMERA_MODEL = 'orbbec-astra'
LASER_MODEL = 'sick-571'

USE_SIM_TIME = 'True'
IS_PUBLIC_SIM = 'True'
GAZEBO_VERSION = 'classic'

# Single source of truth for the spawn positions. The patrol launch wrapper
# reads this dictionary and passes the same positions to each patrol process.
ROBOT_SPAWNS = {
    'tiago1': (-3.0, 0.0, 0.0),
    'tiago2': (0.0, -0.7, 0.0),
}


def include(package, filename, arguments):
    """Include a package launch file with an explicit argument dictionary."""
    launch_file = (
        Path(get_package_share_directory(package)) / 'launch' / filename
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch_file)),
        launch_arguments=arguments.items(),
    )


def make_namespaced_nav_params(workspace_dir):
    """Copy PAL's Nav2 params and make robot-specific topic names relative.

    PAL's public-sim YAML uses absolute /scan_raw and
    /mobile_base_controller/odom names. Absolute names bypass ROS namespaces,
    so two robots would both listen to the same global topics. Relative topic
    names resolve inside /tiago1 and /tiago2 respectively.
    """
    source = (
        Path(get_package_share_directory('pmb2_2dnav'))
        / 'config'
        / 'nav_public_sim.yaml'
    )
    if not source.is_file():
        raise FileNotFoundError(f'Nav2 parameter file not found: {source}')

    text = source.read_text()
    scan_count = text.count('/scan_raw')
    odom_count = text.count('/mobile_base_controller/odom')
    if scan_count == 0 or odom_count == 0:
        raise RuntimeError(
            'The installed nav_public_sim.yaml does not contain the expected '
            'PAL topic names. Refusing to generate a possibly incorrect '
            'multi-robot parameter file.'
        )

    text = text.replace('/scan_raw', 'scan_raw')
    text = text.replace(
        '/mobile_base_controller/odom',
        'mobile_base_controller/odom',
    )

    destination = Path(workspace_dir) / 'multi_tiago_nav.yaml'
    destination.write_text(text)
    print(
        '[multi_tiago] Created namespaced Nav2 parameters: '
        f'{destination} (scan refs: {scan_count}, odom refs: {odom_count})'
    )
    return str(destination)


def robot_state_publisher(name):
    """Use PAL's supplied robot_state_publisher.launch.py for one TIAGO."""
    return GroupAction(
        actions=[
            # Publish each robot's TF tree on its own namespaced TF topics.
            SetRemap(src='/tf', dst='tf'),
            SetRemap(src='/tf_static', dst='tf_static'),
            include_scoped_launch_py_description(
                pkg_name='tiago_description',
                paths=['launch', 'robot_state_publisher.launch.py'],
                namespace=name,
                launch_arguments={
                    'base_type': BASE_TYPE,
                    'arm_type': ARM_TYPE,
                    'end_effector': END_EFFECTOR,
                    'ft_sensor': FT_SENSOR,
                    'wrist_model': WRIST_MODEL,
                    'camera_model': CAMERA_MODEL,
                    'laser_model': LASER_MODEL,
                    'has_screen': 'False',
                    'use_sim_time': USE_SIM_TIME,
                    'is_public_sim': IS_PUBLIC_SIM,
                    'namespace': name,
                    'gazebo_version': GAZEBO_VERSION,
                    'calibration_tool': 'False',
                },
            ),
        ]
    )


def spawn_robot(name, x, y, yaw=0.0):
    """Spawn the URDF published at /<robot>/robot_description into Gazebo."""
    return Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name=f'spawn_{name}',
        output='screen',
        arguments=[
            '-topic', f'/{name}/robot_description',
            '-entity', name,
            '-robot_namespace', name,
            '-x', x,
            '-y', y,
            '-z', '0.0',
            '-Y', yaw,
        ],
    )


def robot_bringup_components(name):
    """Start the PAL controller, play-motion and twist-mux launch components."""
    controllers = include_scoped_launch_py_description(
        pkg_name='tiago_controller_configuration',
        paths=['launch', 'default_controllers.launch.py'],
        namespace=name,
        launch_arguments={
            'base_type': BASE_TYPE,
            'arm_type': ARM_TYPE,
            'end_effector': END_EFFECTOR,
            'ft_sensor': FT_SENSOR,
            'is_public_sim': IS_PUBLIC_SIM,
            'use_sim_time': USE_SIM_TIME,
            'controller_manager_name': f'/{name}/controller_manager',
        },
    )

    play_motion = include_scoped_launch_py_description(
        pkg_name='tiago_bringup',
        paths=['launch', 'tiago_play_motion2.launch.py'],
        namespace=name,
        launch_arguments={
            'arm_type': ARM_TYPE,
            'end_effector': END_EFFECTOR,
            'ft_sensor': FT_SENSOR,
            'use_sim_time': USE_SIM_TIME,
        },
    )

    twist_mux = include_scoped_launch_py_description(
        pkg_name='tiago_bringup',
        paths=['launch', 'twist_mux.launch.py'],
        namespace=name,
        launch_arguments={
            'base_type': BASE_TYPE,
            'use_sim_time': USE_SIM_TIME,
        },
    )

    tuck_arm = Node(
        package='tiago_gazebo',
        executable='tuck_arm.py',
        namespace=name,
        output='screen',
        remappings=[
            ('/play_motion2/is_motion_ready', 'play_motion2/is_motion_ready'),
        ],
    )

    return [controllers, play_motion, twist_mux, tuck_arm]


def robot_navigation(name, nav_params):
    """Start a separate Nav2 and SLAM Toolbox instance for one TIAGO."""
    return GroupAction(
        actions=[
            SetRemap(src='/tf', dst='tf'),
            SetRemap(src='/tf_static', dst='tf_static'),
            include_scoped_launch_py_description(
                pkg_name='nav2_bringup',
                paths=['launch', 'navigation_launch.py'],
                namespace=name,
                launch_arguments={
                    'namespace': name,
                    'params_file': nav_params,
                    'use_sim_time': USE_SIM_TIME,
                    'autostart': 'True',
                    'use_composition': 'False',
                },
            ),
            include_scoped_launch_py_description(
                pkg_name='nav2_bringup',
                paths=['launch', 'slam_launch.py'],
                namespace=name,
                launch_arguments={
                    'namespace': name,
                    'params_file': nav_params,
                    'use_sim_time': USE_SIM_TIME,
                    'autostart': 'True',
                },
            ),
        ]
    )


def robot_rviz(name):
    rviz_config = (
        Path(get_package_share_directory('nav2_bringup'))
        / 'rviz'
        / 'nav2_default_view.rviz'
    )
    return Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        namespace=name,
        arguments=['-d', str(rviz_config)],
        parameters=[{'use_sim_time': True}],
        remappings=[
            ('/map', 'map'),
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
            ('/robot_description', 'robot_description'),
            ('/goal_pose', 'goal_pose'),
            ('/clicked_point', 'clicked_point'),
            ('/initialpose', 'initialpose'),
        ],
        output='screen',
    )


def generate_launch_description():
    workspace_dir = Path(__file__).resolve().parent
    world_path = workspace_dir / 'sparse_indoor_rooms.world'
    if not world_path.is_file():
        raise FileNotFoundError(f'Gazebo world file not found: {world_path}')

    nav_params = make_namespaced_nav_params(workspace_dir)

    model_packages = [
        'tiago_description',
        'pmb2_description',
        'pal_hey5_description',
        'pal_gripper_description',
        'pal_robotiq_description',
        'omni_base_description',
        'pal_urdf_utils',
    ]
    gazebo_model_paths = [
        str(Path(get_package_prefix(pkg)) / 'share')
        for pkg in model_packages
    ]
    gazebo_model_paths.append(
        str(Path(get_package_share_directory('pal_gazebo_worlds')) / 'models')
    )
    if os.environ.get('GAZEBO_MODEL_PATH'):
        gazebo_model_paths.append(os.environ['GAZEBO_MODEL_PATH'])

    # Expose the spawn pose as launch arguments. The patrol wrapper passes
    # these same arguments to its patrol processes so world/map conversion
    # always uses the exact pose used by Gazebo's spawn_entity.py.
    spawn_arguments = []
    for name, (default_x, default_y, default_yaw) in ROBOT_SPAWNS.items():
        spawn_arguments.extend([
            DeclareLaunchArgument(
                f'{name}_x', default_value=str(default_x),
                description=f'{name} Gazebo world X spawn coordinate',
            ),
            DeclareLaunchArgument(
                f'{name}_y', default_value=str(default_y),
                description=f'{name} Gazebo world Y spawn coordinate',
            ),
            DeclareLaunchArgument(
                f'{name}_yaw', default_value=str(default_yaw),
                description=f'{name} Gazebo world yaw spawn angle in radians',
            ),
        ])

    actions = [
        *spawn_arguments,
        SetEnvironmentVariable('LC_NUMERIC', 'C'),
        SetEnvironmentVariable(
            'GAZEBO_MODEL_PATH',
            os.pathsep.join(gazebo_model_paths),
        ),
        include('pal_gazebo_worlds', 'pal_gazebo.launch.py', {
            'world_name': str(world_path),
            'gazebo_version': GAZEBO_VERSION,
            'gzclient': 'True',
        }),
    ]

    for name in ROBOT_SPAWNS:
        x = LaunchConfiguration(f'{name}_x')
        y = LaunchConfiguration(f'{name}_y')
        yaw = LaunchConfiguration(f'{name}_yaw')
        actions.append(robot_state_publisher(name))
        actions.append(spawn_robot(name, x, y, yaw))
        actions.extend(robot_bringup_components(name))
        actions.append(robot_navigation(name, nav_params))
        actions.append(robot_rviz(name))

    return LaunchDescription(actions)
