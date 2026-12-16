import os
import tempfile
import sys
import importlib.util
import xml.etree.ElementTree as ET
import yaml
from pathlib import Path

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction, SetLaunchConfiguration, RegisterEventHandler, ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
# PAL helper is imported at runtime after the distro check.



# TIAGO / PMB2 configuration used by the supplied simulation.
BASE_TYPE = 'pmb2'
ARM_TYPE = 'no-arm'
END_EFFECTOR = 'no-end-effector'
FT_SENSOR = 'no-ft-sensor'
WRIST_MODEL = 'wrist-2017'
CAMERA_MODEL = 'orbbec-astra'
LASER_MODEL = 'sick-571'

USE_SIM_TIME = 'True'
IS_PUBLIC_SIM = 'True'
GAZEBO_VERSION = 'classic'
SHARE = None
GENERATED = None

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




def controller_config(name):
    folder = GENERATED
    configs = {}
    for controller, package, filename in [
        ('mobile_base_controller', 'pmb2_controller_configuration', 'mobile_base_controller_public_sim.yaml'),
        *[(c, 'tiago_controller_configuration', c + '.yaml') for c in
          ('joint_state_broadcaster', 'torso_controller', 'head_controller')],
    ]:
        raw = yaml.safe_load((Path(get_package_share_directory(package)) / 'config' / filename).read_text())
        configs[controller] = raw[controller]['ros__parameters']
    base = configs['mobile_base_controller']
    base.update(enable_odom_tf=True, tf_frame_prefix_enable=False, use_stamped_vel=False)
    base['linear']['x'].update(max_velocity=0.25, min_velocity=-0.12, max_acceleration=0.5)
    base['angular']['z'].update(max_velocity=0.6, max_acceleration=1.05)
    manager = {'update_rate': 100, 'use_sim_time': True}
    manager.update({c: {'type': v['type']} for c,v in configs.items()})
    data = {f'/{name}/controller_manager': {'ros__parameters': manager}}
    for c,v in configs.items():
        data[f'/{name}/{c}'] = {'ros__parameters': v}
    path = folder / (name + '_controllers.yaml')
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    return str(path)


def robot_state_publisher(name):
    source = Path(get_package_share_directory('tiago_description')) / 'launch/robot_state_publisher.launch.py'
    spec = importlib.util.spec_from_file_location('_pal_rsp_' + name, source)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    args = dict(base_type=BASE_TYPE, arm_type=ARM_TYPE, end_effector=END_EFFECTOR,
                ft_sensor=FT_SENSOR, wrist_model=WRIST_MODEL, camera_model=CAMERA_MODEL,
                laser_model=LASER_MODEL, has_screen='False', use_sim_time=USE_SIM_TIME,
                is_public_sim=IS_PUBLIC_SIM, namespace=name, gazebo_version=GAZEBO_VERSION,
                calibration_tool='False')
    def publish(context):
        root = ET.fromstring(LaunchConfiguration('robot_description').perform(context))
        # Use CPU ray casting for the simulated base lidar.
        for parent in root.iter():
            for sensor in list(parent.findall('sensor')):
                if sensor.get('type', '') in ('camera', 'depth', 'depth_camera', 'rgbd_camera', 'multicamera'):
                    parent.remove(sensor)
        for sensor in root.iter('sensor'):
            sensor_name = sensor.get('name', '').lower()

            if 'laser' not in sensor_name and 'lidar' not in sensor_name:
                continue

            old_type = sensor.get('type', '')
            print(f'[LIDAR FIX] {name}: {sensor_name}, original type={old_type}')

            if old_type in ('gpu_ray', 'gpu_lidar'):
                sensor.set('type', 'ray')

            for child in list(sensor):
                if child.tag in ('gpu_ray', 'lidar', 'gpu_lidar'):
                    child.tag = 'ray'

            ray = sensor.find('ray')
            if ray is not None:
                samples = ray.find('scan/horizontal/samples')
                if samples is not None: samples.text = '360'
            rate = sensor.find('update_rate')
            if rate is None: rate = ET.SubElement(sensor, 'update_rate')
            rate.text = '10'
            for plugin in sensor.findall('plugin'):
                if plugin.get('filename') == 'libgazebo_ros_gpu_laser.so':
                    plugin.set('filename', 'libgazebo_ros_ray_sensor.so')

            print(f'[LIDAR FIX] {name}: resulting type={sensor.get("type")}')

        for i, plugin in enumerate(root.iter('plugin')):
            if not plugin.get('filename'):
                continue
            plugin.set('name', name + '_' + plugin.get('name', 'plugin') + '_' + str(i))
            ros = plugin.find('ros')
            if ros is None: ros = ET.SubElement(plugin, 'ros')
            ns = ros.find('namespace')
            if ns is None: ns = ET.SubElement(ros, 'namespace')
            ns.text = '/' + name
            for remap in list(ros.findall('remapping')):
                if (remap.text or '').split(':=')[0].strip() in ('/tf','/tf_static'):
                    ros.remove(remap)
            for topic in ('tf','tf_static'):
                ET.SubElement(ros,'remapping').text = '/' + topic + ':=/' + name + '/' + topic
            # Absolute output destinations avoid Gazebo's shared node namespace.
            for remap in ros.findall('remapping'):
                rule = (remap.text or '').split(':=', 1)
                if len(rule) == 2 and rule[1].strip().split('/')[-1] == 'scan_raw':
                    remap.text = rule[0] + ':=/' + name + '/scan_raw'
            if 'laser' in plugin.get('name', '').lower():
                if not any((r.text or '').endswith('/' + name + '/scan_raw') for r in ros.findall('remapping')):
                    ET.SubElement(ros, 'remapping').text = '~/out:=/' + name + '/scan_raw'
            if plugin.get('filename') == 'libgazebo_world_odometry.so':
                for key, value in [('topic_name', '/' + name + '/ground_truth_odom'), ('update_rate', '10.0')]:
                    el = plugin.find(key)
                    if el is None: el = ET.SubElement(plugin, key)
                    el.text = value
            if plugin.get('filename') == 'libgazebo_ros2_control.so':
                for key,value in [('robot_param_node','/' + name + '/robot_state_publisher'), ('parameters',controller_config(name))]:
                    el = plugin.find(key)
                    if el is None: el = ET.SubElement(plugin,key)
                    el.text = value
        return [Node(package='robot_state_publisher', executable='robot_state_publisher',
                     namespace=name, name='robot_state_publisher', output='screen',
                     parameters=[{'use_sim_time': True, 'robot_description': ParameterValue(ET.tostring(root,encoding='unicode'),value_type=str)}],
                     remappings=[('/tf','tf'),('/tf_static','tf_static')])]
    return GroupAction(actions=[*[SetLaunchConfiguration(k,v) for k,v in args.items()],
                                OpaqueFunction(function=module.create_robot_description_param),
                                OpaqueFunction(function=publish)])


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
            '-x', x,
            '-y', y,
            '-z', '0.0',
            '-Y', yaw,
        ],
    )


def controller_spawner(name, controllers):
    return Node(package='controller_manager', executable='spawner', namespace=name,
                output='screen', arguments=[*controllers, '-c', f'/{name}/controller_manager',
                '--controller-manager-timeout','120','--param-file',controller_config(name)])


def guard(name):
    return ExecuteProcess(cmd=[sys.executable, '-m', 'tiago_patrol.velocity_guard',
        '--ros-args','-r',f'__ns:=/{name}','-r','/tf:=tf','-r','/tf_static:=tf_static',
        '-p','use_sim_time:=true'], output='screen', name='guard_'+name)


def robot_navigation(name, nav_params):
    return OpaqueFunction(function=lambda context: build_navigation(context, name, nav_params))

def build_navigation(context, name, nav_params):
    from launch_pal.include_utils import include_scoped_launch_py_description
    localization = LaunchConfiguration('localization').perform(context)
    data = yaml.safe_load(Path(nav_params).read_text())
    for layer, plugin in [('local_costmap', 'voxel_layer'), ('global_costmap', 'obstacle_layer')]:
        data[layer][layer]['ros__parameters'][plugin]['scan']['topic'] = '/' + name + '/scan_raw'
    for layer in ('global_costmap','local_costmap'):
        data[layer][layer]['ros__parameters']['static_layer']['map_topic'] = '/' + name + '/map'
    # Derive recovery trees from the installed Humble defaults, without backup.
    bt_dir = Path(get_package_share_directory('nav2_bt_navigator')) / 'behavior_trees'
    for key, filename in [('default_nav_to_pose_bt_xml', 'navigate_to_pose_w_replanning_and_recovery.xml'), ('default_nav_through_poses_bt_xml', 'navigate_through_poses_w_replanning_and_recovery.xml')]:
        source = bt_dir / filename
        if not source.exists() and key == 'default_nav_to_pose_bt_xml':
            source = bt_dir / 'navigate_w_replanning_and_recovery.xml'
        if source.exists():
            tree = ET.parse(source)
            for parent in tree.iter():
                for child in list(parent):
                    if child.tag == 'BackUp': parent.remove(child)
            dest = GENERATED / (name + '_' + filename)
            tree.write(dest, encoding='unicode')
            data['bt_navigator']['ros__parameters'][key] = str(dest)
    amcl = data.get('amcl', {}).get('ros__parameters', {})
    amcl.update(scan_topic='/' + name + '/scan_raw', set_initial_pose=True,
                initial_pose={axis: float(LaunchConfiguration(f'{name}_{axis}').perform(context)) for axis in ('x','y','yaw')})
    amcl['initial_pose']['z'] = 0.0
    path = GENERATED / (name + '_nav.yaml')
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    remaps = [('/tf','tf'),('/tf_static','tf_static'),('/map','map')]
    return [GroupAction(actions=[
        Node(package='nav2_map_server', executable='map_server', namespace=name,
             name='map_server', output='screen', remappings=remaps,
             parameters=[{'use_sim_time': True, 'yaml_filename': str(SHARE / 'maps' / 'indoor_map.yaml')}]),
        (Node(package='nav2_amcl', executable='amcl', namespace=name, name='amcl',
              output='screen', parameters=[amcl], remappings=remaps)
         if localization == 'amcl' else
         ExecuteProcess(cmd=[sys.executable, '-m', 'tiago_patrol.ground_truth_localizer',
             '--ros-args', '-r', f'__ns:=/{name}', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static',
             '-p', 'use_sim_time:=true'], output='screen')),
        include_scoped_launch_py_description(
            pkg_name='nav2_bringup', paths=['launch', 'navigation_launch.py'],
            namespace=name, launch_arguments={
                'namespace': name, 'params_file': str(path),
                'use_sim_time': USE_SIM_TIME, 'autostart': 'False',
                'use_composition': 'False'}),
    ])]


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
        condition=IfCondition(LaunchConfiguration('rviz')),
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


def launch_setup(context):
    global SHARE, GENERATED
    if os.environ.get('ROS_DISTRO') != 'humble':
        raise RuntimeError('This Gazebo Classic runtime requires ROS 2 Humble. See README for Jazzy limitation.')
    SHARE = Path(get_package_share_directory('tiago_patrol'))
    GENERATED = Path(tempfile.mkdtemp(prefix='tiago_patrol_'))
    robots = int(LaunchConfiguration('robots').perform(context))
    if robots not in (1, 2):
        raise ValueError('robots must be 1 or 2')
    localization = LaunchConfiguration('localization').perform(context)
    if localization not in ('amcl', 'ground_truth'):
        raise ValueError('localization must be amcl or ground_truth')
    active_spawns = dict(list(ROBOT_SPAWNS.items())[:robots])
    world_path = SHARE / 'worlds' / 'sparse_indoor_rooms.world'
    if not world_path.is_file():
        raise FileNotFoundError(f'Gazebo world file not found: {world_path}')

    nav_params = str(SHARE / 'config' / ('multi_tiago_nav.yaml' if localization == 'amcl' else 'multi_tiago_nav_v10.yaml'))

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

    actions = [
        SetEnvironmentVariable('LC_NUMERIC', 'C'),
        SetEnvironmentVariable(
            'GAZEBO_MODEL_PATH',
            os.pathsep.join(gazebo_model_paths),
        ),
        include('pal_gazebo_worlds', 'pal_gazebo.launch.py', {
            'world_name': str(world_path),
            'gazebo_version': GAZEBO_VERSION,
            'gzclient': LaunchConfiguration('gui'),
        }),
    ]

    # Spawn sequentially, and only start navigation after essential controllers succeed.
    def on_success(next_actions, label):
        def callback(event, context):
            if event.returncode != 0:
                print('[multi_tiago] FAILED: ' + label + '; navigation withheld')
                return []
            return next_actions
        return callback

    chains = []
    for name in active_spawns:
        spawn = spawn_robot(name, LaunchConfiguration(f'{name}_x'),
                            LaunchConfiguration(f'{name}_y'), LaunchConfiguration(f'{name}_yaw'))
        js = controller_spawner(name, ['joint_state_broadcaster'])
        base = controller_spawner(name, ['mobile_base_controller'])
        upper = controller_spawner(name, ['torso_controller','head_controller'])
        actions.extend([robot_state_publisher(name),
            RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=on_success([js],name+' spawn'))),
            RegisterEventHandler(OnProcessExit(target_action=js,on_exit=on_success([base],name+' joint states'))),
            RegisterEventHandler(OnProcessExit(target_action=base,on_exit=on_success([upper,guard(name),robot_navigation(name,nav_params), ExecuteProcess(cmd=[sys.executable, '-m', 'tiago_patrol.nav_startup', name, localization], output='screen'), TimerAction(period=25.0, actions=[robot_rviz(name)])],name+' base')))])
        chains.append((spawn,base))
    if len(chains) == 2:
        actions.append(RegisterEventHandler(OnProcessExit(target_action=chains[0][1],on_exit=on_success([chains[1][0]],'first robot base'))))
    actions.append(chains[0][0])

    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument('gui', default_value='True'),
        DeclareLaunchArgument('rviz', default_value='False'),
        DeclareLaunchArgument('robots', default_value='2'),
        DeclareLaunchArgument('localization', default_value='amcl'),
    ]
    for name, pose in ROBOT_SPAWNS.items():
        for axis, value in zip(('x', 'y', 'yaw'), pose):
            args.append(DeclareLaunchArgument(f'{name}_{axis}', default_value=str(value)))
    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])
