import os
from datetime import datetime
import yaml
import tempfile
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _load_yaml(package_name, rel_path):
    path = os.path.join(get_package_share_directory(package_name), rel_path)
    try:
        with open(path) as f:
            return yaml.safe_load(f)
    except EnvironmentError:
        return {}


def _parse_robot_side(raw_value):
    if raw_value is None:
        return []
    raw_value = raw_value.strip()
    if not raw_value:
        return []
    try:
        parsed = yaml.safe_load(raw_value)
    except yaml.YAMLError:
        parsed = raw_value
    if isinstance(parsed, list):
        values = parsed
    elif isinstance(parsed, str):
        if ',' in parsed:
            values = [item.strip() for item in parsed.split(',') if item.strip()]
        else:
            values = [parsed.strip()] if parsed.strip() else []
    else:
        values = [str(parsed).strip()]
    return [value for value in values if value]


def _normalize_robot_sides(robot_sides):
    if not robot_sides:
        return []
    normalized = [side.strip().lower() for side in robot_sides if side.strip()]
    if len(normalized) == 1 and normalized[0] == 'dual':
        return ['left', 'right']
    if 'dual' in normalized:
        raise RuntimeError("robot_side cannot mix 'dual' with other values.")
    return normalized


def _absolute_namespace(raw_value):
    value = raw_value.strip().strip('/')
    return f'/{value}' if value else ''


def _shutdown_if_failed(event, context):
    # the launch does not go on when the joint dynamics could not be applied to MuJoCo
    if event.returncode != 0:
        return [Shutdown(reason='the joint dynamics were not applied to MuJoCo')]
    return None


def _launch_setup(context, *args, **kwargs):
    overrides = kwargs.get('overrides', {})
    digital_twin_role = kwargs.get('digital_twin_role', 'standalone')

    def setting(name):
        return str(overrides[name]) if name in overrides else LaunchConfiguration(name).perform(context)

    robot_sides = _normalize_robot_sides(
        _parse_robot_side(setting('robot_side'))
    )
    use_mujoco           = setting('use_mujoco')
    load_gripper         = setting('load_gripper')
    load_mobile          = setting('load_mobile')
    load_azure           = setting('load_azure')
    load_d435i           = setting('load_d435i')
    use_fake_hardware    = setting('use_fake_hardware')
    fake_sensor_commands = setting('fake_sensor_commands')
    namespace            = setting('namespace')
    frame_prefix         = setting('frame_prefix')
    enable_mujoco_viewer = setting('enable_mujoco_viewer')
    launch_rviz          = setting('launch_rviz')
    launch_move_group    = setting('launch_move_group')

    if not robot_sides:
        raise RuntimeError("robot_side must be 'left', 'right', or 'dual'.")
    allowed = {'left', 'right'}
    if any(side not in allowed for side in robot_sides):
        raise RuntimeError("robot_side must be 'left', 'right', or 'dual'.")
    if len(set(robot_sides)) != len(robot_sides):
        raise RuntimeError("robot_side entries must be unique.")

    is_dual = len(robot_sides) == 2

    pkg_desc = get_package_share_directory('fr3_husky_description')
    pkg_ctrl = get_package_share_directory('fr3_husky_controller')

    #  URDF + MJCF paths
    if is_dual:
        urdf_path = os.path.join(pkg_desc, 'robots', 'dual_fr3.urdf.xacro')
        mjcf_path = os.path.join(pkg_desc, 'mjcf', 'dual_fr3.xml.xacro')
        xacro_mappings = {
            'ros2_control': 'true', 'with_sc': 'false', 'fix_finger': 'false',
            'hand': load_gripper, 'mobile': load_mobile, 'use_azure': load_azure, 'use_d435i': load_d435i,
            'use_mujoco': use_mujoco, 'use_fake_hardware': use_fake_hardware,
            'fake_sensor_commands': fake_sensor_commands,
        }
    else:
        urdf_path = os.path.join(pkg_desc, 'robots', 'single_fr3.urdf.xacro')
        mjcf_path = os.path.join(pkg_desc, 'mjcf', 'single_fr3.xml.xacro')
        xacro_mappings = {
            'ros2_control': 'true', 'with_sc': 'false', 'fix_finger': 'false',
            'side': robot_sides[0], 'hand': load_gripper, 'mobile': load_mobile, 'use_azure': load_azure, 'use_d435i': load_d435i,
            'use_mujoco': use_mujoco, 'use_fake_hardware': use_fake_hardware,
            'fake_sensor_commands': fake_sensor_commands,
        }

    robot_description = xacro.process_file(urdf_path, mappings=xacro_mappings).toprettyxml(indent='  ')

    # Controllers YAML
    controllers_yaml = os.path.join(pkg_ctrl, 'config', 'fr3_ros_controllers.yaml')

    #  Topic names
    joint_states_topic = 'dual_fr3/joint_states' if is_dual else f'{robot_sides[0]}_fr3/joint_states'
    if is_dual:
        jsp_sources = [joint_states_topic,
                       'left_franka_gripper/joint_states',
                       'right_franka_gripper/joint_states']
    else:
        jsp_sources = [joint_states_topic, f'{robot_sides[0]}_franka_gripper/joint_states']

    # Identified joint dynamics: the parameter files of the selected arms (an arm without a file keeps its defaults)
    joint_dynamics_files = [
        path for path in (
            os.path.join(get_package_share_directory('fr3_husky_description'), 'config', 'dynamics', f'{side}_fr3_dynamics.yaml')
            for side in robot_sides)
        if os.path.isfile(path)]

    #  controller_manager parameters 
    cm_params = [controllers_yaml, {'robot_description': robot_description}]
    cm_params += joint_dynamics_files  # for the robot model of the controller
    if use_mujoco.lower() == 'true':
        digital_twin_parameters = {}
        if digital_twin_role == 'simulation':
            twin_config_path = setting('twin_config')
            if not os.path.isabs(twin_config_path):
                twin_config_path = os.path.join(pkg_ctrl, twin_config_path)
            with open(twin_config_path, encoding='utf-8') as config_file:
                twin_config = yaml.safe_load(config_file) or {}
            digital_twin_parameters = twin_config.get('mujoco_digital_twin', {}).get(
                'ros__parameters', {})
        actuator_history_samples = int(
            digital_twin_parameters.get('actuator_history_samples', 32))
        xacro_args = (
            f' hand:={load_gripper} mobile:={load_mobile}'
            f' use_azure:={load_azure} use_d435i:={load_d435i}')
        xacro_args += f' actuator_history_samples:={actuator_history_samples}'
        if not is_dual:
            xacro_args += f' side:={robot_sides[0]}'
        cm_params.extend([
            {'mujoco_scene_xacro_path': mjcf_path},
            {'mujoco_scene_xacro_args': xacro_args},
            {'mujoco_ros_namespace': _absolute_namespace(namespace)},
            {'mujoco_frame_prefix': frame_prefix},
            {'mujoco_enable_viewer': enable_mujoco_viewer.lower() == 'true'},
        ])
        if digital_twin_role == 'simulation':
            ghost_color = digital_twin_parameters.get(
                'ghost_color_rgba', [1.0, 0.1, 0.05, 0.28])
            if len(ghost_color) != 4:
                raise RuntimeError('mujoco_digital_twin.ghost_color_rgba must have four values')
            cm_params.extend([
                {'mujoco_enable_camera_publishing': bool(
                    digital_twin_parameters.get('enable_camera_publishing', False))},
                {'mujoco_camera_publish_rate': float(
                    digital_twin_parameters.get('camera_publish_rate_hz', 30.0))},
                {'mujoco_camera_publish_pointcloud': bool(
                    digital_twin_parameters.get('publish_pointcloud', False))},
                {'mujoco_ghost_overlay_enabled': bool(
                    digital_twin_parameters.get('ghost_overlay_enabled', True))},
                # This is intentionally the root-namespace real JointState,
                # never the namespaced /mujoco/... digital-twin JointState.
                {'mujoco_ghost_joint_state_topic': str(
                    digital_twin_parameters.get(
                        'ghost_joint_state_topic', f'/{joint_states_topic}'))},
                {'mujoco_ghost_update_rate_hz': float(
                    digital_twin_parameters.get('ghost_update_rate_hz', 60.0))},
                {'mujoco_ghost_state_timeout_ms': float(
                    digital_twin_parameters.get('ghost_state_timeout_ms', 100.0))},
                {'mujoco_ghost_color_rgba': [float(value) for value in ghost_color]},
            ])
    # Keep the two real-time FCI workers on separate physical P-cores.  On the
    # robot PC, logical CPUs 2 and 3 are sibling hyperthreads of one core, so
    # the old ``2,3`` mask made both 1 kHz robot loops contend for one core.
    # The digital-twin controller is isolated on E-cores so rendering/physics
    # and online identification cannot perturb the FCI deadline path.
    if use_mujoco.lower() == 'false':
        controller_prefix = 'taskset -c 2,4'
    elif digital_twin_role == 'simulation':
        # Keep the MuJoCo workload away from the dedicated FR3 Ethernet IRQs.
        # On the Husky RCU, left/right FCI IRQs occupy CPUs 18-31 (plus a few
        # P-cores); CPUs 14-17 are outside those IRQ affinity masks.
        controller_prefix = 'taskset -c 14-17'
    else:
        controller_prefix = None

    # joint_state_broadcaster publishes a frame_id in addition to the namespaced
    # topic.  Override its default ("base_link") so simulated messages refer to
    # the same prefixed TF tree as the simulated robot_state_publisher.
    jsb_namespace = _absolute_namespace(namespace)
    jsb_node_name = f'{jsb_namespace}/joint_state_broadcaster' if jsb_namespace else '/joint_state_broadcaster'
    jsb_frame_id = f'{frame_prefix}base_link' if frame_prefix else 'base_link'
    with tempfile.NamedTemporaryFile(
        mode='w', prefix='fr3_joint_state_broadcaster_', suffix='.yaml', delete=False
    ) as jsb_param_file:
        yaml.safe_dump(
            {jsb_node_name: {'ros__parameters': {'frame_id': jsb_frame_id}}},
            jsb_param_file,
        )
        jsb_param_path = jsb_param_file.name

    #  robot_state_publisher: direct subscription when using MuJoCo 
    rsp_remappings = [('joint_states', joint_states_topic)] if use_mujoco.lower() == 'true' else []
    if digital_twin_role == 'simulation':
        # tf2 broadcasters use absolute /tf names internally.  Keep the
        # prefixed MuJoCo tree off the physical MoveIt /tf stream; otherwise
        # MoveIt tries to resolve both disconnected robot trees.
        rsp_remappings.extend([('/tf', 'tf'), ('/tf_static', 'tf_static')])

    #  Controller / Broadcaster names
    action_controller = 'dual_fr3_action_controller' if is_dual else f'{robot_sides[0]}_fr3_action_controller'
    digital_twin_controller = 'dual_fr3_digital_twin_controller' if is_dual else f'{robot_sides[0]}_fr3_digital_twin_controller'
    main_controller = digital_twin_controller if digital_twin_role == 'simulation' else action_controller
    franka_broadcaster_names = (
        ['left_franka_robot_state_broadcaster', 'right_franka_robot_state_broadcaster']
        if is_dual
        else [f'{robot_sides[0]}_franka_robot_state_broadcaster']
    )

    #  Gripper IPs
    side_ips = {'left': '172.16.5.5', 'right': '172.16.6.6'}

    #  Node list
    nodes = []

    if launch_rviz.lower() == 'true':
        nodes.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='log',
            arguments=['-d', os.path.join(pkg_ctrl, 'rviz', 'fr3.rviz')],
            parameters=[{'robot_description': robot_description}],
        ))

    controller_spawner_args = [main_controller, '--controller-manager-timeout', '60']
    if digital_twin_role in ('real', 'simulation'):
        if digital_twin_role == 'real':
            twin_config_path = setting('twin_config')
            if not os.path.isabs(twin_config_path):
                twin_config_path = os.path.join(pkg_ctrl, twin_config_path)
            with open(twin_config_path, encoding='utf-8') as config_file:
                twin_config = yaml.safe_load(config_file) or {}
            transport_parameters = twin_config.get('digital_twin_transport', {}).get(
                'ros__parameters', {})
            override_parameters = {
                'digital_twin_stream_enabled': True,
                'digital_twin_publish_divisor': int(
                    transport_parameters.get('live_publish_divisor', 4)),
            }
        else:
            override_parameters = {
                'joints': [
                    f'{side}_fr3_joint{joint}'
                    for side in robot_sides for joint in range(1, 8)],
                'feedback_log_topic': '/mujoco/digital_twin/state_batch',
            }
        with tempfile.NamedTemporaryFile(
            mode='w', prefix='fr3_twin_controller_', suffix='.yaml', delete=False
        ) as digital_twin_param_file:
            yaml.safe_dump(
                {f'/**/{main_controller}': {'ros__parameters': override_parameters}},
                digital_twin_param_file,
            )
            controller_spawner_args += ['--param-file', digital_twin_param_file.name]
        if digital_twin_role == 'simulation':
            controller_spawner_args += [
                '--controller-type', 'fr3_husky_controller/DigitalTwinController']

    nodes += [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[
                {'robot_description': robot_description},
                {'frame_prefix': frame_prefix},
            ],
            remappings=rsp_remappings,
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=namespace,
            parameters=cm_params,
            remappings=[('joint_states', joint_states_topic)],
            output='screen',
            on_exit=Shutdown(),
            prefix=controller_prefix,
        ),
        # joint_state_publisher: only for real hardware (merges arm + gripper joint states).
        # For MuJoCo, robot_state_publisher subscribes directly via rsp_remappings above.
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            namespace=namespace,
            parameters=[{'source_list': jsp_sources, 'rate': 30}],
            output='screen',
            condition=UnlessCondition(use_mujoco),
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager-timeout', '60',
                '--param-file', jsb_param_path,
            ],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=controller_spawner_args,
            output='screen',
        ),
    ]

    # franka_robot_state_broadcaster: real hardware only (skip for fake or mujoco)
    for broadcaster_name in franka_broadcaster_names:
        nodes.append(
            Node(
                package='controller_manager',
                executable='spawner',
                namespace=namespace,
                arguments=[broadcaster_name],
                output='screen',
                condition=IfCondition(PythonExpression([
                    "'", use_fake_hardware, "' == 'false' and '",
                    use_mujoco, "' != 'true'",
                ])),
            )
        )

    # gripper: real hardware only (skip for mujoco), one per side
    gripper_sides = ['left', 'right'] if is_dual else [robot_sides[0]]
    for side in gripper_sides:
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare('franka_gripper'), 'launch', 'gripper.launch.py'])
                ),
                launch_arguments={
                    'robot_ip': side_ips[side],
                    'use_fake_hardware': use_fake_hardware,
                    'namespace': namespace,
                    'hand_prefix': side,
                }.items(),
                condition=IfCondition(PythonExpression([
                    "'", load_gripper, "' == 'true' and '",
                    use_mujoco, "' != 'true'",
                ])),
            )
        )

    # ---- Optional move_group (required by fr3_move_to_joint action server) ----
    if launch_move_group.lower() == 'true':
        pkg_desc    = get_package_share_directory('fr3_husky_description')
        pkg_moveit  = get_package_share_directory('fr3_husky_moveit_config')

        if is_dual:
            urdf_mg_path = os.path.join(pkg_desc, 'robots', 'dual_fr3.urdf.xacro')
            srdf_path    = os.path.join(pkg_desc, 'robots', 'dual_fr3.srdf.xacro')

            urdf_mg_map  = {
                'ros2_control': 'false', 'with_sc': 'false', 'fix_finger': 'false',
                'hand': load_gripper, 'mobile': load_mobile,
                'use_azure': load_azure, 'use_d435i': load_d435i,
            }
            srdf_map     = {
                'with_sc': 'false', 'hand': load_gripper, 'mobile': load_mobile,
                'use_azure': load_azure, 'use_d435i': load_d435i,
            }
            cfg_sub      = 'dual'
            ctrl_yaml    = os.path.join('config', 'dual', 'dual_fr3_controllers.yaml')
            jsp_src      = ['dual_fr3/joint_states']
            joint_limits = {
                'robot_description_planning': _load_yaml(
                    'fr3_husky_moveit_config', os.path.join('config', 'dual', 'dual_fr3_joint_limits.yaml')
                )
            }
        else:
            robot_side   = robot_sides[0]
            urdf_mg_path = os.path.join(pkg_desc, 'robots', 'single_fr3.urdf.xacro')
            srdf_path    = os.path.join(pkg_desc, 'robots', 'single_fr3.srdf.xacro')
            urdf_mg_map  = {
                'ros2_control': 'false', 'with_sc': 'true', 'fix_finger': 'false',
                'side': robot_side, 'hand': load_gripper, 'mobile': load_mobile,
                'use_azure': load_azure, 'use_d435i': load_d435i,
            }
            srdf_map     = {
                'with_sc': 'true', 'side': robot_side, 'hand': load_gripper,
                'mobile': load_mobile, 'use_azure': load_azure,
                'use_d435i': load_d435i,
            }
            cfg_sub      = robot_side
            ctrl_yaml    = os.path.join('config', robot_side, 'single_fr3_controllers.yaml')
            jsp_src      = [f'{robot_side}_fr3/joint_states']
            joint_limits = {
                'robot_description_planning': _load_yaml(
                    'fr3_husky_moveit_config', os.path.join('config', cfg_sub, 'single_fr3_joint_limits.yaml')
                )
            }

        mg_robot_desc = xacro.process_file(urdf_mg_path, mappings=urdf_mg_map).toprettyxml(indent='  ')
        mg_srdf       = xacro.process_file(srdf_path, mappings=srdf_map).toprettyxml(indent='  ')
        kinematics    = _load_yaml('fr3_husky_moveit_config', os.path.join('config', cfg_sub, 'kinematics.yaml'))
        ompl_yaml     = _load_yaml('fr3_husky_moveit_config', os.path.join('config', 'ompl_planning.yaml'))
        ctrl_mgr_yaml = _load_yaml('fr3_husky_moveit_config', ctrl_yaml)

        if os.environ['ROS_DISTRO'] == 'humble':
            ompl_cfg = {
                'move_group': {
                    'planning_plugin': 'ompl_interface/OMPLPlanner',
                    'request_adapters':
                        'default_planner_request_adapters/AddTimeOptimalParameterization '
                        'default_planner_request_adapters/ResolveConstraintFrames '
                        'default_planner_request_adapters/FixWorkspaceBounds '
                        'default_planner_request_adapters/FixStartStateBounds '
                        'default_planner_request_adapters/FixStartStateCollision '
                        'default_planner_request_adapters/FixStartStatePathConstraints',
                    'start_state_max_bounds_error': 0.1,
                }
            }
            ompl_cfg['move_group'].update(ompl_yaml)

            nodes.append(Node(
                package='moveit_ros_move_group',
                executable='move_group',
                namespace=namespace,
                output='screen',
                parameters=[
                    {'robot_description': mg_robot_desc},
                    {'robot_description_semantic': mg_srdf},
                    {'robot_description_kinematics': kinematics},
                    joint_limits,
                    ompl_cfg,
                    {'moveit_manage_controllers': False,
                     'trajectory_execution.allowed_execution_duration_scaling': 1.2,
                     'trajectory_execution.allowed_goal_duration_margin': 0.5,
                     'trajectory_execution.allowed_start_tolerance': 0.01},
                    {'moveit_simple_controller_manager': ctrl_mgr_yaml,
                     'moveit_controller_manager':
                         'moveit_simple_controller_manager/MoveItSimpleControllerManager'},
                    {'publish_planning_scene': True, 'publish_geometry_updates': True,
                     'publish_state_updates': True, 'publish_transforms_updates': True},
                ],
            ))
        else:
            ompl_cfg = {
                'move_group': {
                    'planning_plugins': ['ompl_interface/OMPLPlanner'],
                    'request_adapters': [
                        'default_planning_request_adapters/ResolveConstraintFrames',
                        'default_planning_request_adapters/ValidateWorkspaceBounds',
                        'default_planning_request_adapters/CheckStartStateBounds',
                        'default_planning_request_adapters/CheckStartStateCollision',
                                        ],
                    'response_adapters': [
                        'default_planning_response_adapters/AddTimeOptimalParameterization',
                        'default_planning_response_adapters/ValidateSolution',
                        'default_planning_response_adapters/DisplayMotionPath'
                                        ],
                    'start_state_max_bounds_error': 0.1,
                }
            }
            ompl_cfg['move_group'].update(ompl_yaml)

            nodes.append(Node(
                package='moveit_ros_move_group',
                executable='move_group',
                namespace=namespace,
                output='screen',
                parameters=[
                    {'robot_description': mg_robot_desc},
                    {'robot_description_semantic': mg_srdf},
                    {'robot_description_kinematics': kinematics},
                    joint_limits,
                    ompl_cfg,
                    {'moveit_manage_controllers': False,
                     'trajectory_execution.allowed_execution_duration_scaling': 1.2,
                     'trajectory_execution.allowed_goal_duration_margin': 0.5,
                     'trajectory_execution.allowed_start_tolerance': 0.01},
                    {'moveit_simple_controller_manager': ctrl_mgr_yaml,
                     'moveit_controller_manager':
                         'moveit_simple_controller_manager/MoveItSimpleControllerManager'},
                    {'publish_planning_scene': True, 'publish_geometry_updates': True,
                     'publish_state_updates': True, 'publish_transforms_updates': True},
                ],
            ))

        # MuJoCo: bridge {side}_fr3/joint_states → joint_states for move_group's scene monitor
        if use_mujoco.lower() == 'true':
            nodes.append(Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                name='joint_state_publisher_moveit',
                namespace=namespace,
                parameters=[{'source_list': jsp_src, 'rate': 30}],
                output='screen',
            ))


    if use_mujoco.lower() == 'true':
        nodes.append(Node(
            package='fr3_husky_controller',
            executable='apply_mujoco_parameters.py',
            name='mujoco_dynamics_loader',
            namespace=namespace,
            parameters=joint_dynamics_files,
            output='screen',
            on_exit=_shutdown_if_failed,
        ))

    return nodes


def _twin_or_single_setup(context, *args, **kwargs):
    use_twin = LaunchConfiguration('use_twin').perform(context).lower() == 'true'
    if not use_twin:
        return _launch_setup(context, *args, **kwargs)

    if LaunchConfiguration('use_mujoco').perform(context).lower() == 'true':
        raise RuntimeError('use_twin:=true and use_mujoco:=true are mutually exclusive. '
                           'Normal use_mujoco mode intentionally keeps legacy root names.')
    if LaunchConfiguration('namespace').perform(context).strip('/'):
        raise RuntimeError('Digital-twin mode reserves the root graph for the real robot; '
                           'launch with namespace:="".')

    def current(name):
        return LaunchConfiguration(name).perform(context)

    common = {
        name: current(name)
        for name in (
            'robot_side', 'load_gripper', 'load_mobile', 'load_azure',
            'load_d435i', 'fake_sensor_commands', 'twin_config')
    }
    real = _launch_setup(
        context,
        overrides={
            **common, 'namespace': '', 'frame_prefix': '', 'use_mujoco': 'false',
            'use_fake_hardware': current('use_fake_hardware'),
            'enable_mujoco_viewer': 'false', 'launch_rviz': current('launch_rviz'),
            'launch_move_group': current('launch_move_group')},
        digital_twin_role='real')
    simulation = _launch_setup(
        context,
        overrides={
            **common, 'namespace': 'mujoco', 'frame_prefix': 'mujoco/',
            'use_mujoco': 'true', 'use_fake_hardware': 'false',
            'enable_mujoco_viewer': current('enable_mujoco_viewer'),
            'launch_rviz': 'false', 'launch_move_group': 'false'},
        digital_twin_role='simulation')

    twin_config_path = LaunchConfiguration('twin_config').perform(context)
    if not os.path.isabs(twin_config_path):
        twin_config_path = os.path.join(
            get_package_share_directory('fr3_husky_controller'), twin_config_path)
    if not os.path.isfile(twin_config_path):
        raise RuntimeError(f'Digital-twin config not found: {twin_config_path}')
    with open(twin_config_path, encoding='utf-8') as config_file:
        twin_config = yaml.safe_load(config_file) or {}
    recording = twin_config.get('recording_config', {}).get('ros__parameters', {})

    robot_sides = _normalize_robot_sides(
        _parse_robot_side(LaunchConfiguration('robot_side').perform(context)))
    is_dual = len(robot_sides) == 2
    load_gripper = LaunchConfiguration('load_gripper').perform(context).lower() == 'true'
    real_controller = 'dual_fr3_action_controller' if is_dual else f'{robot_sides[0]}_fr3_action_controller'
    sim_controller = 'dual_fr3_digital_twin_controller' if is_dual else f'{robot_sides[0]}_fr3_digital_twin_controller'
    arm_joint_names = [
        f'{side}_fr3_joint{joint}'
        for side in robot_sides for joint in range(1, 8)]
    gripper_joint_names = [
        f'{side}_fr3_finger_joint{finger}'
        for side in robot_sides for finger in range(1, 3)] if load_gripper else []
    # This is the arm-only FR3 launch.  load_mobile selects the stationary Husky
    # support model/geometry; it does not mean that the Husky is being driven.
    # Consequently no wheel or odometry source is required for twin startup or
    # re-synchronization.  Moving-base operation belongs to the separate
    # fr3_husky_* controller launch and needs its own cycle-indexed twin path.
    synchronization_joint_names = arm_joint_names + gripper_joint_names
    real_joint_state_topic = (
        '/dual_fr3/joint_states' if is_dual
        else f'/{robot_sides[0]}_fr3/joint_states')
    synchronization_joint_state_topics = [real_joint_state_topic, '/joint_states']
    if load_gripper:
        synchronization_joint_state_topics.extend(
            f'/{side}_franka_gripper/joint_states' for side in robot_sides)
    robot_state_topics = [
        f'/{side}_franka_robot_state_broadcaster/robot_state'
        for side in robot_sides]
    manager = Node(
        package='fr3_husky_controller',
        executable='digital_twin_supervisor.py',
        name='digital_twin_supervisor',
        output='screen',
        parameters=[
            twin_config_path,
            {
                'real_controller_name': real_controller,
                'sim_controller_name': sim_controller,
                'synchronization_joint_names': synchronization_joint_names,
                'joint_state_topics': synchronization_joint_state_topics,
                'robot_state_topics': robot_state_topics,
                'require_robot_time': current('use_fake_hardware').lower() != 'true',
            },
        ],
        on_exit=Shutdown(reason='Digital-twin manager exited'),
    )

    actions = [*real, *simulation, manager]
    if bool(recording.get('enabled', True)):
        output_root = os.path.expanduser(str(recording.get('output_root', '/tmp/fr3_digital_twin_data')))
        os.makedirs(output_root, exist_ok=True)
        trial_name = datetime.now().strftime('trial_%Y%m%d_%H%M%S')
        output_path = os.path.join(output_root, trial_name)
        topics = [str(topic) for topic in recording.get('topics', [])]
        record_all = bool(recording.get('record_all', False))
        recorder_command = ['ros2', 'bag', 'record', '-o', output_path]
        max_duration = int(recording.get('max_bag_duration_sec', 0))
        if max_duration > 0:
            recorder_command += ['--max-bag-duration', str(max_duration)]
        if str(recording.get('compression', 'none')) == 'zstd':
            recorder_command += ['--compression-mode', 'file', '--compression-format', 'zstd']
        recorder_command += ['--all'] if record_all or not topics else topics
        actions.append(ExecuteProcess(
            cmd=recorder_command,
            output='screen',
            on_exit=Shutdown(reason='Digital-twin recorder exited'),
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_side',           default_value='left',   description="Robot side: left, right, or dual"),
        DeclareLaunchArgument('namespace',            default_value='',       description='Namespace for the robot'),
        DeclareLaunchArgument('frame_prefix',         default_value='',       description='TF frame prefix; use mujoco/ for a parallel simulator'),
        DeclareLaunchArgument('enable_mujoco_viewer', default_value='true',   description='Show the interactive MuJoCo viewer'),
        DeclareLaunchArgument('load_gripper',         default_value='true',   description='Load gripper (true/false)'),
        DeclareLaunchArgument('load_mobile',          default_value='true',   description='Include the stationary Husky base model/geometry; does not enable wheel control or odometry synchronization'),
        DeclareLaunchArgument('load_azure',           default_value='false',  description='Load Azure Kinect (true/false)'),
        DeclareLaunchArgument('load_d435i',           default_value='false',  description='Load RealSense D435i (true/false)'),
        DeclareLaunchArgument('use_mujoco',           default_value='false',  description='Use MuJoCo hardware interface'),
        DeclareLaunchArgument('use_twin',             default_value='false',  description='Run real robot and isolated /mujoco digital twin together'),
        DeclareLaunchArgument('twin_config',          default_value='config/digital_twin.yaml', description='Digital-twin manager/recording YAML'),
        DeclareLaunchArgument('use_fake_hardware',    default_value='false',  description='Use fake hardware'),
        DeclareLaunchArgument('fake_sensor_commands', default_value='false',  description='Fake sensor commands'),
        DeclareLaunchArgument('launch_rviz',          default_value='true',   description='Launch RViz'),
        DeclareLaunchArgument('launch_move_group',    default_value='true',   description='Launch move_group (needed for fr3_move_to_joint)'),
        OpaqueFunction(function=_twin_or_single_setup),
    ])
