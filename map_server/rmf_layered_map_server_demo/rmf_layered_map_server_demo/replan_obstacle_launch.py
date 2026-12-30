# Copyright 2026 Open Source Robotics Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml

from .replan_scenarios import get_scenario


def _camera_model(source):
    """Add an RGB sensor to the installed waffle model before xacro expansion."""
    ET.register_namespace('xacro', 'http://www.ros.org/wiki/xacro')
    model = ET.parse(source)
    base = model.find(".//link[@name='base_link']")
    if base is None:
        raise ValueError('The demo camera needs a base_link')
    base.append(ET.fromstring("""
        <sensor name="motion_camera" type="camera">
          <pose>0.15 0 0.28 0 0 0</pose>
          <always_on>true</always_on>
          <update_rate>15</update_rate>
          <topic>$(arg namespace)/camera/image</topic>
          <gz_frame_id>motion_optical</gz_frame_id>
          <camera>
            <camera_info_topic>$(arg namespace)/camera/info</camera_info_topic>
            <horizontal_fov>1.57</horizontal_fov>
            <image><width>640</width><height>480</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>15</far></clip>
          </camera>
        </sensor>"""))
    return model


def _robots_argument(scenario):
    """Format robot poses for Nav2 bringup."""
    return '; '.join(
        f'{robot.name}={{x: {robot.pose[0]}, y: {robot.pose[1]}, '
        f'yaw: {robot.pose[2]}}}'
        for robot in scenario.robots
    )


def generate_replan_launch_description(scenario_name, motion_case='off', motion_wait=False):
    """Build the replanning launch description."""
    scenario_config = get_scenario(scenario_name)
    demo_share = get_package_share_directory('rmf_layered_map_server_demo')
    nav2_share = get_package_share_directory('sp_demo_nav2_bringup')
    traffic_share = get_package_share_directory('rmf_nav2_traffic')

    if scenario_name == 'simple':
        default_map = os.path.join(demo_share, 'maps', 'single_room.yaml')
        default_world = os.path.join(demo_share, 'worlds', 'single_room.sdf')
    else:
        default_map = os.path.join(nav2_share, 'maps', 'warehouse.yaml')
        default_world = os.path.join(
            get_package_share_directory('nav2_minimal_tb4_sim'),
            'worlds',
            'warehouse.sdf',
        )

    map_file = LaunchConfiguration('map')
    world_file = LaunchConfiguration('world')
    world_name = LaunchConfiguration('world_name')
    params_file = LaunchConfiguration('params_file')
    use_nav2_rviz = LaunchConfiguration('use_nav2_rviz')
    use_global_rviz = LaunchConfiguration('use_global_rviz')
    spawn_delay_sec = LaunchConfiguration('spawn_delay_sec')
    scenario_timeout_sec = LaunchConfiguration('scenario_timeout_sec')
    ttl_sec = LaunchConfiguration('ttl_sec')
    self_filter_radius = LaunchConfiguration('self_filter_radius')
    demo_params_file = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            # The traffic bridge checks the last AMCL pose when Nav2 reports success.
            'amcl.ros__parameters.update_min_a': '0.05',
            'amcl.ros__parameters.update_min_d': '0.05',
            (
                'controller_server.ros__parameters.general_goal_checker.'
                'stateful'
            ): 'False',
            (
                'controller_server.ros__parameters.general_goal_checker.'
                'xy_goal_tolerance'
            ): '0.10',
            (
                'controller_server.ros__parameters.general_goal_checker.'
                'yaw_goal_tolerance'
            ): '0.10',
            (
                'controller_server.ros__parameters.FollowPath.'
                'xy_goal_tolerance'
            ): '0.10',
        },
        convert_types=True,
    )

    declarations = [
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description=f'Static map for the {scenario_name} scenario.',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=default_world,
            description=f'Gazebo world for the {scenario_name} scenario.',
        ),
        DeclareLaunchArgument(
            'world_name',
            default_value=scenario_config.world_name,
            description='Gazebo world used by the obstacle spawner.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                nav2_share, 'params', 'nav2_multirobot_params_all.yaml'
            ),
            description='Nav2 parameters shared by both robots.',
        ),
        DeclareLaunchArgument(
            'use_nav2_rviz',
            default_value='False',
            description='Whether to open one local Nav2 RViz per robot.',
        ),
        DeclareLaunchArgument(
            'use_global_rviz',
            default_value='True',
            description='Whether to open the combined map and plan view.',
        ),
        DeclareLaunchArgument(
            'spawn_delay_sec',
            default_value='1.0',
            description='Delay between initial plans and obstacle spawn.',
        ),
        DeclareLaunchArgument(
            'scenario_timeout_sec',
            default_value='180.0',
            description='Timeout for observing a replan.',
        ),
        DeclareLaunchArgument(
            'ttl_sec',
            default_value=str(scenario_config.ttl_sec),
            description='Lifetime of observations that are not re-observed.',
        ),
        DeclareLaunchArgument(
            'self_filter_radius',
            default_value='0.22',
            description='Radius excluded from each robot scan.',
        ),
    ]

    camera_actions = []
    model_args = []
    if motion_case != 'off':
        sim = get_package_share_directory('nav2_minimal_tb3_sim')
        model = _camera_model(os.path.join(sim, 'urdf', 'gz_waffle.sdf.xacro'))
        directory = tempfile.TemporaryDirectory()
        path = os.path.join(directory.name, 'motion.sdf.xacro')
        model.write(path)
        model_args.append('robot_sdf:=' + path)
        camera_actions = [
            RegisterEventHandler(OnShutdown(on_shutdown=[
                OpaqueFunction(function=lambda context: directory.cleanup())
            ])),
            Node(
                package='ros_gz_bridge', executable='parameter_bridge',
                arguments=[
                    '/robot1/inner/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                    '/robot1/inner/camera/info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                ],
            ),
            Node(
                package='tf2_ros', executable='static_transform_publisher',
                namespace='robot1/inner',
                arguments=['--x', '0.15', '--z', '0.28', '--roll', '-1.570796327',
                           '--yaw', '-1.570796327', '--frame-id', 'base_link',
                           '--child-frame-id', 'motion_optical'],
                remappings=[('/tf_static', 'tf_static')],
            ),
        ]

    nav2_simulation = ExecuteProcess(
        cmd=[
            'ros2',
            'launch',
            'sp_demo_nav2_bringup',
            'cloned_multi_tb3_simulation_launch.py',
            f'robots:={_robots_argument(scenario_config)}',
            ['map:=', map_file],
            ['world:=', world_file],
            ['params_file:=', demo_params_file],
            ['use_rviz:=', use_nav2_rviz],
            'use_navigation:=True',
            'staged_startup:=True',
            *model_args,
        ],
        output='screen',
    )

    layered_map_server = Node(
        package='rmf_layered_map_server',
        executable='rmf_layered_map_server',
        output='screen',
        remappings=[('/map/static', '/robot0/inner/map')],
    )
    region_visualizer = Node(
        condition=IfCondition(use_global_rviz),
        package='rmf_layered_map_server_demo',
        executable='region_update_visualizer',
        output='screen',
        parameters=[{
            'output_topic': '/map/scan_region_markers',
            'show_obstacles': False,
        }],
    )
    source_contribution_visualizer = Node(
        condition=IfCondition(use_global_rviz),
        package='rmf_layered_map_server_demo',
        executable='source_contribution_visualizer',
        output='screen',
    )
    observation_nodes = [
        Node(
            package='rmf_layered_map_server_demo',
            executable='scan_region_publisher',
            namespace=f'{robot.name}/inner',
            output='screen',
            parameters=[{
                'robot_name': robot.name,
                'map_frame': 'map',
                'map_name': scenario_config.map_name,
                'scan_topic': f'/{robot.name}/inner/scan',
                'beam_stride': 1,
                'publish_period_sec': 0.5,
                'ttl_sec': ParameterValue(ttl_sec, value_type=float),
                'self_filter_radius': ParameterValue(
                    self_filter_radius, value_type=float
                ),
                'max_observation_range': scenario_config.scan_radius,
            }],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        )
        for robot in scenario_config.robots
    ]

    path_server = Node(
        package='rmf_path_server',
        executable='rmf_path_server',
        name='rmf_path_server',
        output='both',
    )
    destination_server = Node(
        package='rmf_simple_destination_server',
        executable='rmf_simple_destination_server',
        name='rmf_simple_destination_server',
        output='both',
    )
    remappings = []
    if motion_wait:
        if motion_case == 'off':
            raise ValueError('motion_wait requires a camera-enabled motion_case')
        remappings.append(('/robot1/plan/error', '/robot1/motion/blocked'))
        camera_actions.append(Node(
            package='rmf_layered_map_server_demo', executable='motion_wait',
            namespace='robot1', output='screen',
            on_exit=EmitEvent(event=Shutdown(reason='Motion wait relay stopped')),
        ))
    plan_executor = Node(
        package='rmf_plan_executor',
        executable='rmf_plan_executor',
        name='rmf_plan_executor',
        # Allow half a 1 m planning cell on the 0.10 m and 0.03 m maps.
        parameters=[{'blur_radius': 5.0 if scenario_name == 'simple' else 17.0}],
        remappings=remappings,
        output='both',
    )
    nav2_traffic = Node(
        package='rmf_nav2_traffic',
        executable='nav2_traffic',
        name='nav2_traffic',
        arguments=['-c', os.path.join(traffic_share, 'config', 'config.yaml')],
        output='both',
        parameters=[{'use_sim_time': True}],
    )
    path_visualizer = Node(
        condition=IfCondition(use_global_rviz),
        package='rmf_path_visualizer',
        executable='rmf_path_visualizer',
        name='rmf_path_visualizer',
        output='both',
    )
    scenario = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='rmf_layered_map_server_demo',
                executable='replan_obstacle_demo',
                output='screen',
                parameters=[{
                    'scenario': scenario_name,
                    'motion_case': motion_case,
                    'use_sim_time': motion_case != 'off',
                    'world_name': ParameterValue(world_name, value_type=str),
                    'spawn_delay_sec': ParameterValue(
                        spawn_delay_sec, value_type=float
                    ),
                    'scenario_timeout_sec': ParameterValue(
                        scenario_timeout_sec, value_type=float
                    ),
                }],
            ),
        ],
    )

    global_rviz = Node(
        condition=IfCondition(use_global_rviz),
        package='rviz2',
        executable='rviz2',
        name='replan_obstacle_rviz',
        arguments=[
            '-d',
            os.path.join(demo_share, 'rviz', 'nav2_observations.rviz'),
        ],
        parameters=[{'use_sim_time': False}],
        output='screen',
    )
    global_rviz_exit_handler = RegisterEventHandler(
        condition=IfCondition(use_global_rviz),
        event_handler=OnProcessExit(
            target_action=global_rviz,
            on_exit=EmitEvent(event=Shutdown(reason='global RViz exited')),
        ),
    )

    return LaunchDescription([
        *declarations,
        # Match the nested Gazebo launch for the camera bridge and world commands.
        SetEnvironmentVariable('GZ_PARTITION', os.environ.get('GZ_PARTITION', 'sim')),
        *camera_actions,
        nav2_simulation,
        layered_map_server,
        region_visualizer,
        source_contribution_visualizer,
        *observation_nodes,
        destination_server,
        path_server,
        plan_executor,
        nav2_traffic,
        path_visualizer,
        scenario,
        global_rviz,
        global_rviz_exit_handler,
    ])
