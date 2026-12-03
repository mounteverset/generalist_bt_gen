#!/usr/bin/env python3
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, NotSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bt_executor_params = Path(get_package_share_directory('generalist_bringup')) / 'config' / 'bt_executor_params.yaml'
    mission_params = Path(get_package_share_directory('mission_coordinator')) / 'config' / 'mission_coordinator_params.yaml'
    ui_params = Path(get_package_share_directory('user_interface')) / 'config' / 'chat_params.yaml'
    llm_params = Path(get_package_share_directory('llm_interface')) / 'config' / 'llm_interface_params.yaml'
    context_params = Path(get_package_share_directory('context_gatherer')) / 'config' / 'context_gatherer_params.yaml'
    reasoner_params = Path(get_package_share_directory('mission_reasoner')) / 'config' / 'mission_reasoner_params.yaml'
    system_description = Path(get_package_share_directory('mission_reasoner')) / 'config' / 'system_description.yaml'

    params_file_arg = DeclareLaunchArgument(
        'bt_executor_params',
        default_value=str(bt_executor_params),
        description='Path to the bt_executor parameter file.'
    )
    mission_params_arg = DeclareLaunchArgument(
        'mission_coordinator_params',
        default_value=str(mission_params),
        description='Path to the mission_coordinator parameter file.'
    )
    ui_params_arg = DeclareLaunchArgument(
        'user_interface_params',
        default_value=str(ui_params),
        description='Path to the user_interface chat parameter file.'
    )
    llm_params_arg = DeclareLaunchArgument(
        'llm_interface_params',
        default_value=str(llm_params),
        description='Path to the llm_interface parameter file.'
    )
    context_params_arg = DeclareLaunchArgument(
        'context_gatherer_params',
        default_value=str(context_params),
        description='Path to the context_gatherer parameter file.'
    )
    reasoner_params_arg = DeclareLaunchArgument(
        'mission_reasoner_params',
        default_value=str(reasoner_params),
        description='Path to the mission_reasoner parameter file.'
    )
    system_description_arg = DeclareLaunchArgument(
        'system_description_file',
        default_value=str(system_description),
        description='Path to the active robot capability description.'
    )
    gps_fix_topic_arg = DeclareLaunchArgument(
        'gps_fix_topic',
        default_value='/gps/fix',
        description='GPS fix topic used by context gathering.'
    )
    use_cli_arg = DeclareLaunchArgument(
        'use_cli_ui',
        default_value='false',
        description='Launch CLI chat node if true, otherwise launch the web UI node.'
    )
    demo_mode_arg = DeclareLaunchArgument(
        'demo_mode',
        default_value='false',
        description=(
            'Run in demo mode. When true, mission_coordinator skips external calls and '
            'llm_interface is not launched.'
        )
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time.'
    )
    use_dummy_temperature_arg = DeclareLaunchArgument(
        'use_dummy_temperature',
        default_value='false',
        description=(
            'Start a simulated /log_temperature service that always succeeds without a '
            'sensor. Only for simulation; never enable it on the robot.'
        )
    )

    use_sim_time = SetParameter(
        'use_sim_time',
        LaunchConfiguration('use_sim_time'),
    )

    bt_executor_node = Node(
        package='bt_executor',
        executable='bt_executor_node',
        #name='bt_action_server',
        output='screen',
        parameters=[LaunchConfiguration('bt_executor_params')]
    )

    llm_interface_node = Node(
        condition=IfCondition(NotSubstitution(LaunchConfiguration('demo_mode'))),
        package='llm_interface',
        executable='llm_interface_node',
        name='llm_interface',
        output='screen',
        parameters=[LaunchConfiguration('llm_interface_params')]
    )

    context_gatherer_node = Node(
        package='context_gatherer',
        executable='context_gatherer_node',
        name='context_gatherer',
        output='screen',
        parameters=[
            LaunchConfiguration('context_gatherer_params'),
            {'gps_fix_topic': LaunchConfiguration('gps_fix_topic')},
        ],
        remappings=[
            ('/camera/image_raw', '/a200_0000/sensors/camera_0/color/image'),
            ('/camera/depth/image_raw', '/a200_0000/sensors/camera_0/depth/image'),
        ],
    )

    annotated_map_saver_node = Node(
        package='context_gatherer',
        executable='annotated_map_saver_node',
        name='annotated_map_saver',
        output='screen',
        parameters=[LaunchConfiguration('context_gatherer_params')],
    )

    satellite_map_annotator_node = Node(
        package='context_gatherer',
        executable='satellite_map_annotator_node',
        name='satellite_map_annotator',
        output='screen',
        parameters=[LaunchConfiguration('context_gatherer_params')],
    )

    mission_reasoner_node = Node(
        condition=IfCondition(NotSubstitution(LaunchConfiguration('demo_mode'))),
        package='mission_reasoner',
        executable='mission_reasoner_node',
        name='mission_reasoner',
        output='screen',
        parameters=[
            LaunchConfiguration('mission_reasoner_params'),
            {'system_description_file': LaunchConfiguration('system_description_file')},
        ]
    )

    plan_reviewer_node = Node(
        condition=IfCondition(NotSubstitution(LaunchConfiguration('demo_mode'))),
        package='plan_reviewer',
        executable='plan_reviewer_node',
        name='plan_reviewer',
        output='screen',
        parameters=[
            LaunchConfiguration('llm_interface_params'),
            {
                'review_artifact_directory': '/tmp/context_gatherer',
            },
        ]
    )

    mission_coordinator_node = Node(
        package='mission_coordinator',
        executable='mission_coordinator_node',
        name='mission_coordinator',
        output='screen',
        parameters=[
            LaunchConfiguration('mission_coordinator_params'),
            {
                'demo_mode': ParameterValue(
                    LaunchConfiguration('demo_mode'),
                    value_type=bool,
                )
            },
        ]
    )

    cli_chat_node = Node(
        condition=IfCondition(LaunchConfiguration('use_cli_ui')),
        package='user_interface',
        executable='chat_node',
        name='chat_ui_cli',
        output='screen',
        parameters=[LaunchConfiguration('user_interface_params')]
    )

    web_ui_node = Node(
        condition=IfCondition(NotSubstitution(LaunchConfiguration('use_cli_ui'))),
        package='user_interface',
        executable='web_ui_node',
        name='chat_ui_web',
        output='screen',
        parameters=[LaunchConfiguration('user_interface_params')]
    )

    dummy_log_temperature_node = Node(
        condition=IfCondition(LaunchConfiguration('use_dummy_temperature')),
        package='generalist_bringup',
        executable='dummy_log_temperature_node',
        name='dummy_log_temperature',
        output='screen',
    )

    # Bridges a real temperature topic and reports failure until a sample arrives,
    # so it cannot fake measurements; the BlueBoat tree needs it.
    blueboat_temperature_service_node = Node(
        package='generalist_bringup',
        executable='blueboat_temperature_service.py',
        name='blueboat_temperature_service',
        output='screen',
    )

    return LaunchDescription([
        params_file_arg,
        mission_params_arg,
        ui_params_arg,
        llm_params_arg,
        context_params_arg,
        reasoner_params_arg,
        system_description_arg,
        gps_fix_topic_arg,
        use_cli_arg,
        demo_mode_arg,
        use_sim_time_arg,
        use_dummy_temperature_arg,
        use_sim_time,
        bt_executor_node,
        llm_interface_node,
        mission_reasoner_node,
        plan_reviewer_node,
        annotated_map_saver_node,
        satellite_map_annotator_node,
        context_gatherer_node,
        mission_coordinator_node,
        cli_chat_node,
        web_ui_node,
        dummy_log_temperature_node,
        blueboat_temperature_service_node,
    ])
