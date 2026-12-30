"""teleop_video and teleop_control in one container.

ros2 launch teleop_epoch teleop.launch.py input_images:=<topic>[,<topic>...] cmd_vel:=<command> \
    [streams:=front_cam[,<name>...]] [video_params:=<file>] [control_params:=<file>] \
    [container:=/<running container>]

streams names the cameras on the link, in the order of input_images.

Without container it starts a capa_component_container, which flux needs.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def split(context, name):
    return [v for v in LaunchConfiguration(name).perform(context).split(',') if v]


def launch_setup(context):
    streams = split(context, 'streams')
    images = split(context, 'input_images')
    if len(streams) != len(images):
        raise RuntimeError('streams and input_images must have the same length')
    nodes = [
        ComposableNode(
            package='teleop_epoch',
            plugin='teleop_epoch::TeleopVideo',
            name='teleop_video',
            parameters=[LaunchConfiguration('video_params'), {'streams': streams}],
            remappings=[(f'~/input/{s}/image', i) for s, i in zip(streams, images)],
        ),
        ComposableNode(
            package='teleop_epoch',
            plugin='teleop_epoch::TeleopControl',
            name='teleop_control',
            parameters=[LaunchConfiguration('control_params')],
            remappings=[
                ('~/output/cmd_vel', LaunchConfiguration('cmd_vel')),
                ('~/input/stop', LaunchConfiguration('stop')),
                ('~/output/estop', LaunchConfiguration('estop')),
                ('~/output/estop_reset', LaunchConfiguration('estop_reset')),
                ('~/output/events', 'teleop/events'),
            ],
        ),
    ]
    container = LaunchConfiguration('container').perform(context)
    if container:
        return [
            LoadComposableNodes(target_container=container, composable_node_descriptions=nodes)
        ]
    return [
        ComposableNodeContainer(
            package='capa_components',
            executable='capa_component_container',
            name='teleop_container',
            namespace='',
            composable_node_descriptions=nodes,
            output='screen',
        )
    ]


def generate_launch_description():
    def config(name):
        return PathJoinSubstitution([FindPackageShare('teleop_epoch'), 'config', name])

    return LaunchDescription(
        [
            DeclareLaunchArgument('input_images'),
            DeclareLaunchArgument('streams', default_value='front_cam'),
            DeclareLaunchArgument('cmd_vel'),
            DeclareLaunchArgument('stop', default_value='teleop/stop'),
            DeclareLaunchArgument('estop', default_value='/remote/estop'),
            DeclareLaunchArgument('estop_reset', default_value='/remote/estop_reset'),
            DeclareLaunchArgument('container', default_value=''),
            DeclareLaunchArgument('video_params', default_value=config('teleop_video.param.yaml')),
            DeclareLaunchArgument(
                'control_params', default_value=config('teleop_control.param.yaml')
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
