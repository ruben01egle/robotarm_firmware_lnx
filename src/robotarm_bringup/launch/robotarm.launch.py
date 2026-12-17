import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def ripple_file():
    """ripple.yaml in the source tree: the learner writes it back, an installed copy would be overwritten."""
    path = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'ripple', 'ripple.yaml')
    path = os.path.normpath(path)
    if not os.path.isfile(path):
        raise RuntimeError(f'ripple.yaml not found at {path}, build robotarm_bringup with --symlink-install')
    return path


def ripple_state_file(path):
    """Params file that tells the learner where to write its state, the same file it is loaded from."""
    f = tempfile.NamedTemporaryFile('w', prefix='ripple_state_', suffix='.yaml', delete=False)
    yaml.safe_dump({'moteus_hardware_system': {'ros__parameters': {'ripple': {'state_file': path}}}}, f)
    f.close()
    return f.name


def generate_launch_description():
    pkg_description = get_package_share_directory('robotarm_description')
    pkg_bringup = get_package_share_directory('robotarm_bringup')

    urdf_file = os.path.join(pkg_description, 'urdf', 'robotarm.urdf.xacro')
    controller_config = os.path.join(pkg_bringup, 'config', 'controllers.yaml')
    ripple_config = ripple_file()
    ripple_state = ripple_state_file(ripple_config)

    use_hardware = LaunchConfiguration('use_hardware')
    tool = LaunchConfiguration('tool')

    declared_arguments = [
        DeclareLaunchArgument(
            'use_hardware',
            default_value='false',
            description='true: moteus hardware, false: mock_components',
        ),
        DeclareLaunchArgument(
            'tool',
            default_value='none',
            description='file name in robotarm_description/urdf/tools/ without .xacro',
        ),
    ]

    robot_description_content = Command(
        [
            FindExecutable(name='xacro'), ' ',
            urdf_file, ' ',
            'use_hardware:=', use_hardware, ' ',
            'tool:=', tool,
        ]
    )
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controller_config, ripple_config, ripple_state],
        output='both',
    )

    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    controller_spawners = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'controllers.launch.py')))

    return LaunchDescription(declared_arguments + [
        control_node,
        robot_state_pub_node,
        controller_spawners,
    ])
