import launch
import launch_ros
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
import os
import xacro

package_name = 'quadruped_description'

xacroRelativePath = 'urdf/quadruped.urdf.xacro'

rvizConfigRelativePath = 'rviz/urdf_config.rviz'

ros2controlConfigRelativePath = 'config/ros2_control.yaml'

def generate_launch_description():
    pkgPath = launch_ros.substitutions.FindPackageShare(package=package_name).find(package_name)

    xacroModelPath = os.path.join(pkgPath, xacroRelativePath)
    rvizConfigPath = os.path.join(pkgPath, rvizConfigRelativePath)
    ros2controlConfigPath = os.path.join(pkgPath, ros2controlConfigRelativePath)

    robot_desc = xacro.process_file(xacroModelPath).toxml()

    robot_description = {'robot_description': robot_desc}

    # === Launch arguments ===
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(name="gui", default_value="true", description="Start the Rviz GUI")
    )

    gui = LaunchConfiguration("gui")

    # === Launch Gazebo (Ignition) ===
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_ros.substitutions.FindPackageShare(package="ros_gz_sim").find("ros_gz_sim"), "/launch/gz_sim.launch.py"]),
        launch_arguments=[("gz_args", ["-r -v 3 empty.sdf"])],
        condition = launch.conditions.IfCondition(gui)
    )
    
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_ros.substitutions.FindPackageShare(package="ros_gz_sim").find("ros_gz_sim"), "/launch/gz_sim.launch.py"]),
        launch_arguments=[("gz_args", ["--headless-rendering -s -r -v 3 empty.sdf"])],
        condition = launch.conditions.UnlessCondition(gui)
    )

    gazebo_bridge = launch_ros.actions.Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock]"],
        output="screen"
    )

    # === Spawn robot in Ignition ===
    gz_spawn_entity = launch_ros.actions.Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic", "/robot_description",
            "-name", "quadruped",
            "-allow-remaining", "true",
            '-z', '0.4'
        ]
    )

    # === Publish robot description ===
    robot_state_publisher_node = launch_ros.actions.Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="both"
    )

    # === RViz (optional) ===
    rviz_node = launch_ros.actions.Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=['-d', rvizConfigPath]
    )

    # === Start controller manager (ros2_control_node) ===
    control_node = launch_ros.actions.Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, ros2controlConfigPath],
        output="both",
    )

    joint_state_modifier = launch_ros.actions.Node(
        package='quadruped_description',
        executable='gui_to_gazebo_mod.py',
    )

    joint_state_modifier_2 = launch_ros.actions.Node(
        package='quadruped_description',
        executable='control_angles_publisher.py',
    )
    
    joint_state_publisher = launch_ros.actions.Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
    )

    joint_state_broadcaster_spawner = launch_ros.actions.Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    # === Load controllers ===
    robot_controller_spawner = launch_ros.actions.Node(
        package="controller_manager",
        executable="spawner",
        arguments=["forward_position_controller", "--param-file", ros2controlConfigPath],
    )

    nodeList = [gazebo,
        gazebo_headless,
        gazebo_bridge,
        gz_spawn_entity,
        robot_state_publisher_node,
        rviz_node,
        control_node,
        joint_state_modifier,
        # joint_state_publisher,
        joint_state_modifier_2,
        joint_state_broadcaster_spawner,
        robot_controller_spawner]
    
    return launch.LaunchDescription(declared_arguments + nodeList)
