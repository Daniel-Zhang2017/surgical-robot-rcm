from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Now load from your own panda_sim_bringup
    pkg_panda_cfg = get_package_share_directory("panda_sim_bringup")

    xacro_path = os.path.join(pkg_panda_cfg, "config", "panda.urdf.xacro")
    ctrl_yaml = os.path.join(pkg_panda_cfg, "config", "ros2_controllers.yaml")
    rviz_cfg = os.path.join(pkg_panda_cfg, "config", "moveit.rviz")

    robot_description = Command(["xacro ", xacro_path])

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description},
            ctrl_yaml
        ],
        remappings=[
            ("/controller_manager/robot_description", "/robot_description"),
        ],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": False}
        ],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager-timeout", "300",
            "--controller-manager", "/controller_manager",
        ],
    )

    panda_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "panda_arm_controller",
            "--controller-manager-timeout", "300",
            "--controller-manager", "/controller_manager",
        ],
    )

    panda_hand_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "panda_hand_controller",
            "--controller-manager-timeout", "300",
            "--controller-manager", "/controller_manager",
        ],
    )

    # Static TF: world -> panda_link0, for your RCM / trocar marker
    static_tf_world_base = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "world", "panda_link0"],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_cfg],
        output="screen",
    )

    rcm_node = Node(
        package="panda_rcm_control",
        executable="rcm_node",
        parameters=[
            # {"robot_description": robot_description},
            {"trocar_x": 0.3},
            {"trocar_y": 0.0},
            {"trocar_z": 0.5},
        ],
        output="screen",
    )

    return LaunchDescription([
        ros2_control_node,
        robot_state_publisher,
        static_tf_world_base,
        joint_state_broadcaster_spawner,
        panda_arm_controller_spawner,
        panda_hand_controller_spawner,
        rviz_node,
        rcm_node
    ])
