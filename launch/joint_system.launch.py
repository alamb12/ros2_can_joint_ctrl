import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("ros2_can_joint_ctrl")
    params_file = os.path.join(pkg_dir, "config", "joint_params.yaml")

    sim_node = Node(
        package="ros2_can_joint_ctrl",
        executable="joint_sim_node",
        name="joint_sim_node",
        parameters=[params_file],
        output="screen",
    )
    bridge_node = Node(
        package="ros2_can_joint_ctrl",
        executable="can_bridge_node",
        name="can_bridge_node",
        parameters=[params_file],
        output="screen",
    )
    bench_node = Node(
        package="ros2_can_joint_ctrl",
        executable="trajectory_bench_node",
        name="trajectory_bench_node",
        parameters=[params_file],
        output="screen",
    )

    return LaunchDescription([
        sim_node,
        bridge_node,
        bench_node,
        RegisterEventHandler(
            OnProcessExit(
                target_action=bench_node,
                on_exit=[Shutdown(reason="Benchmark complete")],
            )
        ),
    ])
