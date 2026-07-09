"""
Launch file for W3 Robot Bridge — Dual-arm OpenARM motor control.

Pre-requisites (run as root before launching):
    # can0/can1: CAN FD 1M+5M (Damiao MIT mode)
    sudo ip link set can0 down 2>/dev/null
    sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on
    sudo ip link set can0 up

    sudo ip link set can1 down 2>/dev/null
    sudo ip link set can1 type can bitrate 1000000 dbitrate 5000000 fd on
    sudo ip link set can1 up

    # can2: Standard CAN 1M (Tigertoe encoder motors)
    sudo ip link set can2 down 2>/dev/null
    sudo ip link set can2 type can bitrate 1000000
    sudo ip link set can2 up

    # Verify
    ip -details link show can0 can1 can2
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    params_path = (
        Path(__file__).resolve().parent.parent
        / "config"
        / "w3_params.yaml"
    )

    return LaunchDescription([
        Node(
            package="w3_robot_bridge",
            executable="w3_robot_bridge_node",
            name="w3_robot_bridge_node",
            parameters=[str(params_path)],
            arguments=[],
            output="screen",
            emulate_tty=True,
        )
    ])
