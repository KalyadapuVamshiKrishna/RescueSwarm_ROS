"""Operator commands from the terminal: start, abort, recall (SIM_SPEC: these three only).

    ros2 run rs_gcs operator start      # the GCS splits the area and the drones go
    ros2 run rs_gcs operator abort      # drones hold where they are; nothing is released
    ros2 run rs_gcs operator recall     # drones fly home and land
"""
import sys
import time

import rclpy

from rs_interfaces.msg import OperatorCmd

REPEATS = 3
CMDS = {"start": OperatorCmd.CMD_START, "abort": OperatorCmd.CMD_ABORT, "recall": OperatorCmd.CMD_RECALL}


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in CMDS:
        print(__doc__)
        sys.exit(2)
    rclpy.init()
    node = rclpy.create_node("operator_cli", parameter_overrides=[
        rclpy.parameter.Parameter("use_sim_time", value=True)])
    pub = node.create_publisher(OperatorCmd, "/gcs/operator_cmd", 10)
    end = time.time() + 10
    while pub.get_subscription_count() == 0 and time.time() < end:     # wait for the GCS to listen
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        print("no GCS is listening on /gcs/operator_cmd (is `ros2 run rs_gcs gcs` running?)", file=sys.stderr)
        node.destroy_node()
        rclpy.try_shutdown()
        sys.exit(1)
    # Sent REPEATS times: discovery can report the GCS as listening a moment before its
    # side of the connection is ready, and a single message is then lost (a RECALL was lost
    # this way, safety check 2026-12-18). The GCS treats a repeat within a few seconds as
    # the same command.
    m = OperatorCmd()
    m.cmd = CMDS[sys.argv[1]]
    for _ in range(REPEATS):
        m.header.stamp = node.get_clock().now().to_msg()
        pub.publish(m)
        end = time.time() + 0.5
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    print(f"sent: {sys.argv[1]} ({REPEATS} times)")
    node.destroy_node()
    rclpy.try_shutdown()
