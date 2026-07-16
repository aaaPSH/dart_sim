#!/usr/bin/env python3
"""CLI tool to set yaw/pitch and fire with a given speed.

Examples:
  # Fire with yaw=5 deg, pitch=30 deg, speed=25 m/s
  python3 fire_dart.py --yaw 5 --pitch 30 --speed 25

  # Fire with a 720 deg/s roll-rate disturbance about the dart +x axis
  python3 fire_dart.py --speed 25 --roll-rate 720

  # Only reload the dart at new angles without firing
  python3 fire_dart.py --yaw 10 --pitch 45 --load-only

  # Fire immediately with the current angles (no angle change)
  python3 fire_dart.py --speed 25

  # Change yaw only, then fire
  python3 fire_dart.py --yaw -15 --speed 20

  # Change pitch only, then fire
  python3 fire_dart.py --pitch 60 --speed 30
"""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Float64


def main():
    parser = argparse.ArgumentParser(description="Adjust dart launcher yaw/pitch and fire.")
    parser.add_argument(
        "--yaw", type=float, default=None,
        help="Yaw angle in degrees (range: -180 to 180).",
    )
    parser.add_argument(
        "--pitch", type=float, default=None,
        help="Pitch angle in degrees (range: -5 to 75).",
    )
    parser.add_argument(
        "--speed", type=float, default=None,
        help="Launch speed in m/s.",
    )
    parser.add_argument(
        "--roll-rate", type=float, default=None,
        help=(
            "Initial roll angular velocity disturbance in deg/s around the "
            "dart +x axis."
        ),
    )
    parser.add_argument(
        "--load-only", action="store_true",
        help="Only adjust angles and reload the dart without firing.",
    )
    parser.add_argument(
        "--reload-before-fire",
        action="store_true",
        help=(
            "Explicitly reload before firing. Normally this is not needed because "
            "the launcher_controller loads automatically when /fire is received."
        ),
    )
    parser.add_argument(
        "--delay", type=float, default=0.3,
        help="Delay in seconds between each step (default: 0.3).",
    )
    parser.add_argument(
        "--node-name", type=str, default="fire_dart_cli",
        help="ROS node name for this CLI (default: fire_dart_cli).",
    )
    parser.add_argument(
        "--namespace", type=str, default="/dart_launcher",
        help="Namespace of the launcher controller (default: /dart_launcher).",
    )

    args = parser.parse_args()

    if args.speed is None and not args.load_only:
        parser.error("Either --speed or --load-only must be specified.")
    if args.speed is not None and args.speed <= 0:
        parser.error("--speed must be positive.")

    rclpy.init(args=sys.argv[:1])
    node = Node(args.node_name)

    ns = args.namespace.rstrip("/")
    pitch_topic = f"{ns}/pitch_deg"
    yaw_topic = f"{ns}/yaw_deg"
    roll_rate_topic = f"{ns}/roll_rate_deg_s"
    load_topic = f"{ns}/load"
    fire_topic = f"{ns}/fire"

    pitch_pub = node.create_publisher(Float64, pitch_topic, 10)
    yaw_pub = node.create_publisher(Float64, yaw_topic, 10)
    roll_rate_pub = node.create_publisher(Float64, roll_rate_topic, 10)
    load_pub = node.create_publisher(Empty, load_topic, 10)
    fire_pub = node.create_publisher(Float64, fire_topic, 10)

    # Wait for the launcher node to be ready (check if topics have subscribers).
    # We wait briefly then proceed; the launcher controller subscribes on init
    # so this should be near-instant if it is already running.
    node.get_logger().info("Waiting for launcher controller subscriptions...")
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        if (
            pitch_pub.get_subscription_count() > 0
            and yaw_pub.get_subscription_count() > 0
            and (
                args.roll_rate is None
                or roll_rate_pub.get_subscription_count() > 0
            )
            and load_pub.get_subscription_count() > 0
            and fire_pub.get_subscription_count() > 0
        ):
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    else:
        node.get_logger().warning(
            "Some launcher topics have no subscribers. Commands may be lost. "
            "Is the launcher_controller running?"
        )

    delay = max(0.05, args.delay)

    # Step 1: Set yaw angle
    if args.yaw is not None:
        msg = Float64()
        msg.data = args.yaw
        yaw_pub.publish(msg)
        node.get_logger().info(f"Set yaw to {args.yaw:.2f} deg")
        time.sleep(delay)

    # Step 2: Set pitch angle
    if args.pitch is not None:
        msg = Float64()
        msg.data = args.pitch
        pitch_pub.publish(msg)
        node.get_logger().info(f"Set pitch to {args.pitch:.2f} deg")
        time.sleep(delay)

    # Step 3: Set launch roll-rate disturbance
    if args.roll_rate is not None:
        msg = Float64()
        msg.data = args.roll_rate
        roll_rate_pub.publish(msg)
        node.get_logger().info(
            f"Set launch roll rate to {args.roll_rate:.2f} deg/s"
        )
        time.sleep(delay)

    # Step 4: Load only, or fire. For normal firing we do not publish /load
    # first: the controller handles "load then fire" atomically when /fire is
    # received, avoiding cross-topic ordering races between /load and /fire.
    if args.load_only:
        load_pub.publish(Empty())
        node.get_logger().info("Load-only mode: dart reload command sent.")
        time.sleep(delay)
    else:
        if args.reload_before_fire:
            load_pub.publish(Empty())
            node.get_logger().info("Reload command sent before firing")
            time.sleep(delay)

        msg = Float64()
        msg.data = args.speed
        fire_pub.publish(msg)
        node.get_logger().info(f"Fire command sent at {args.speed:.2f} m/s")

    # Let ROS spin briefly to ensure messages are delivered
    rclpy.spin_once(node, timeout_sec=0.2)

    node.destroy_node()
    rclpy.shutdown()
    print("Done.")


if __name__ == "__main__":
    main()
