import math
from pathlib import Path
from typing import Optional

import rclpy
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import Pose, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64, String
from std_srvs.srv import Empty as EmptySrv


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def quaternion_from_y_pitch(pitch_rad: float):
    """Return quaternion for rotation Ry(-pitch_rad)."""
    half = -0.5 * pitch_rad
    return 0.0, math.sin(half), 0.0, math.cos(half)


class DartLauncherController(Node):
    """Topic controller for the virtual pitch dart launcher."""

    def __init__(self):
        super().__init__("dart_launcher")

        self.declare_parameter("use_gazebo", True)
        self.declare_parameter("dart_model_name", "dart_projectile")
        self.declare_parameter("dart_link_name", "base_link")
        self.declare_parameter("dart_urdf_package", "dart_description")
        self.declare_parameter("dart_urdf_path", "urdf/square_dart_cross_tail.urdf")
        self.declare_parameter("pitch_min_deg", -5.0)
        self.declare_parameter("pitch_max_deg", 75.0)
        self.declare_parameter("initial_pitch_deg", 0.0)
        self.declare_parameter("joint_state_rate_hz", 30.0)
        self.declare_parameter("launch_twist_topic", "/dart_projectile/launch_twist")
        self.declare_parameter("launch_command_repeat_count", 5)
        self.declare_parameter("launch_command_repeat_period_sec", 0.05)
        self.declare_parameter("post_spawn_fire_delay_sec", 0.50)
        self.declare_parameter("cleanup_stale_launcher_entity", True)
        self.declare_parameter("stale_launcher_entity_name", "dart_launcher")
        self.declare_parameter("launcher_origin_x", 0.0)
        self.declare_parameter("launcher_origin_y", 0.0)
        self.declare_parameter("launcher_origin_z", 0.0)
        self.declare_parameter("pitch_joint_origin_x", 0.0)
        self.declare_parameter("pitch_joint_origin_y", 0.0)
        self.declare_parameter("pitch_joint_origin_z", 0.34)
        self.declare_parameter("dart_spawn_x", 0.28)
        self.declare_parameter("dart_spawn_y", 0.0)
        self.declare_parameter("dart_spawn_z", 0.055)
        self.declare_parameter("service_wait_timeout_sec", 5.0)

        self.use_gazebo = bool(self.get_parameter("use_gazebo").value)
        self.dart_model_name = str(self.get_parameter("dart_model_name").value)
        self.dart_link_name = str(self.get_parameter("dart_link_name").value)
        self.pitch_min_rad = math.radians(float(self.get_parameter("pitch_min_deg").value))
        self.pitch_max_rad = math.radians(float(self.get_parameter("pitch_max_deg").value))
        self.pitch_rad = clamp(
            math.radians(float(self.get_parameter("initial_pitch_deg").value)),
            self.pitch_min_rad,
            self.pitch_max_rad,
        )
        self.launch_twist_topic = str(self.get_parameter("launch_twist_topic").value)
        self.launch_command_repeat_count = max(
            1, int(self.get_parameter("launch_command_repeat_count").value)
        )
        self.launch_command_repeat_period_sec = max(
            0.01, float(self.get_parameter("launch_command_repeat_period_sec").value)
        )
        self.post_spawn_fire_delay_sec = max(
            0.0, float(self.get_parameter("post_spawn_fire_delay_sec").value)
        )
        self.service_wait_timeout_sec = float(
            self.get_parameter("service_wait_timeout_sec").value
        )
        self.cleanup_stale_launcher_entity = bool(
            self.get_parameter("cleanup_stale_launcher_entity").value
        )
        self.stale_launcher_entity_name = str(
            self.get_parameter("stale_launcher_entity_name").value
        )

        self.launcher_origin = (
            float(self.get_parameter("launcher_origin_x").value),
            float(self.get_parameter("launcher_origin_y").value),
            float(self.get_parameter("launcher_origin_z").value),
        )
        self.pitch_joint_origin = (
            float(self.get_parameter("pitch_joint_origin_x").value),
            float(self.get_parameter("pitch_joint_origin_y").value),
            float(self.get_parameter("pitch_joint_origin_z").value),
        )
        self.dart_spawn_offset = (
            float(self.get_parameter("dart_spawn_x").value),
            float(self.get_parameter("dart_spawn_y").value),
            float(self.get_parameter("dart_spawn_z").value),
        )

        self.dart_xml = self._read_dart_urdf()
        self.dart_spawned = False
        self.dart_loaded = False
        self.loading_in_progress = False
        self.spawn_in_progress = False
        self.pending_fire_speed: Optional[float] = None
        self.spawn_after_delete = False
        self.post_spawn_fire_timer = None
        self.launch_command_timer = None
        self.launch_command_msg: Optional[Twist] = None
        self.launch_command_remaining = 0

        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.status_pub = self.create_publisher(String, "~/status", 10)
        self.launch_twist_pub = self.create_publisher(Twist, self.launch_twist_topic, 10)

        self.create_subscription(Float64, "~/pitch_deg", self._on_pitch_deg, 10)
        self.create_subscription(Empty, "~/load", self._on_load, 10)
        self.create_subscription(Float64, "~/fire", self._on_fire, 10)

        self.spawn_client = self.create_client(SpawnEntity, "/spawn_entity")
        self.delete_client = self.create_client(DeleteEntity, "/delete_entity")
        self.pause_client = self.create_client(EmptySrv, "/pause_physics")
        self.unpause_client = self.create_client(EmptySrv, "/unpause_physics")

        rate_hz = max(1.0, float(self.get_parameter("joint_state_rate_hz").value))
        self.create_timer(1.0 / rate_hz, self._publish_joint_state)
        if self.use_gazebo:
            self.cleanup_timer = self.create_timer(
                0.5, self._cleanup_stale_launcher_entity_once
            )
        else:
            self.cleanup_timer = None

        self._publish_status(
            "ready: load respawns dart at virtual pitch link; fire publishes launch velocity"
        )
        self.get_logger().info(
            "Dart launcher ready. Topics: /dart_launcher/pitch_deg "
            "(std_msgs/Float64 degrees), /dart_launcher/load (std_msgs/Empty), "
            "/dart_launcher/fire (std_msgs/Float64 m/s), "
            "/dart_launcher/pitch_overload_g and /dart_launcher/yaw_overload_g "
            "(std_msgs/Float64 g)."
        )

    def _read_dart_urdf(self) -> str:
        package = str(self.get_parameter("dart_urdf_package").value)
        relative_path = str(self.get_parameter("dart_urdf_path").value)
        urdf_path = Path(get_package_share_directory(package)) / relative_path
        return urdf_path.read_text()

    def _publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def _publish_joint_state(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["pitch_joint"]
        msg.position = [self.pitch_rad]
        msg.velocity = [0.0]
        msg.effort = [0.0]
        self.joint_pub.publish(msg)

    def _on_pitch_deg(self, msg: Float64) -> None:
        requested = math.radians(float(msg.data))
        self.pitch_rad = clamp(requested, self.pitch_min_rad, self.pitch_max_rad)
        pitch_deg = math.degrees(self.pitch_rad)
        self._publish_status(f"pitch set to {pitch_deg:.2f} deg")
        self.get_logger().info(f"Pitch set to {pitch_deg:.2f} deg")

        if self.use_gazebo and self.dart_loaded:
            self.load_dart(clear_pending_fire=False)

    def _on_load(self, _: Empty) -> None:
        self.load_dart()

    def _on_fire(self, msg: Float64) -> None:
        speed = max(0.0, float(msg.data))
        if speed <= 0.0:
            self.get_logger().warning("Ignoring fire command with non-positive speed.")
            return

        if not self.use_gazebo:
            self._publish_status(
                f"fire requested at {speed:.2f} m/s, but use_gazebo is false"
            )
            return

        if self.loading_in_progress:
            self.pending_fire_speed = speed
            self._publish_status("fire queued: dart is still loading")
            return

        if not self.dart_spawned:
            self.pending_fire_speed = speed
            self.load_dart(clear_pending_fire=False)
            return

        self._fire_loaded_dart(speed)

    def load_dart(self, clear_pending_fire: bool = True) -> None:
        if not self.use_gazebo:
            self.dart_loaded = True
            self._publish_status("dart loaded in RViz mode")
            return

        if self.loading_in_progress:
            self._publish_status("load ignored: dart is already loading")
            return

        if clear_pending_fire:
            self.pending_fire_speed = None
        self.dart_loaded = True
        self.dart_spawned = False
        self.loading_in_progress = True
        self._pause_physics()
        self._delete_dart_then_spawn()

    def _delete_dart_then_spawn(self) -> None:
        if not self._wait_for_client(self.delete_client, "delete_entity"):
            self._spawn_dart()
            return

        self.spawn_after_delete = True
        req = DeleteEntity.Request()
        req.name = self.dart_model_name
        future = self.delete_client.call_async(req)
        future.add_done_callback(self._on_delete_before_spawn_complete)

    def _on_delete_before_spawn_complete(self, future) -> None:
        self.spawn_after_delete = False
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().warning(f"DeleteEntity before spawn failed: {exc}")
        else:
            if result.success:
                self.get_logger().info(f"Deleted old dart '{self.dart_model_name}'.")

        self.dart_spawned = False
        self._spawn_dart()

    def _spawn_dart(self) -> None:
        if self.spawn_in_progress:
            return

        if not self._wait_for_client(self.spawn_client, "spawn_entity"):
            self.loading_in_progress = False
            return

        self.spawn_in_progress = True
        req = SpawnEntity.Request()
        req.name = self.dart_model_name
        req.xml = self.dart_xml
        req.robot_namespace = ""
        req.initial_pose = self._loaded_dart_pose()
        req.reference_frame = "world"

        future = self.spawn_client.call_async(req)
        future.add_done_callback(self._on_spawn_complete)
        self._publish_status("spawning dart at virtual pitch link")

    def _on_spawn_complete(self, future) -> None:
        self.spawn_in_progress = False
        self.loading_in_progress = False
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f"SpawnEntity call failed: {exc}")
            self._publish_status("dart spawn failed")
            return

        if result.success:
            self.get_logger().info(f"Spawned dart entity '{self.dart_model_name}'.")
            self.dart_spawned = True
            self._publish_status(
                f"dart loaded at {math.degrees(self.pitch_rad):.2f} deg"
            )
        else:
            self.get_logger().warning(
                f"SpawnEntity returned false: {result.status_message}"
            )
            self.dart_spawned = True

        if self.pending_fire_speed is not None:
            speed = self.pending_fire_speed
            self.pending_fire_speed = None
            self._schedule_post_spawn_fire(speed)

    def _schedule_post_spawn_fire(self, speed_mps: float) -> None:
        if self.post_spawn_fire_timer is not None:
            self.post_spawn_fire_timer.cancel()

        def fire_once():
            if self.post_spawn_fire_timer is not None:
                self.post_spawn_fire_timer.cancel()
                self.post_spawn_fire_timer = None
            self._fire_loaded_dart(speed_mps)

        self.post_spawn_fire_timer = self.create_timer(
            max(0.001, self.post_spawn_fire_delay_sec), fire_once
        )

    def _fire_loaded_dart(self, speed_mps: float) -> None:
        if self.loading_in_progress or self.spawn_in_progress:
            self.pending_fire_speed = speed_mps
            self._publish_status("fire queued: waiting for dart spawn")
            return

        self.dart_loaded = False
        self.dart_spawned = False

        direction = self._launch_direction()
        twist = Twist()
        twist.linear.x = speed_mps * direction[0]
        twist.linear.y = speed_mps * direction[1]
        twist.linear.z = speed_mps * direction[2]
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = 0.0

        self.get_logger().info(
            "Publishing launch velocity to %s: linear=(%.2f, %.2f, %.2f) m/s"
            % (
                self.launch_twist_topic,
                twist.linear.x,
                twist.linear.y,
                twist.linear.z,
            )
        )

        self._start_launch_twist_burst(twist)
        self._unpause_physics()
        self._publish_status(
            f"dart fired at {speed_mps:.2f} m/s and "
            f"{math.degrees(self.pitch_rad):.2f} deg"
        )

    def _start_launch_twist_burst(self, twist: Twist) -> None:
        if self.launch_command_timer is not None:
            self.launch_command_timer.cancel()
            self.launch_command_timer = None

        self.launch_command_msg = twist
        self.launch_command_remaining = self.launch_command_repeat_count
        self._publish_next_launch_twist()

        if self.launch_command_remaining > 0:
            self.launch_command_timer = self.create_timer(
                self.launch_command_repeat_period_sec,
                self._publish_next_launch_twist,
            )

    def _publish_next_launch_twist(self) -> None:
        if self.launch_command_msg is None or self.launch_command_remaining <= 0:
            if self.launch_command_timer is not None:
                self.launch_command_timer.cancel()
                self.launch_command_timer = None
            return

        self.launch_twist_pub.publish(self.launch_command_msg)
        self.launch_command_remaining -= 1

        if self.launch_command_remaining <= 0 and self.launch_command_timer is not None:
            self.launch_command_timer.cancel()
            self.launch_command_timer = None
            self.launch_command_msg = None

    def _wait_for_client(self, client, name: str) -> bool:
        if client.service_is_ready():
            return True
        if client.wait_for_service(timeout_sec=self.service_wait_timeout_sec):
            return True
        service_name = name if name.startswith("/") else f"/{name}"
        if self._service_is_visible(service_name):
            self.get_logger().warning(
                f"Gazebo service '{service_name}' is visible but not ready; "
                "sending request anyway."
            )
            return True
        self.get_logger().warning(f"Gazebo service '{service_name}' is not available.")
        self._log_matching_services()
        self._publish_status(f"waiting for gazebo service {service_name}")
        return False

    def _service_is_visible(self, service_name: str) -> bool:
        for visible_name, service_types in self.get_service_names_and_types():
            if visible_name == service_name and service_types:
                return True
        return False

    def _log_matching_services(self) -> None:
        matches = []
        for service_name, service_types in self.get_service_names_and_types():
            lowered = service_name.lower()
            if (
                "state" in lowered
                or "entity" in lowered
                or "physics" in lowered
            ):
                matches.append(f"{service_name}: {', '.join(service_types)}")

        if matches:
            self.get_logger().warning(
                "Visible relevant services: " + " | ".join(sorted(matches))
            )
        else:
            self.get_logger().warning("No relevant Gazebo services are visible to node.")

    def _pause_physics(self) -> None:
        if not self.pause_client.service_is_ready():
            self.pause_client.wait_for_service(timeout_sec=0.1)
        if self.pause_client.service_is_ready():
            self.pause_client.call_async(EmptySrv.Request())

    def _unpause_physics(self) -> None:
        if not self.unpause_client.service_is_ready():
            self.unpause_client.wait_for_service(timeout_sec=0.1)
        if self.unpause_client.service_is_ready():
            self.unpause_client.call_async(EmptySrv.Request())

    def _cleanup_stale_launcher_entity_once(self) -> None:
        if self.cleanup_timer is not None:
            self.cleanup_timer.cancel()

        if not self.cleanup_stale_launcher_entity:
            return
        if not self.delete_client.wait_for_service(timeout_sec=0.1):
            self.cleanup_timer = self.create_timer(
                0.5, self._cleanup_stale_launcher_entity_once
            )
            return

        req = DeleteEntity.Request()
        req.name = self.stale_launcher_entity_name
        future = self.delete_client.call_async(req)
        future.add_done_callback(self._on_cleanup_stale_launcher_entity_complete)

    def _on_cleanup_stale_launcher_entity_complete(self, future) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().debug(f"Stale launcher cleanup failed: {exc}")
            return

        if result.success:
            self.get_logger().info(
                f"Deleted stale Gazebo entity '{self.stale_launcher_entity_name}'."
            )
            self._publish_status(
                f"deleted stale gazebo entity {self.stale_launcher_entity_name}"
            )

    def _loaded_dart_pose(self) -> Pose:
        origin_x, origin_y, origin_z = self.launcher_origin
        joint_x, joint_y, joint_z = self.pitch_joint_origin
        local_x, local_y, local_z = self.dart_spawn_offset

        c = math.cos(self.pitch_rad)
        s = math.sin(self.pitch_rad)

        pose = Pose()
        pose.position.x = origin_x + joint_x + c * local_x - s * local_z
        pose.position.y = origin_y + joint_y + local_y
        pose.position.z = origin_z + joint_z + s * local_x + c * local_z
        qx, qy, qz, qw = quaternion_from_y_pitch(self.pitch_rad)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        return pose

    def _launch_direction(self):
        return (math.cos(self.pitch_rad), 0.0, math.sin(self.pitch_rad))


def main(args=None):
    rclpy.init(args=args)
    node = DartLauncherController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
