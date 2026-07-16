import math
import random
import time
from pathlib import Path
from typing import Optional

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.msg import EntityState, ModelStates
from gazebo_msgs.srv import DeleteEntity, SetEntityState, SpawnEntity
from geometry_msgs.msg import Pose, Twist
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64, String
from std_srvs.srv import Empty as EmptySrv


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def quaternion_multiply(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def quaternion_from_yaw_pitch(yaw_rad: float, pitch_rad: float):
    """Return quaternion for Rz(yaw_rad) * Ry(-pitch_rad)."""
    yaw_half = 0.5 * yaw_rad
    pitch_half = -0.5 * pitch_rad
    q_yaw = (0.0, 0.0, math.sin(yaw_half), math.cos(yaw_half))
    q_pitch = (0.0, math.sin(pitch_half), 0.0, math.cos(pitch_half))
    return quaternion_multiply(q_yaw, q_pitch)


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
        self.declare_parameter("yaw_min_deg", -180.0)
        self.declare_parameter("yaw_max_deg", 180.0)
        self.declare_parameter("initial_yaw_deg", 0.0)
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
        self.declare_parameter("guidance_light_enabled", True)
        self.declare_parameter("guidance_light_model_name", "green_guidance_light")
        self.declare_parameter("guidance_light_motion_mode", "random")
        self.declare_parameter("guidance_light_follow_launch_yaw", False)
        self.declare_parameter("guidance_light_right_bearing_deg", 7.8)
        self.declare_parameter("guidance_light_distance_m", 24.6)
        self.declare_parameter("guidance_light_random_lateral_m", 0.28)
        self.declare_parameter("guidance_light_terminal_start_delay_sec", 1.20)
        self.declare_parameter("guidance_light_move_duration_sec", 0.60)
        self.declare_parameter("guidance_light_update_rate_hz", 60.0)
        self.declare_parameter("miss_distance_timeout_sec", 10.0)
        self.declare_parameter("miss_distance_stop_speed_mps", 0.20)
        self.declare_parameter("miss_distance_min_tracking_sec", 0.20)

        self.use_gazebo = bool(self.get_parameter("use_gazebo").value)
        self.dart_model_name = str(self.get_parameter("dart_model_name").value)
        self.dart_link_name = str(self.get_parameter("dart_link_name").value)
        self.pitch_min_rad = math.radians(float(self.get_parameter("pitch_min_deg").value))
        self.pitch_max_rad = math.radians(float(self.get_parameter("pitch_max_deg").value))
        self.yaw_min_rad = math.radians(float(self.get_parameter("yaw_min_deg").value))
        self.yaw_max_rad = math.radians(float(self.get_parameter("yaw_max_deg").value))
        self.pitch_rad = clamp(
            math.radians(float(self.get_parameter("initial_pitch_deg").value)),
            self.pitch_min_rad,
            self.pitch_max_rad,
        )
        self.yaw_rad = clamp(
            math.radians(float(self.get_parameter("initial_yaw_deg").value)),
            self.yaw_min_rad,
            self.yaw_max_rad,
        )
        self.roll_rate_rad_s = 0.0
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
        self.guidance_light_enabled = bool(
            self.get_parameter("guidance_light_enabled").value
        )
        self.guidance_light_model_name = str(
            self.get_parameter("guidance_light_model_name").value
        )
        self.guidance_light_motion_mode = self._normalize_guidance_light_motion_mode(
            str(self.get_parameter("guidance_light_motion_mode").value)
        )
        self.guidance_light_follow_launch_yaw = bool(
            self.get_parameter("guidance_light_follow_launch_yaw").value
        )
        self.guidance_light_right_bearing_rad = math.radians(
            float(self.get_parameter("guidance_light_right_bearing_deg").value)
        )
        self.guidance_light_distance_m = max(
            0.0, float(self.get_parameter("guidance_light_distance_m").value)
        )
        self.guidance_light_random_lateral_m = max(
            0.0, float(self.get_parameter("guidance_light_random_lateral_m").value)
        )
        self.guidance_light_terminal_start_delay_sec = max(
            0.0,
            float(self.get_parameter("guidance_light_terminal_start_delay_sec").value),
        )
        self.guidance_light_move_duration_sec = max(
            0.0, float(self.get_parameter("guidance_light_move_duration_sec").value)
        )
        guidance_light_update_rate_hz = max(
            1.0, float(self.get_parameter("guidance_light_update_rate_hz").value)
        )
        self.guidance_light_update_period_sec = 1.0 / guidance_light_update_rate_hz
        self.miss_distance_timeout_sec = max(
            0.0, float(self.get_parameter("miss_distance_timeout_sec").value)
        )
        self.miss_distance_stop_speed_mps = max(
            0.0, float(self.get_parameter("miss_distance_stop_speed_mps").value)
        )
        self.miss_distance_min_tracking_sec = max(
            0.0, float(self.get_parameter("miss_distance_min_tracking_sec").value)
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
        self.guidance_light_timer = None
        self.guidance_light_delay_timer = None
        self.guidance_light_start_time_sec = 0.0
        self.guidance_light_start_pose: Optional[Pose] = None
        self.guidance_light_target_pose: Optional[Pose] = None
        self.guidance_light_warned_unavailable = False
        self.miss_distance_active = False
        self.miss_distance_start_time_sec = 0.0
        self.miss_distance_best_m: Optional[float] = None
        self.miss_distance_best_elapsed_sec = 0.0
        self.miss_distance_previous_relative = None
        self.miss_distance_previous_elapsed_sec = 0.0
        self.miss_distance_timeout_timer = None
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)

        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.status_pub = self.create_publisher(String, "~/status", 10)
        self.launch_twist_pub = self.create_publisher(Twist, self.launch_twist_topic, 10)
        self.miss_distance_pub = self.create_publisher(Float64, "~/miss_distance_m", 10)

        self.create_subscription(Float64, "~/pitch_deg", self._on_pitch_deg, 10)
        self.create_subscription(Float64, "~/yaw_deg", self._on_yaw_deg, 10)
        self.create_subscription(
            Float64, "~/roll_rate_deg_s", self._on_roll_rate_deg_s, 10
        )
        self.create_subscription(Empty, "~/load", self._on_load, 10)
        self.create_subscription(Float64, "~/fire", self._on_fire, 10)
        self.create_subscription(ModelStates, "/model_states", self._on_model_states, 10)

        self.spawn_client = self.create_client(SpawnEntity, "/spawn_entity")
        self.delete_client = self.create_client(DeleteEntity, "/delete_entity")
        self.set_state_client = self.create_client(SetEntityState, "/set_entity_state")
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
            "and /dart_launcher/yaw_deg (std_msgs/Float64 degrees), "
            "/dart_launcher/roll_rate_deg_s "
            "(std_msgs/Float64 deg/s roll about dart +x), "
            "/dart_launcher/load (std_msgs/Empty), /dart_launcher/fire "
            "(std_msgs/Float64 m/s), "
            "/dart_launcher/pitch_overload_g and /dart_launcher/yaw_overload_g "
            "(std_msgs/Float64 g), /dart_launcher/miss_distance_m "
            "(std_msgs/Float64 m). Green guidance light moves for "
            f"{self.guidance_light_move_duration_sec:.2f} s after each fire "
            f"in '{self.guidance_light_motion_mode}' mode."
        )

    def _read_dart_urdf(self) -> str:
        package = str(self.get_parameter("dart_urdf_package").value)
        relative_path = str(self.get_parameter("dart_urdf_path").value)
        urdf_path = Path(get_package_share_directory(package)) / relative_path
        return urdf_path.read_text()

    def _normalize_guidance_light_motion_mode(self, mode: str) -> str:
        normalized = mode.strip().lower().replace("-", "_")
        if normalized in ("random", "random_move", "random_moving"):
            return "random"
        if normalized in ("terminal", "terminal_move", "terminal_moving", "end"):
            return "terminal"

        self.get_logger().warning(
            f"Unknown guidance light motion mode '{mode}'; falling back to 'random'."
        )
        return "random"

    def _guidance_light_move_start_delay_sec(self) -> float:
        if self.guidance_light_motion_mode == "terminal":
            return self.guidance_light_terminal_start_delay_sec
        return 0.0

    def _publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def _publish_joint_state(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["yaw_joint", "pitch_joint"]
        msg.position = [self.yaw_rad, self.pitch_rad]
        msg.velocity = [0.0, 0.0]
        msg.effort = [0.0, 0.0]
        self.joint_pub.publish(msg)

    def _on_pitch_deg(self, msg: Float64) -> None:
        requested = math.radians(float(msg.data))
        self.pitch_rad = clamp(requested, self.pitch_min_rad, self.pitch_max_rad)
        pitch_deg = math.degrees(self.pitch_rad)
        self._publish_status(f"pitch set to {pitch_deg:.2f} deg")
        self.get_logger().info(f"Pitch set to {pitch_deg:.2f} deg")

        if self.use_gazebo and self.dart_loaded:
            self.load_dart(clear_pending_fire=False)

    def _on_yaw_deg(self, msg: Float64) -> None:
        requested = math.radians(float(msg.data))
        self.yaw_rad = clamp(requested, self.yaw_min_rad, self.yaw_max_rad)
        yaw_deg = math.degrees(self.yaw_rad)
        self._publish_status(f"yaw set to {yaw_deg:.2f} deg")
        self.get_logger().info(f"Yaw set to {yaw_deg:.2f} deg")

        if self.use_gazebo and self.dart_loaded:
            self.load_dart(clear_pending_fire=False)

    def _on_roll_rate_deg_s(self, msg: Float64) -> None:
        self.roll_rate_rad_s = math.radians(float(msg.data))
        roll_rate_deg_s = math.degrees(self.roll_rate_rad_s)
        self._publish_status(f"launch roll rate set to {roll_rate_deg_s:.2f} deg/s")
        self.get_logger().info(
            f"Launch roll rate set to {roll_rate_deg_s:.2f} deg/s"
        )

    def _on_model_states(self, msg: ModelStates) -> None:
        if not self.miss_distance_active:
            return

        try:
            dart_index = msg.name.index(self.dart_model_name)
            target_index = msg.name.index(self.guidance_light_model_name)
        except ValueError:
            return

        dart_position = msg.pose[dart_index].position
        target_position = msg.pose[target_index].position
        relative = (
            dart_position.x - target_position.x,
            dart_position.y - target_position.y,
            dart_position.z - target_position.z,
        )
        elapsed_sec = time.monotonic() - self.miss_distance_start_time_sec

        self._update_miss_distance_best(relative, elapsed_sec)
        self.miss_distance_previous_relative = relative
        self.miss_distance_previous_elapsed_sec = elapsed_sec

        if elapsed_sec < self.miss_distance_min_tracking_sec:
            return

        dart_speed_mps = self._linear_speed_mps(msg.twist[dart_index])
        if dart_speed_mps <= self.miss_distance_stop_speed_mps:
            self._finish_miss_distance_tracking("dart stopped")

    def _start_miss_distance_tracking(self) -> None:
        if not self.guidance_light_enabled:
            return

        if self.miss_distance_timeout_timer is not None:
            self.miss_distance_timeout_timer.cancel()
            self.miss_distance_timeout_timer = None

        self.miss_distance_active = True
        self.miss_distance_start_time_sec = time.monotonic()
        self.miss_distance_best_m = None
        self.miss_distance_best_elapsed_sec = 0.0
        self.miss_distance_previous_relative = None
        self.miss_distance_previous_elapsed_sec = 0.0

        if self.miss_distance_timeout_sec > 0.0:
            self.miss_distance_timeout_timer = self.create_timer(
                self.miss_distance_timeout_sec,
                lambda: self._finish_miss_distance_tracking("timeout"),
                clock=self.steady_clock,
            )

    def _update_miss_distance_best(self, relative, elapsed_sec: float) -> None:
        if self.miss_distance_previous_relative is None:
            distance_m = self._vector_norm(relative)
            best_elapsed_sec = elapsed_sec
        else:
            distance_m, fraction = self._relative_segment_min_distance(
                self.miss_distance_previous_relative, relative
            )
            previous_elapsed_sec = self.miss_distance_previous_elapsed_sec
            best_elapsed_sec = previous_elapsed_sec + fraction * (
                elapsed_sec - previous_elapsed_sec
            )

        if self.miss_distance_best_m is None or distance_m < self.miss_distance_best_m:
            self.miss_distance_best_m = distance_m
            self.miss_distance_best_elapsed_sec = best_elapsed_sec

    def _finish_miss_distance_tracking(self, reason: str) -> None:
        if not self.miss_distance_active:
            return

        self.miss_distance_active = False
        if self.miss_distance_timeout_timer is not None:
            self.miss_distance_timeout_timer.cancel()
            self.miss_distance_timeout_timer = None

        if self.miss_distance_best_m is None:
            self._publish_status("miss distance unavailable: no model state samples")
            self.get_logger().warning(
                "Miss distance unavailable: no model state samples."
            )
            return

        msg = Float64()
        msg.data = self.miss_distance_best_m
        self.miss_distance_pub.publish(msg)

        text = (
            f"miss distance={self.miss_distance_best_m:.3f} m, "
            f"best_time={self.miss_distance_best_elapsed_sec:.3f} s, "
            f"reason={reason}"
        )
        self._publish_status(text)
        self.get_logger().info(text)

    @staticmethod
    def _linear_speed_mps(twist: Twist) -> float:
        linear = twist.linear
        return math.sqrt(
            linear.x * linear.x + linear.y * linear.y + linear.z * linear.z
        )

    @staticmethod
    def _vector_norm(vector) -> float:
        return math.sqrt(
            vector[0] * vector[0]
            + vector[1] * vector[1]
            + vector[2] * vector[2]
        )

    @staticmethod
    def _relative_segment_min_distance(start, end):
        delta = (
            end[0] - start[0],
            end[1] - start[1],
            end[2] - start[2],
        )
        denominator = delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]
        if denominator <= 1e-12:
            return DartLauncherController._vector_norm(end), 1.0

        numerator = -(start[0] * delta[0] + start[1] * delta[1] + start[2] * delta[2])
        fraction = clamp(numerator / denominator, 0.0, 1.0)
        closest = (
            start[0] + fraction * delta[0],
            start[1] + fraction * delta[1],
            start[2] + fraction * delta[2],
        )
        return DartLauncherController._vector_norm(closest), fraction

    def _on_load(self, _: Empty) -> None:
        self.load_dart(clear_pending_fire=self.pending_fire_speed is None)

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
            self.get_logger().info(
                f"Fire queued at {speed:.2f} m/s: dart is still loading."
            )
            return

        if not self.dart_spawned:
            self.pending_fire_speed = speed
            self.load_dart(clear_pending_fire=False)
            self.get_logger().info(
                f"Fire queued at {speed:.2f} m/s: spawning dart first."
            )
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

        if self.miss_distance_active:
            self._finish_miss_distance_tracking("dart reloaded")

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
                f"dart loaded at pitch={math.degrees(self.pitch_rad):.2f} deg, "
                f"yaw={math.degrees(self.yaw_rad):.2f} deg"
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
            max(0.001, self.post_spawn_fire_delay_sec),
            fire_once,
            clock=self.steady_clock,
        )

    def _fire_loaded_dart(self, speed_mps: float) -> None:
        if self.loading_in_progress or self.spawn_in_progress:
            self.pending_fire_speed = speed_mps
            self._publish_status("fire queued: waiting for dart spawn")
            return

        launch_pose = self._loaded_dart_pose()
        self.dart_loaded = False
        self.dart_spawned = False

        direction = self._launch_direction()
        twist = Twist()
        twist.linear.x = speed_mps * direction[0]
        twist.linear.y = speed_mps * direction[1]
        twist.linear.z = speed_mps * direction[2]
        roll_rate_rad_s = self.roll_rate_rad_s
        twist.angular.x = roll_rate_rad_s * direction[0]
        twist.angular.y = roll_rate_rad_s * direction[1]
        twist.angular.z = roll_rate_rad_s * direction[2]

        self.get_logger().info(
            "Publishing launch velocity to %s: linear=(%.2f, %.2f, %.2f) m/s, "
            "angular=(%.2f, %.2f, %.2f) rad/s, roll_rate=%.2f deg/s"
            % (
                self.launch_twist_topic,
                twist.linear.x,
                twist.linear.y,
                twist.linear.z,
                twist.angular.x,
                twist.angular.y,
                twist.angular.z,
                math.degrees(roll_rate_rad_s),
            )
        )

        self._set_dart_launch_state(launch_pose, twist)
        self._start_launch_twist_burst(twist)
        self._schedule_guidance_light_motion(launch_pose)
        self._start_miss_distance_tracking()
        self._unpause_physics()
        self._publish_status(
            f"dart fired at {speed_mps:.2f} m/s and "
            f"pitch={math.degrees(self.pitch_rad):.2f} deg, "
            f"yaw={math.degrees(self.yaw_rad):.2f} deg, "
            f"roll_rate={math.degrees(roll_rate_rad_s):.2f} deg/s"
        )

    def _set_dart_launch_state(self, pose: Pose, twist: Twist) -> bool:
        if not self._wait_for_client(self.set_state_client, "set_entity_state"):
            self.get_logger().warning(
                "Could not call /set_entity_state for dart launch; "
                "falling back to /launch_twist only."
            )
            return False

        state = EntityState()
        state.name = self.dart_model_name
        state.pose = pose
        state.twist = twist
        state.reference_frame = "world"

        req = SetEntityState.Request()
        req.state = state
        future = self.set_state_client.call_async(req)
        future.add_done_callback(self._on_dart_launch_state_set_complete)
        return True

    def _on_dart_launch_state_set_complete(self, future) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().warning(f"SetEntityState for dart launch failed: {exc}")
            return

        if not result.success:
            self.get_logger().warning("SetEntityState for dart launch returned false.")
            return

        self.get_logger().info("SetEntityState applied dart launch pose and velocity.")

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
                clock=self.steady_clock,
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

    def _schedule_guidance_light_motion(self, launch_pose: Pose) -> None:
        if not self.guidance_light_enabled:
            return

        if self.guidance_light_delay_timer is not None:
            self.guidance_light_delay_timer.cancel()
            self.guidance_light_delay_timer = None

        if self.guidance_light_timer is not None:
            self.guidance_light_timer.cancel()
            self.guidance_light_timer = None

        center_pose = self._guidance_light_pose(launch_pose, lateral_offset_m=0.0)
        random_lateral_m = random.uniform(
            -self.guidance_light_random_lateral_m,
            self.guidance_light_random_lateral_m,
        )
        target_pose = self._guidance_light_pose(
            launch_pose, lateral_offset_m=random_lateral_m
        )

        self.guidance_light_start_time_sec = time.monotonic()
        self.guidance_light_start_pose = center_pose
        self.guidance_light_target_pose = target_pose
        self._set_guidance_light_pose(center_pose)

        start_delay_sec = self._guidance_light_move_start_delay_sec()
        self.get_logger().info(
            "Guidance light mode '%s': moving to bearing right %.2f deg, "
            "distance %.2f m, lateral offset %.3f m after %.3f s delay "
            "over %.3f s."
            % (
                self.guidance_light_motion_mode,
                math.degrees(self.guidance_light_right_bearing_rad),
                self.guidance_light_distance_m,
                random_lateral_m,
                start_delay_sec,
                self.guidance_light_move_duration_sec,
            )
        )

        if start_delay_sec <= 0.0:
            self._begin_guidance_light_motion()
            return

        self.guidance_light_delay_timer = self.create_timer(
            max(0.001, start_delay_sec),
            self._begin_guidance_light_motion,
            clock=self.steady_clock,
        )

    def _begin_guidance_light_motion(self) -> None:
        if self.guidance_light_delay_timer is not None:
            self.guidance_light_delay_timer.cancel()
            self.guidance_light_delay_timer = None

        if self.guidance_light_target_pose is None:
            return

        self.guidance_light_start_time_sec = time.monotonic()

        if self.guidance_light_move_duration_sec <= 0.0:
            self._set_guidance_light_pose(
                self.guidance_light_target_pose, log_result=True
            )
            return

        self.guidance_light_timer = self.create_timer(
            self.guidance_light_update_period_sec,
            self._update_guidance_light_motion,
        )

    def _update_guidance_light_motion(self) -> None:
        if (
            self.guidance_light_start_pose is None
            or self.guidance_light_target_pose is None
        ):
            if self.guidance_light_timer is not None:
                self.guidance_light_timer.cancel()
                self.guidance_light_timer = None
            return

        elapsed_sec = time.monotonic() - self.guidance_light_start_time_sec
        alpha = clamp(
            elapsed_sec / self.guidance_light_move_duration_sec,
            0.0,
            1.0,
        )
        pose = self._interpolate_pose(
            self.guidance_light_start_pose,
            self.guidance_light_target_pose,
            alpha,
        )
        self._set_guidance_light_pose(pose, log_result=alpha >= 1.0)

        if alpha >= 1.0 and self.guidance_light_timer is not None:
            self.guidance_light_timer.cancel()
            self.guidance_light_timer = None

    def _guidance_light_pose(self, launch_pose: Pose, lateral_offset_m: float) -> Pose:
        if self.guidance_light_follow_launch_yaw:
            bearing_rad = self.yaw_rad - self.guidance_light_right_bearing_rad
        else:
            bearing_rad = -self.guidance_light_right_bearing_rad
        forward_x = math.cos(bearing_rad)
        forward_y = math.sin(bearing_rad)
        left_x = -forward_y
        left_y = forward_x

        pose = Pose()
        pose.position.x = (
            launch_pose.position.x
            + self.guidance_light_distance_m * forward_x
            + lateral_offset_m * left_x
        )
        pose.position.y = (
            launch_pose.position.y
            + self.guidance_light_distance_m * forward_y
            + lateral_offset_m * left_y
        )
        pose.position.z = launch_pose.position.z
        pose.orientation.w = 1.0
        return pose

    def _interpolate_pose(self, start: Pose, target: Pose, alpha: float) -> Pose:
        pose = Pose()
        pose.position.x = (
            start.position.x + (target.position.x - start.position.x) * alpha
        )
        pose.position.y = (
            start.position.y + (target.position.y - start.position.y) * alpha
        )
        pose.position.z = (
            start.position.z + (target.position.z - start.position.z) * alpha
        )
        pose.orientation.w = 1.0
        return pose

    def _set_guidance_light_pose(self, pose: Pose, log_result: bool = False) -> None:
        if not self.set_state_client.service_is_ready():
            self.set_state_client.wait_for_service(timeout_sec=0.05)

        if not self.set_state_client.service_is_ready():
            if not self.guidance_light_warned_unavailable:
                self.get_logger().warning(
                    "Gazebo service '/set_entity_state' is not available; "
                    "guidance light cannot be moved."
                )
                self.guidance_light_warned_unavailable = True
            return

        state = EntityState()
        state.name = self.guidance_light_model_name
        state.pose = pose
        state.twist = Twist()
        state.reference_frame = "world"

        req = SetEntityState.Request()
        req.state = state
        future = self.set_state_client.call_async(req)
        if log_result:
            future.add_done_callback(
                lambda future, pose=pose: self._on_guidance_light_set_complete(
                    future, pose
                )
            )

    def _on_guidance_light_set_complete(self, future, pose: Pose) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().warning(f"SetEntityState for guidance light failed: {exc}")
            return

        if not result.success:
            self.get_logger().warning(
                "SetEntityState for guidance light returned false."
            )
            return

        self.get_logger().info(
            "Guidance light fixed at (%.3f, %.3f, %.3f)."
            % (pose.position.x, pose.position.y, pose.position.z)
        )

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

        cp = math.cos(self.pitch_rad)
        sp = math.sin(self.pitch_rad)
        cy = math.cos(self.yaw_rad)
        sy = math.sin(self.yaw_rad)

        pitched_x = cp * local_x - sp * local_z
        pitched_y = local_y
        pitched_z = sp * local_x + cp * local_z

        pose = Pose()
        pose.position.x = origin_x + joint_x + cy * pitched_x - sy * pitched_y
        pose.position.y = origin_y + joint_y + sy * pitched_x + cy * pitched_y
        pose.position.z = origin_z + joint_z + pitched_z
        qx, qy, qz, qw = quaternion_from_yaw_pitch(self.yaw_rad, self.pitch_rad)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        return pose

    def _launch_direction(self):
        cp = math.cos(self.pitch_rad)
        return (
            cp * math.cos(self.yaw_rad),
            cp * math.sin(self.yaw_rad),
            math.sin(self.pitch_rad),
        )


def main(args=None):
    rclpy.init(args=args)
    node = DartLauncherController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
