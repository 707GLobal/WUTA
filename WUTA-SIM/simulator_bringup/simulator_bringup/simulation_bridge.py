"""Observe truth lap times and LiDAR-to-command latency without driving FSD."""

import math
import time
from typing import Optional

import rclpy
from autoware_msgs.msg import Command
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64, UInt32
from wuta_msgs.msg import MissionState


TIMEOUT_NS = 500_000_000
FUTURE_NS = 50_000_000


class SimulationBridge(Node):
    def __init__(self) -> None:
        super().__init__("simulation_bridge")
        ground_truth_topic = self.declare_parameter("ground_truth_topic", "/sim/ground_truth").value
        self.timing_min_lap_duration = self.declare_parameter("timing_min_lap_duration", 1.0).value
        self.lap_time_pub = self.create_publisher(Float64, "/system/lap_time", 10)
        self.latency_pub = self.create_publisher(Float64, "/system/simulator_latency", 10)
        self.create_subscription(Odometry, ground_truth_topic, self._on_ground_truth, 10)
        self.create_subscription(MissionState, "/system/mission_state", self._on_mission_state, 10)
        self.create_subscription(PointCloud2, "/hesai/pandar", self._on_lidar, 10)
        self.create_subscription(Command, "/control/command", self._on_command, 10)
        self.create_subscription(UInt32, "/system/lap_count", self._on_lap_count, 10)

        self.samples = {}
        self.last_ros_ns = 0
        self.latest_mission_state: Optional[MissionState] = None
        self.completed_laps = 0
        self._reset_lap_timer()

    def _fresh(self, source, now, received):
        if source not in self.samples:
            return False
        stamp, arrival = self.samples[source]
        return -FUTURE_NS <= now - stamp < TIMEOUT_NS and received - arrival < TIMEOUT_NS

    def _accept(self, source, stamp):
        now = self.get_clock().now().nanoseconds
        received = time.monotonic_ns()
        if now < self.last_ros_ns:
            self.samples.clear()
            self.latest_mission_state = None
            self.completed_laps = 0
            self._reset_lap_timer()
        self.last_ros_ns = now
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        previous = self.samples.get(source)
        if (not 0 <= stamp.nanosec < 1_000_000_000 or ns <= 0
                or not -FUTURE_NS <= now - ns < TIMEOUT_NS
                or (previous and ns <= previous[0])):
            return False
        if source in ("truth", "mission") and (
            not self._fresh(source, now, received) or ns - previous[0] >= TIMEOUT_NS
        ):
            self._reset_lap_timer()
        self.samples[source] = ns, received
        return True

    def _on_ground_truth(self, msg: Odometry) -> None:
        position = msg.pose.pose.position
        if not (math.isfinite(position.x) and math.isfinite(position.y)
                and self._accept("truth", msg.header.stamp)):
            self._reset_lap_timer()
            return
        if not self._fresh("mission", self.last_ros_ns, self.samples["truth"][1]):
            self._reset_lap_timer()
            return
        if self.latest_mission_state.state in (
            MissionState.EXPLORE, MissionState.MAPPING_DONE, MissionState.RACE,
        ):
            self._update_lap_timer(msg)

    def _on_mission_state(self, msg: MissionState) -> None:
        if not self._accept("mission", msg.header.stamp):
            return
        previous = self.latest_mission_state
        if previous is None or previous.mission_mode != msg.mission_mode or msg.state not in (
            MissionState.EXPLORE, MissionState.MAPPING_DONE, MissionState.RACE,
        ):
            self._reset_lap_timer()
            self.completed_laps = 0
        self.latest_mission_state = msg

    def _on_lap_count(self, msg: UInt32) -> None:
        if self.completed_laps > 0 and abs(msg.data - self.completed_laps) > 1:
            self.get_logger().warn(
                "Lap-count mismatch: localization=%d simulator_truth=%d"
                % (msg.data, self.completed_laps),
                throttle_duration_sec=2.0,
            )

    def _on_lidar(self, msg: PointCloud2) -> None:
        self._accept("lidar", msg.header.stamp)

    def _on_command(self, msg: Command) -> None:
        if not self._accept("command", msg.header.stamp):
            return
        command, received = self.samples["command"]
        if not self._fresh("lidar", self.last_ros_ns, received):
            return
        latency = command - self.samples["lidar"][0]
        if 0 <= latency < TIMEOUT_NS:
            self.latency_pub.publish(Float64(data=latency * 1e-9))

    def _timing_spec(self, mission_mode: int) -> tuple[float, float, float]:
        """Return start-x, finish-x and half-width for the installed tracks."""
        if mission_mode == MissionState.MISSION_ACCELERATION:
            return 0.0, 75.0, 1.5
        if mission_mode == MissionState.MISSION_SKIDPAD:
            return 0.0, 0.0, 1.5
        return 0.0, 0.0, 1.75

    def _reset_lap_timer(self) -> None:
        self.previous_ground_truth = None
        self.lap_started_at_ns = None
        self.shared_timing_line_armed = False

    @staticmethod
    def _crosses_x_line(
        previous: Odometry,
        current: Odometry,
        line_x: float,
        half_width: float,
        positive_only: bool = True,
    ) -> bool:
        """True if the vehicle reference point crosses a finite x timing line."""
        previous_position = previous.pose.pose.position
        current_position = current.pose.pose.position
        if positive_only:
            if not (previous_position.x <= line_x < current_position.x):
                return False
        else:
            previous_side = previous_position.x - line_x
            current_side = current_position.x - line_x
            if previous_side == 0.0 and current_side == 0.0:
                return False
            if previous_side * current_side > 0.0:
                return False
        # Linear interpolation gives the y coordinate at the physical line.
        dx = current_position.x - previous_position.x
        ratio = 0.0 if abs(dx) < 1e-9 else (line_x - previous_position.x) / dx
        crossing_y = previous_position.y + ratio * (
            current_position.y - previous_position.y
        )
        return abs(crossing_y) <= half_width

    def _update_lap_timer(self, msg: Odometry) -> None:
        previous = self.previous_ground_truth
        self.previous_ground_truth = msg
        if previous is None:
            return

        mode = self.latest_mission_state.mission_mode
        start_x, finish_x, half_width = self._timing_spec(mode)
        stamp_ns = self.samples["truth"][0]
        shared_timing_line = abs(start_x - finish_x) < 1e-9
        is_skidpad = mode == MissionState.MISSION_SKIDPAD

        if self.lap_started_at_ns is None:
            if shared_timing_line:
                if is_skidpad and not self._crosses_x_line(previous, msg, start_x, half_width):
                    return
                self.lap_started_at_ns = stamp_ns
                self.get_logger().info("Lap timer armed at shared x=%.3f m line" % start_x)
            elif self._crosses_x_line(previous, msg, start_x, half_width):
                self.lap_started_at_ns = stamp_ns
                self.get_logger().info("Lap timer started at x=%.3f m" % start_x)
            return

        if shared_timing_line and not self.shared_timing_line_armed:
            distance_from_line = abs(msg.pose.pose.position.x - finish_x)
            if distance_from_line <= max(5.0, half_width * 3.0):
                return
            self.shared_timing_line_armed = True
            self.get_logger().info(
                "Shared timing line ready for next crossing at x=%.3f m" % finish_x
            )
            return

        if not self._crosses_x_line(
            previous, msg, finish_x, half_width,
            positive_only=is_skidpad or not shared_timing_line,
        ):
            return

        lap_time_s = (stamp_ns - self.lap_started_at_ns) * 1e-9
        if lap_time_s < self.timing_min_lap_duration:
            return

        self.lap_time_pub.publish(Float64(data=lap_time_s))
        if mode == MissionState.MISSION_TRACKDRIVE:
            self.completed_laps += 1
            self.get_logger().info(
                "Lap complete: %.3f s (start x=%.3f m, finish x=%.3f m, laps=%d)"
                % (lap_time_s, start_x, finish_x, self.completed_laps)
            )
        else:
            self.get_logger().info(
                "Lap complete: %.3f s (start x=%.3f m, finish x=%.3f m)"
                % (lap_time_s, start_x, finish_x)
            )
        self.lap_started_at_ns = stamp_ns if shared_timing_line else None
        self.shared_timing_line_armed = False


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node: Optional[SimulationBridge] = None
    try:
        node = SimulationBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
