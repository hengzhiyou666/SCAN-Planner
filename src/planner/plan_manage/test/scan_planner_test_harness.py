"""Black-box ROS 2 test harness for the real scan_planner_node process."""

import math
import re
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker


FRAME = "map_frame"
ODOM_TOPIC = "/scan_planner_test/odom"
CLOUD_TOPIC = "/scan_planner_test/cloud"
GLOBAL_PATH_TOPIC = "/scan_planner_test/global_path"
LOCAL_PATH_TOPIC = "/scan_planner_test/local_path"


def polyline_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def cumulative_lengths(points):
    result = [0.0]
    for first, second in zip(points, points[1:]):
        result.append(result[-1] + math.dist(first, second))
    return result


def sample_polyline(points, distance):
    arc = cumulative_lengths(points)
    distance = max(0.0, min(float(distance), arc[-1]))
    for index, (first, second) in enumerate(zip(points, points[1:])):
        if distance <= arc[index + 1] + 1e-9:
            span = arc[index + 1] - arc[index]
            ratio = 0.0 if span <= 1e-12 else (distance - arc[index]) / span
            point = tuple(
                first[axis] + ratio * (second[axis] - first[axis])
                for axis in range(3)
            )
            tangent = tuple(
                (second[axis] - first[axis]) / span for axis in range(3)
            )
            return point, tangent
    first, second = points[-2:]
    span = math.dist(first, second)
    return second, tuple((second[axis] - first[axis]) / span for axis in range(3))


def point_segment_distance(point, first, second):
    direction = tuple(second[i] - first[i] for i in range(3))
    length_squared = sum(value * value for value in direction)
    if length_squared <= 1e-12:
        return math.dist(point, first)
    ratio = sum((point[i] - first[i]) * direction[i] for i in range(3)) / length_squared
    ratio = max(0.0, min(1.0, ratio))
    projection = tuple(first[i] + ratio * direction[i] for i in range(3))
    return math.dist(point, projection)


def point_polyline_distance(point, polyline):
    return min(
        point_segment_distance(point, first, second)
        for first, second in zip(polyline, polyline[1:])
    )


def closest_path_point_distance(path_points, target):
    return min(math.dist(point, target) for point in path_points)


def marker_points(marker):
    return [(point.x, point.y, point.z) for point in marker.points]


class SyntheticPlannerHarness(Node):
    """Publishes real planner inputs and records Path/Marker outputs through DDS."""

    _PROGRESS_PATTERN = re.compile(r"progress\s+([0-9]+(?:\.[0-9]+)?)")
    _LAP_PATTERN = re.compile(r"lap\s+([0-9]+)")

    def __init__(self):
        super().__init__("scan_planner_end_to_end_harness")
        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        marker_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.odom_pub = self.create_publisher(Odometry, ODOM_TOPIC, qos_profile_sensor_data)
        self.cloud_pub = self.create_publisher(PointCloud2, CLOUD_TOPIC, qos_profile_sensor_data)
        self.path_pub = self.create_publisher(Path, GLOBAL_PATH_TOPIC, path_qos)

        self.local_paths = []
        self.status_texts = []
        self.complete_paths = []
        self.reference_segments = []
        self.local_targets = []
        self.a_star_intervals = []
        self.a_star_paths = []
        self.marker_subscriptions = []

        self.create_subscription(Path, LOCAL_PATH_TOPIC, self._local_path_callback, path_qos)
        self._subscribe_marker(
            "/planning/debug/planning_status", self._planning_status_callback, marker_qos
        )
        self._subscribe_marker(
            "/planning/debug/global_path_complete", self._complete_path_callback, marker_qos
        )
        self._subscribe_marker(
            "/planning/debug/local_reference_segment", self._reference_segment_callback, marker_qos
        )
        self._subscribe_marker(
            "/planning/debug/local_target", self._local_target_callback, marker_qos
        )
        self._subscribe_marker(
            "/planning/debug/a_star_search_intervals", self._a_star_interval_callback, marker_qos
        )
        self._subscribe_marker("/a_star_list", self._a_star_path_callback, marker_qos)

        self.route = [(0.0, 0.0, 0.5), (-1.0, 0.0, 0.5)]
        self.position = self.route[0]
        self.tangent = (-1.0, 0.0, 0.0)
        self.speed = 0.0
        self.obstacle_centers = []
        self.obstacle_half_steps = 1
        self.obstacle_step = 0.10

    def _subscribe_marker(self, topic, callback, qos):
        self.marker_subscriptions.append(self.create_subscription(Marker, topic, callback, qos))

    def _local_path_callback(self, message):
        points = [
            (
                pose.pose.position.x,
                pose.pose.position.y,
                pose.pose.position.z,
            )
            for pose in message.poses
        ]
        if points:
            self.local_paths.append(points)

    def _planning_status_callback(self, marker):
        if marker.action == Marker.ADD and marker.text:
            self.status_texts.append((time.monotonic(), marker.text))

    def _complete_path_callback(self, marker):
        if marker.action == Marker.ADD and marker.type == Marker.LINE_STRIP and marker.points:
            self.complete_paths.append(marker_points(marker))

    def _reference_segment_callback(self, marker):
        if marker.action == Marker.ADD and marker.type == Marker.LINE_STRIP and marker.points:
            self.reference_segments.append(marker_points(marker))

    def _local_target_callback(self, marker):
        if marker.action == Marker.ADD and marker.type == Marker.SPHERE:
            self.local_targets.append(
                (marker.pose.position.x, marker.pose.position.y, marker.pose.position.z)
            )

    def _a_star_interval_callback(self, marker):
        if marker.action == Marker.ADD and marker.points:
            self.a_star_intervals.append(marker_points(marker))

    def _a_star_path_callback(self, marker):
        if marker.action == Marker.ADD and marker.points:
            self.a_star_paths.append(marker_points(marker))

    def set_route(self, points):
        self.route = [tuple(point) for point in points]

    def set_state_on_route(self, route_distance, speed=0.0, wrap=False):
        sample_distance = float(route_distance)
        if wrap:
            route_length = polyline_length(self.route)
            if route_length <= 1e-9:
                raise ValueError("cannot wrap a zero-length route")
            wrapped_distance = sample_distance % route_length
            # Preserve the exact seam as the end of the previous lap. The next
            # sample then enters the first segment, matching a physical crossing.
            if sample_distance > 0.0 and abs(wrapped_distance) <= 1e-9:
                sample_distance = route_length
            else:
                sample_distance = wrapped_distance
        self.position, self.tangent = sample_polyline(self.route, sample_distance)
        self.speed = float(speed)

    def set_state(self, position, tangent, speed=0.0):
        self.position = tuple(position)
        self.tangent = tuple(tangent)
        self.speed = float(speed)

    def set_obstacles(self, centers, *, half_steps=1, step=0.10):
        self.obstacle_centers = [tuple(center) for center in centers]
        self.obstacle_half_steps = int(half_steps)
        self.obstacle_step = float(step)

    def _make_odom(self, stamp):
        travel_yaw = math.atan2(self.tangent[1], self.tangent[0])
        body_yaw = travel_yaw + math.pi
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = FRAME
        message.child_frame_id = "lidar_frame"
        message.pose.pose.position.x = self.position[0]
        message.pose.pose.position.y = self.position[1]
        message.pose.pose.position.z = self.position[2]
        message.pose.pose.orientation.z = math.sin(body_yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(body_yaw / 2.0)
        # Odometry.twist is expressed in child_frame_id. Dog3 travels along -body-X.
        message.twist.twist.linear.x = -self.speed
        return message

    def _make_cloud(self, stamp):
        points = [(8.0, -8.0, 0.5)]  # Non-empty sentinel, far from every test route.
        for center_x, center_y, center_z in self.obstacle_centers:
            offsets = range(-self.obstacle_half_steps, self.obstacle_half_steps + 1)
            vertical_half_steps = min(1, self.obstacle_half_steps)
            vertical_offsets = range(-vertical_half_steps, vertical_half_steps + 1)
            for offset_x in offsets:
                for offset_y in offsets:
                    for offset_z in vertical_offsets:
                        points.append(
                            (
                                center_x + self.obstacle_step * offset_x,
                                center_y + self.obstacle_step * offset_y,
                                center_z + self.obstacle_step * offset_z,
                            )
                        )
        header = Header(stamp=stamp, frame_id=FRAME)
        return point_cloud2.create_cloud_xyz32(header, points)

    def _make_path(self, stamp):
        message = Path()
        message.header.stamp = stamp
        message.header.frame_id = FRAME
        for point in self.route:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = point[0]
            pose.pose.position.y = point[1]
            pose.pose.position.z = point[2]
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        return message

    def publish_once(self, publish_path=True, publish_odom=True, publish_cloud=True):
        stamp = self.get_clock().now().to_msg()
        if publish_odom:
            self.odom_pub.publish(self._make_odom(stamp))
        if publish_cloud:
            self.cloud_pub.publish(self._make_cloud(stamp))
        if publish_path:
            self.path_pub.publish(self._make_path(stamp))

    def pump(
        self,
        duration,
        publish_path=True,
        period=0.05,
        publish_odom=True,
        publish_cloud=True,
    ):
        import rclpy

        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.publish_once(
                publish_path=publish_path,
                publish_odom=publish_odom,
                publish_cloud=publish_cloud,
            )
            # A single spin_once handles at most one callback. Drain several queued
            # Path/Marker callbacks so the 20 Hz synthetic inputs cannot starve outputs.
            spin_deadline = time.monotonic() + min(0.025, period)
            while time.monotonic() < spin_deadline:
                rclpy.spin_once(self, timeout_sec=0.001)
            remaining = period - min(0.025, period)
            if remaining > 0.0:
                time.sleep(remaining)

    def wait_until(self, predicate, timeout, publish_path=True, message="condition"):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            self.pump(0.05, publish_path=publish_path, period=0.05)
        raise AssertionError(f"Timed out after {timeout:.1f}s waiting for {message}")

    def wait_for_discovery(self, timeout=5.0):
        self.wait_until(
            lambda: self.odom_pub.get_subscription_count() >= 2
            and self.cloud_pub.get_subscription_count() >= 1
            and self.path_pub.get_subscription_count() >= 1,
            timeout,
            publish_path=False,
            message="planner input subscriptions",
        )

    def prepare_map(self, duration=1.0):
        self.wait_for_discovery()
        self.pump(duration, publish_path=False)

    def wait_for_local_path(self, after_count=0, timeout=8.0):
        self.wait_until(
            lambda: len(self.local_paths) > after_count,
            timeout,
            publish_path=True,
            message="a new local path",
        )
        return self.local_paths[-1]

    def drive(self, start_distance, end_distance, speed=0.5, step=0.04, wrap=False):
        if end_distance < start_distance:
            raise ValueError("drive only supports increasing route distance")
        distance = float(start_distance)
        while distance < end_distance - 1e-9:
            distance = min(end_distance, distance + step)
            self.set_state_on_route(distance, speed=speed, wrap=wrap)
            self.pump(max(step / speed, 0.035), publish_path=True, period=0.035)

    def progress_values_since(self, timestamp=0.0):
        values = []
        for received_at, text in self.status_texts:
            if received_at < timestamp:
                continue
            match = self._PROGRESS_PATTERN.search(text)
            if match:
                values.append(float(match.group(1)))
        return values

    def lap_values(self):
        values = []
        for _, text in self.status_texts:
            match = self._LAP_PATTERN.search(text)
            if match:
                values.append(int(match.group(1)))
        return values

    def saw_branch(self, branch):
        return any(f"branch {branch}" in text for _, text in self.status_texts)
