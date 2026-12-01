import math

import numpy as np
from scipy.spatial import cKDTree

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import TransformBroadcaster


SCAN_OFFSET = np.array([0.22, 0.0], dtype=np.float64)


def quaternion_normalize(q):
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm < 1e-9:
        return np.array([0.0, 0.0, 0.0, 1.0])
    return q / norm


def quaternion_conjugate(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz
    ])


def quaternion_yaw(q):
    x, y, z, w = q
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z)
    )


def rotation(yaw):
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.array([[c, -s], [s, c]], dtype=np.float64)


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class OdometryNode(Node):
    def __init__(self):
        super().__init__(
            "bezdari_t4_odometry",
            parameter_overrides=[
                Parameter("use_sim_time", value=True)
            ]
        )

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        self.odom_publisher = self.create_publisher(
            Odometry,
            "/odom",
            20
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            Imu,
            "/imu/data",
            self.imu_callback,
            sensor_qos
        )
        self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            sensor_qos
        )
        command_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        self.create_subscription(
            Twist,
            "/cmd_vel",
            self.cmd_callback,
            command_qos
        )
        self.initial_quaternion = None
        self.relative_quaternion = np.array([0.0, 0.0, 0.0, 1.0])
        self.output_quaternion = self.relative_quaternion.copy()
        self.angular_velocity = np.zeros(3)

        self.command_linear = np.zeros(2)
        self.command_angular = 0.0
        self.last_command_time = -1.0

        self.trunk_position = np.zeros(2)
        self.linear_velocity_world = np.zeros(2)

        self.previous_world_scan = None
        self.previous_scan_time = None
        self.previous_yaw = 0.0

        self.stationary_since = None
        self.held_quaternion = None

        self.create_timer(0.01, self.publish)

    def now_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def active_command(self):
        if self.last_command_time < 0.0:
            return np.zeros(2), 0.0
        return self.command_linear.copy(), self.command_angular

    def cmd_callback(self, msg):
        values = np.array([
            msg.linear.x,
            msg.linear.y,
            msg.angular.z
        ], dtype=np.float64)

        if not np.isfinite(values).all():
            return

        self.command_linear[:] = values[:2]
        self.command_angular = float(values[2])
        self.last_command_time = self.now_seconds()

    def imu_callback(self, msg):
        q = quaternion_normalize(np.array([
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w
        ], dtype=np.float64))

        angular = np.array([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z
        ], dtype=np.float64)

        if not np.isfinite(q).all() or not np.isfinite(angular).all():
            return

        if self.initial_quaternion is None:
            self.initial_quaternion = q.copy()

        relative = quaternion_multiply(
            quaternion_conjugate(self.initial_quaternion),
            q
        )

        self.relative_quaternion = quaternion_normalize(relative)
        self.angular_velocity = angular

    def scan_points(self, msg):
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        angles = (
            float(msg.angle_min)
            + np.arange(ranges.size, dtype=np.float64)
            * float(msg.angle_increment)
        )

        valid = (
            np.isfinite(ranges)
            & (ranges > max(float(msg.range_min), 0.15))
            & (ranges < min(float(msg.range_max), 12.0))
        )

        ranges = ranges[valid]
        angles = angles[valid]

        if ranges.size < 80:
            return None

        points = np.column_stack((
            ranges * np.cos(angles),
            ranges * np.sin(angles)
        ))

        return points[::2]

    def scan_callback(self, msg):
        if self.initial_quaternion is None:
            return

        points = self.scan_points(msg)
        if points is None:
            return

        scan_time = stamp_seconds(msg.header.stamp)
        yaw = quaternion_yaw(self.relative_quaternion)
        current_rotated = points @ rotation(yaw).T

        if self.previous_world_scan is None:
            scan_position = (
                self.trunk_position
                + rotation(yaw) @ SCAN_OFFSET
            )
            self.previous_world_scan = current_rotated + scan_position
            self.previous_scan_time = scan_time
            self.previous_yaw = yaw
            return

        dt = scan_time - self.previous_scan_time

        if not np.isfinite(dt) or dt <= 0.01 or dt > 2.0:
            scan_position = (
                self.trunk_position
                + rotation(yaw) @ SCAN_OFFSET
            )
            self.previous_world_scan = current_rotated + scan_position
            self.previous_scan_time = scan_time
            self.previous_yaw = yaw
            return

        command_linear, command_angular = self.active_command()
        has_command = self.last_command_time >= 0.0

        yaw_change = math.atan2(
            math.sin(yaw - self.previous_yaw),
            math.cos(yaw - self.previous_yaw)
        )
        midpoint_yaw = self.previous_yaw + 0.5 * yaw_change

        predicted_trunk = (
            self.trunk_position
            + rotation(midpoint_yaw)
            @ (0.93 * command_linear)
            * dt
        )
        predicted_scan = (
            predicted_trunk
            + rotation(yaw) @ SCAN_OFFSET
        )

        linear_command_size = float(
            np.linalg.norm(command_linear)
        )

        if has_command and linear_command_size < 0.025:
            candidate_trunk = self.trunk_position.copy()
        else:
            matched_scan, quality = self.match_translation(
                self.previous_world_scan,
                current_rotated,
                predicted_scan
            )

            raw_candidate = (
                matched_scan
                - rotation(yaw) @ SCAN_OFFSET
            )
            raw_displacement = (
                raw_candidate - self.trunk_position
            )
            maximum_displacement = max(0.08, 0.45 * dt)

            valid_match = (
                np.isfinite(raw_candidate).all()
                and np.linalg.norm(raw_displacement)
                <= maximum_displacement
                and quality <= 0.22
            )

            if has_command:
                if valid_match:
                    candidate_trunk = (
                        0.15 * raw_candidate
                        + 0.85 * predicted_trunk
                    )
                else:
                    candidate_trunk = predicted_trunk
            else:
                if valid_match:
                    displacement = 0.70 * raw_displacement

                    if (
                        np.linalg.norm(displacement) < 0.020
                        and np.linalg.norm(
                            self.angular_velocity
                        ) < 0.04
                    ):
                        displacement[:] = 0.0

                    candidate_trunk = (
                        self.trunk_position
                        + displacement
                    )
                else:
                    candidate_trunk = (
                        self.trunk_position.copy()
                    )

        accepted_scan = (
            candidate_trunk
            + rotation(yaw) @ SCAN_OFFSET
        )

        velocity = (
            candidate_trunk - self.trunk_position
        ) / dt

        if np.isfinite(velocity).all():
            self.linear_velocity_world = (
                0.65 * self.linear_velocity_world
                + 0.35 * velocity
            )

        self.trunk_position = candidate_trunk
        self.previous_world_scan = current_rotated + accepted_scan
        self.previous_scan_time = scan_time
        self.previous_yaw = yaw

    def match_translation(
        self,
        reference,
        current_rotated,
        initial_position
    ):
        tree = cKDTree(reference)
        position = initial_position.copy()
        quality = float("inf")

        for _ in range(12):
            transformed = current_rotated + position
            distances, indices = tree.query(
                transformed,
                k=1,
                workers=1
            )

            valid = np.isfinite(distances) & (distances < 0.40)

            if np.count_nonzero(valid) < 50:
                return initial_position, float("inf")

            selected_distances = distances[valid]
            cutoff = np.percentile(selected_distances, 75.0)
            valid &= distances <= cutoff

            if np.count_nonzero(valid) < 40:
                return initial_position, float("inf")

            differences = (
                reference[indices[valid]]
                - transformed[valid]
            )

            correction = np.median(differences, axis=0)

            if (
                not np.isfinite(correction).all()
                or np.linalg.norm(correction) > 0.18
            ):
                return initial_position, float("inf")

            position += correction
            quality = float(np.median(distances[valid]))

            if np.linalg.norm(correction) < 0.0005:
                break

        return position, quality

    def selected_quaternion(self):
        return self.relative_quaternion

    def publish(self):
        if self.initial_quaternion is None:
            return

        now = self.get_clock().now().to_msg()
        q = quaternion_normalize(self.selected_quaternion())
        yaw = quaternion_yaw(q)

        command_linear, command_angular = self.active_command()
        stationary = (
            np.linalg.norm(command_linear) < 0.025
            and abs(command_angular) < 0.025
        )

        if stationary:
            body_velocity = np.zeros(2)
            angular_z = 0.0
        else:
            body_velocity = (
                rotation(-yaw) @ self.linear_velocity_world
            )
            angular_z = float(self.angular_velocity[2])

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "trunk"

        odom.pose.pose.position.x = float(self.trunk_position[0])
        odom.pose.pose.position.y = float(self.trunk_position[1])
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.x = float(q[0])
        odom.pose.pose.orientation.y = float(q[1])
        odom.pose.pose.orientation.z = float(q[2])
        odom.pose.pose.orientation.w = float(q[3])

        odom.twist.twist.linear.x = float(body_velocity[0])
        odom.twist.twist.linear.y = float(body_velocity[1])
        odom.twist.twist.angular.z = angular_z

        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[14] = 0.04
        odom.pose.covariance[21] = 0.0025
        odom.pose.covariance[28] = 0.0025
        odom.pose.covariance[35] = 0.0025

        transform = TransformStamped()
        transform.header.stamp = now
        transform.header.frame_id = "odom"
        transform.child_frame_id = "trunk"

        transform.transform.translation.x = float(
            self.trunk_position[0]
        )
        transform.transform.translation.y = float(
            self.trunk_position[1]
        )
        transform.transform.translation.z = 0.0

        transform.transform.rotation.x = float(q[0])
        transform.transform.rotation.y = float(q[1])
        transform.transform.rotation.z = float(q[2])
        transform.transform.rotation.w = float(q[3])

        self.odom_publisher.publish(odom)
        self.tf_broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    node = OdometryNode()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
