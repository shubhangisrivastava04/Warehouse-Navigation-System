#!/usr/bin/env python3
"""
Simulated Robot
===============
Simulates a differential-drive robot that:
  - Listens to /cmd_vel (geometry_msgs/Twist)
  - Updates pose using simple kinematics
  - Publishes /odom (nav_msgs/Odometry)
  - Publishes the odom → base_link TF transform
  - Publishes /robot_pose_marker for RViz visualisation

This replaces a real robot or a heavy physics simulator,
making the project runnable on any machine without Gazebo.

Parameters (ROS2 params):
  start_x   (float, default 1.0)
  start_y   (float, default 1.0)
  start_yaw (float, default 0.0)
  dt        (float, default 0.05)  simulation timestep in seconds
"""

import rclpy
from rclpy.node import Node

import math

from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class SimulatedRobot(Node):

    def __init__(self):
        super().__init__('simulated_robot')

        # Parameters
        self.declare_parameter('start_x',   1.0)
        self.declare_parameter('start_y',   1.0)
        self.declare_parameter('start_yaw', 0.0)
        self.declare_parameter('dt',        0.05)

        self.x   = self.get_parameter('start_x').value
        self.y   = self.get_parameter('start_y').value
        self.yaw = self.get_parameter('start_yaw').value
        self.dt  = self.get_parameter('dt').value

        self.vx  = 0.0
        self.wz  = 0.0

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Publishers
        self.odom_pub   = self.create_publisher(Odometry, '/odom',          10)
        self.marker_pub = self.create_publisher(Marker,   '/robot_marker',  10)

        # Subscriber
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)

        # Simulation timer
        self.create_timer(self.dt, self.update)

        self.get_logger().info(
            f'🤖 Simulated robot spawned at '
            f'({self.x:.2f}, {self.y:.2f}, yaw={math.degrees(self.yaw):.1f}°)'
        )

    def cmd_cb(self, msg: Twist):
        self.vx = msg.linear.x
        self.wz = msg.angular.z

    def update(self):
        dt = self.dt

        # Differential-drive kinematics
        self.yaw += self.wz * dt
        self.x   += self.vx * math.cos(self.yaw) * dt
        self.y   += self.vx * math.sin(self.yaw) * dt

        now = self.get_clock().now().to_msg()
        q   = yaw_to_quat(self.yaw)

        # --- Odometry message ---
        odom = Odometry()
        odom.header.stamp    = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id  = 'base_link'
        odom.pose.pose.position.x  = self.x
        odom.pose.pose.position.y  = self.y
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x  = self.vx
        odom.twist.twist.angular.z = self.wz
        self.odom_pub.publish(odom)

        # --- TF: odom → base_link ---
        tf = TransformStamped()
        tf.header.stamp            = now
        tf.header.frame_id         = 'odom'
        tf.child_frame_id          = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.translation.z = 0.0
        tf.transform.rotation      = q
        self.tf_broadcaster.sendTransform(tf)

        # --- TF: map → odom (static identity for this sim) ---
        map_tf = TransformStamped()
        map_tf.header.stamp            = now
        map_tf.header.frame_id         = 'map'
        map_tf.child_frame_id          = 'odom'
        map_tf.transform.rotation.w    = 1.0
        self.tf_broadcaster.sendTransform(map_tf)

        # --- Robot marker for RViz ---
        m = Marker()
        m.header.stamp    = now
        m.header.frame_id = 'map'
        m.ns   = 'robot'
        m.id   = 0
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.position.x  = self.x
        m.pose.position.y  = self.y
        m.pose.position.z  = 0.0
        m.pose.orientation.w = 1.0
        m.scale.x = 0.4
        m.scale.y = 0.4
        m.scale.z = 0.1
        m.color.a = 1.0
        m.color.r = 1.0
        m.color.g = 0.3
        m.color.b = 0.0
        self.marker_pub.publish(m)

        # Direction indicator
        m2 = Marker()
        m2.header.stamp    = now
        m2.header.frame_id = 'map'
        m2.ns   = 'robot'
        m2.id   = 1
        m2.type = Marker.CUBE
        m2.action = Marker.ADD
        m2.pose.position.x  = self.x + 0.25 * math.cos(self.yaw)
        m2.pose.position.y  = self.y + 0.25 * math.sin(self.yaw)
        m2.pose.position.z  = 0.0
        m2.pose.orientation = q
        m2.scale.x = 0.2
        m2.scale.y = 0.1
        m2.scale.z = 0.1
        m2.color.a = 1.0
        m2.color.r = 1.0
        m2.color.g = 1.0
        m2.color.b = 0.0
        self.marker_pub.publish(m2)


def main(args=None):
    rclpy.init(args=args)
    node = SimulatedRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
