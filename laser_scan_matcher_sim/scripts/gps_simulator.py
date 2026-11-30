#!/usr/bin/env python3
"""Simulated local GPS for laser_scan_matcher_imu_gps.

Converts the Gazebo ground-truth pose into a local Cartesian position, relative to where the
robot started, adds Gaussian noise and publishes it as geometry_msgs/Pose on /gps_local
(the message type the scan matcher expects). Orientation is left as identity: a GPS only
measures position, and the scan matcher takes heading from the IMU.

Parameters (private):
  ~rate          [Hz] output rate (default 5.0)
  ~noise_stddev  [m]  horizontal noise, per axis (default 0.05, roughly RTK-float quality)
  ~dropout       [bool] if true, only publish while the robot is outside the building
                 (x > ~indoor_max_x), like a receiver that has no fix indoors (default false)
  ~indoor_max_x  [m]  east wall of the building in world coordinates (default 5.0)
"""
import math
import random

import rospy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion


class GpsSimulator:
    def __init__(self):
        self.noise = rospy.get_param("~noise_stddev", 0.05)
        self.dropout = rospy.get_param("~dropout", False)
        self.indoor_max_x = rospy.get_param("~indoor_max_x", 5.0)
        rate = rospy.get_param("~rate", 5.0)
        self.origin = None  # (x, y, z, yaw) of the robot at start, in the world frame
        self.latest = None
        self.pub = rospy.Publisher("gps_local", Pose, queue_size=10)
        rospy.Subscriber("ground_truth/odom", Odometry, self.odom_cb, queue_size=1)
        rospy.Timer(rospy.Duration(1.0 / rate), self.publish)

    def odom_cb(self, msg):
        p = msg.pose.pose
        if self.origin is None:
            q = p.orientation
            yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
            self.origin = (p.position.x, p.position.y, p.position.z, yaw)
            rospy.loginfo("gps_simulator: local origin at (%.2f, %.2f), yaw %.1f deg",
                          self.origin[0], self.origin[1], math.degrees(yaw))
        self.latest = p.position

    def publish(self, _event):
        if self.latest is None:
            return
        if self.dropout and self.latest.x <= self.indoor_max_x:
            return
        ox, oy, oz, oyaw = self.origin
        dx, dy = self.latest.x - ox, self.latest.y - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        msg = Pose()
        msg.position.x = c * dx - s * dy + random.gauss(0.0, self.noise)
        msg.position.y = s * dx + c * dy + random.gauss(0.0, self.noise)
        msg.position.z = self.latest.z - oz
        msg.orientation.w = 1.0
        self.pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("gps_simulator")
    GpsSimulator()
    rospy.spin()
