#!/usr/bin/env python3
"""Drive the simulated robot along a fixed route so the scan matcher can be tested hands-free.

The route tours both indoor rooms, leaves the building through the east door, drives a loop
in the open field (where the GPS fallback should take over) and comes back inside.

Waypoints are in the Gazebo world frame and the controller uses the ground-truth pose, so this
is a simulation-only helper. Publishes geometry_msgs/Twist on /cmd_vel.

Parameters (private):
  ~linear_speed   [m/s]   cruise speed (default 0.35)
  ~angular_speed  [rad/s] max turn rate (default 0.8)
  ~tolerance      [m]     waypoint reached radius (default 0.25)
  ~loop           [bool]  repeat the route forever (default false)
  ~start_delay    [s]     wait before moving, so every node is up (default 5.0)
"""
import math

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

ROUTE = [
    # west room
    (-1.5, -2.0), (-4.0, -2.0), (-4.0, 2.2), (-1.5, 2.2), (-1.0, 0.0),
    # east room
    (2.5, 0.0), (3.0, -1.0), (3.8, 0.0),
    # out of the door into the open field, loop, and back
    (9.0, 0.0), (20.0, 0.0), (22.0, 2.5), (20.0, 5.0), (18.0, 2.5), (20.0, 0.0),
    (9.0, 0.0), (3.8, 0.0),
    # back to the start
    (-1.0, 0.0), (-3.0, 0.0),
]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class AutoDrive:
    def __init__(self):
        self.v_max = rospy.get_param("~linear_speed", 0.35)
        self.w_max = rospy.get_param("~angular_speed", 0.8)
        self.tol = rospy.get_param("~tolerance", 0.25)
        self.loop = rospy.get_param("~loop", False)
        self.start_delay = rospy.get_param("~start_delay", 5.0)
        self.pose = None
        self.idx = 0
        self.cmd_pub = rospy.Publisher("cmd_vel", Twist, queue_size=1)
        rospy.Subscriber("ground_truth/odom", Odometry, self.odom_cb, queue_size=1)

    def odom_cb(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        self.pose = (p.position.x, p.position.y, yaw)

    def step(self):
        cmd = Twist()
        if self.pose is None or self.idx >= len(ROUTE):
            return cmd
        x, y, yaw = self.pose
        gx, gy = ROUTE[self.idx]
        dist = math.hypot(gx - x, gy - y)
        if dist < self.tol:
            rospy.loginfo("Reached waypoint %d/%d (%.1f, %.1f)", self.idx + 1, len(ROUTE), gx, gy)
            self.idx += 1
            if self.idx >= len(ROUTE):
                if self.loop:
                    self.idx = 0
                else:
                    rospy.loginfo("Route finished")
            return cmd
        err = wrap(math.atan2(gy - y, gx - x) - yaw)
        cmd.angular.z = max(-self.w_max, min(self.w_max, 1.5 * err))
        if abs(err) < 0.6:
            cmd.linear.x = min(self.v_max, 0.8 * dist) * math.cos(err)
        return cmd

    def run(self):
        rospy.loginfo("auto_drive: starting in %.1f s", self.start_delay)
        rospy.sleep(self.start_delay)
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            self.cmd_pub.publish(self.step())
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("auto_drive")
    AutoDrive().run()
