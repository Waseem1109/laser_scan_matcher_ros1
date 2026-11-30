#!/usr/bin/env python3
"""Compare scan-matcher odometry against Gazebo ground truth.

Publishes nav_msgs/Path topics for RViz:
  /paths/ground_truth     ground truth, expressed in the odom frame (relative to the start pose)
  /paths/<odom_topic>     one path per odometry topic in ~odom_topics

and logs the position and yaw error of every variant every ~report_period seconds, plus a
summary (final and maximum error) on shutdown.

Parameters (private):
  ~odom_topics    list of nav_msgs/Odometry topics (default [odom, odom_imu, odom_imu_gps])
  ~odom_frame     frame for the paths (default odom)
  ~report_period  [s] (default 5.0)
  ~path_spacing   [m] minimum distance between stored path poses (default 0.05)
"""
import math

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from tf.transformations import euler_from_quaternion, quaternion_from_euler


def yaw_of(q):
    return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Track:
    def __init__(self, name, frame, spacing):
        self.path = Path()
        self.path.header.frame_id = frame
        self.pub = rospy.Publisher("paths/" + name.strip("/").replace("/", "_"), Path, queue_size=1, latch=True)
        self.spacing = spacing
        self.last = None
        self.err = None  # (position error, yaw error)
        self.max_err = 0.0
        self.last_msg = None  # time of the last odometry message

    def add(self, stamp, x, y, yaw):
        if self.last is not None and math.hypot(x - self.last[0], y - self.last[1]) < self.spacing:
            return
        self.last = (x, y)
        ps = PoseStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = self.path.header.frame_id
        ps.pose.position.x = x
        ps.pose.position.y = y
        q = quaternion_from_euler(0.0, 0.0, yaw)
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
        self.path.poses.append(ps)
        self.path.header.stamp = stamp
        self.pub.publish(self.path)


class TrajectoryMonitor:
    def __init__(self):
        self.topics = rospy.get_param("~odom_topics", ["odom", "odom_imu", "odom_imu_gps"])
        frame = rospy.get_param("~odom_frame", "odom")
        spacing = rospy.get_param("~path_spacing", 0.05)
        self.origin = None
        self.gt = None  # ground truth (x, y, yaw) in the odom frame
        self.gt_track = Track("ground_truth", frame, spacing)
        self.tracks = {t: Track(t, frame, spacing) for t in self.topics}
        rospy.Subscriber("ground_truth/odom", Odometry, self.gt_cb, queue_size=10)
        for t in self.topics:
            rospy.Subscriber(t, Odometry, self.odom_cb, callback_args=t, queue_size=10)
        rospy.Timer(rospy.Duration(rospy.get_param("~report_period", 5.0)), self.report)
        rospy.on_shutdown(self.summary)

    def gt_cb(self, msg):
        p = msg.pose.pose
        yaw = yaw_of(p.orientation)
        if self.origin is None:
            self.origin = (p.position.x, p.position.y, yaw)
        ox, oy, oyaw = self.origin
        dx, dy = p.position.x - ox, p.position.y - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        self.gt = (c * dx - s * dy, s * dx + c * dy, wrap(yaw - oyaw))
        self.gt_track.add(msg.header.stamp, *self.gt)

    def odom_cb(self, msg, topic):
        p = msg.pose.pose
        x, y, yaw = p.position.x, p.position.y, yaw_of(p.orientation)
        tr = self.tracks[topic]
        tr.last_msg = rospy.Time.now()
        tr.add(msg.header.stamp, x, y, yaw)
        if self.gt is not None:
            e_pos = math.hypot(x - self.gt[0], y - self.gt[1])
            e_yaw = abs(wrap(yaw - self.gt[2]))
            tr.err = (e_pos, e_yaw)
            tr.max_err = max(tr.max_err, e_pos)

    def lines(self):
        out = []
        for t, tr in self.tracks.items():
            if tr.err is None:
                out.append("  %-14s no data" % t)
            else:
                age = (rospy.Time.now() - tr.last_msg).to_sec()
                stale = "   STALE: no odometry for %.0f s (scan matching failing)" % age if age > 1.0 else ""
                out.append("  %-14s pos err %6.3f m   yaw err %5.1f deg   max pos err %6.3f m%s"
                           % (t, tr.err[0], math.degrees(tr.err[1]), tr.max_err, stale))
        return out

    def report(self, _event):
        if self.gt is None:
            return
        rospy.loginfo("Odometry vs ground truth (robot at %.2f, %.2f):\n%s",
                      self.gt[0], self.gt[1], "\n".join(self.lines()))

    def summary(self):
        print("\nFinal odometry error vs ground truth:\n" + "\n".join(self.lines()))


if __name__ == "__main__":
    rospy.init_node("trajectory_monitor")
    TrajectoryMonitor()
    rospy.spin()
