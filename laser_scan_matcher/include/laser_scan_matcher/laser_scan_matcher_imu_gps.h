#pragma once
#include <cmath>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/Int32.h>
#include <string>
#include <tf/transform_broadcaster.h>
#include <tf/transform_listener.h>
#include <vector>

// CSM defines min/max macros that break the C++ standard library headers, so it is
// included last and the macros are removed afterwards.
#include <csm/csm_all.h>
#undef min
#undef max

namespace scan_tools
{
    class LaserScanMatcher
    {
    public:
        LaserScanMatcher();
        ~LaserScanMatcher();

    private:
        ros::NodeHandle nh_;
        ros::NodeHandle private_nh_;
        ros::Subscriber scan_filter_sub_;
        ros::Subscriber mode_sub_;
        ros::Subscriber imu_sub_;
        ros::Subscriber gps_sub_;
        ros::Publisher odom_publisher_;
        ros::Publisher mode_res_pub_;
        boost::shared_ptr<tf::TransformBroadcaster> tfB_;
        boost::shared_ptr<tf::TransformListener> tf_;
        std::string map_frame_;
        std::string base_frame_;
        std::string odom_frame_;
        std::string laser_frame_;
        double kf_dist_linear_;
        double kf_dist_angular_;
        double kf_dist_linear_sq_;
        double infinite_scan_threshold_;
        std::string odom_topic_;
        bool publish_tf_;
        bool publish_odom_;
        sm_params input_;
        sm_result output_;
        tf::Transform f2b_;
        tf::Transform prev_f2b_;
        tf::Transform f2b_kf_;
        tf::Transform base_to_laser_;
        tf::Transform laser_to_base_;
        tf::Transform f2b_kf_update_;
        bool initialized_;
        bool gps_valid_;
        ros::Time last_icp_time_;
        tf::Quaternion imu_orientation_;
        std::vector<double> a_cos_;
        std::vector<double> a_sin_;
        LDP prev_ldp_scan_;
        geometry_msgs::Pose latest_gps_pose_;
        struct UpdateMsg
        {
            bool publish_tf;
            float x, y, yaw;
        } update_msg_;
        struct ResponseMsg
        {
            float x, y, yaw;
        } res_msg_;
        void createCache(const sensor_msgs::LaserScan::ConstPtr &scan_msg);
        void scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan_msg);
        bool getBaseToLaserTf(const std::string &frame_id);
        bool processScan(LDP &curr_ldp_scan, const ros::Time &time);
        bool newKeyframeNeeded(const tf::Transform &d);
        void laserScanToLDP(const sensor_msgs::LaserScan::ConstPtr &scan, LDP &ldp);
        void createTfFromXYTheta(double x, double y, double theta, tf::Transform &t);
        void extractTransformValues(const tf::Transform &t, double &x, double &y, double &yaw);
        void imu_pose_callback(const sensor_msgs::Imu::ConstPtr &msg);
        void gpsCallback(const geometry_msgs::Pose::ConstPtr &msg);
        void modeCallback(const std_msgs::Float32MultiArray::ConstPtr &msg);
        void delay(int seconds);
    };
} 
