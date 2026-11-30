#include <laser_scan_matcher/laser_scan_matcher_imu_gps.h>

namespace scan_tools
{
    LaserScanMatcher::LaserScanMatcher() : private_nh_("~"), initialized_(false), gps_valid_(false)
    {
        private_nh_.param("odom_topic", odom_topic_, std::string("odom_imu_gps"));
        private_nh_.param("publish_odom", publish_odom_, true);
        private_nh_.param("publish_tf", publish_tf_, true);
        private_nh_.param("base_frame", base_frame_, std::string("base_link1"));
        private_nh_.param("odom_frame", odom_frame_, std::string("odom1"));
        private_nh_.param("map_frame", map_frame_, std::string("map"));
        private_nh_.param("laser_frame", laser_frame_, std::string("laser1"));
        private_nh_.param("kf_dist_linear", kf_dist_linear_, 0.10);
        private_nh_.param("kf_dist_angular", kf_dist_angular_, 10.0 * (M_PI / 180.0));
        private_nh_.param("infinite_scan_threshold", infinite_scan_threshold_, 0.8);
        private_nh_.param("max_angular_correction_deg", input_.max_angular_correction_deg, 45.0);
        private_nh_.param("max_linear_correction", input_.max_linear_correction, 1.0);
        private_nh_.param("max_iterations", input_.max_iterations, 10);
        private_nh_.param("epsilon_xy", input_.epsilon_xy, 0.000001);
        private_nh_.param("epsilon_theta", input_.epsilon_theta, 0.000001);
        private_nh_.param("max_correspondence_dist", input_.max_correspondence_dist, 0.3);
        private_nh_.param("sigma", input_.sigma, 0.010);
        private_nh_.param("use_corr_tricks", input_.use_corr_tricks, 1);
        private_nh_.param("restart", input_.restart, 0);
        private_nh_.param("restart_threshold_mean_error", input_.restart_threshold_mean_error, 0.01);
        private_nh_.param("restart_dt", input_.restart_dt, 1.0);
        private_nh_.param("restart_dtheta", input_.restart_dtheta, 0.1);
        private_nh_.param("clustering_threshold", input_.clustering_threshold, 0.25);
        private_nh_.param("orientation_neighbourhood", input_.orientation_neighbourhood, 20);
        private_nh_.param("use_point_to_line_distance", input_.use_point_to_line_distance, 1);
        private_nh_.param("do_alpha_test", input_.do_alpha_test, 0);
        private_nh_.param("do_alpha_test_thresholdDeg", input_.do_alpha_test_thresholdDeg, 20.0);
        private_nh_.param("outliers_maxPerc", input_.outliers_maxPerc, 0.9);
        private_nh_.param("outliers_adaptive_order", input_.outliers_adaptive_order, 0.7);
        private_nh_.param("outliers_adaptive_mult", input_.outliers_adaptive_mult, 2.0);
        private_nh_.param("do_visibility_test", input_.do_visibility_test, 0);
        private_nh_.param("outliers_remove_doubles", input_.outliers_remove_doubles, 1);
        private_nh_.param("do_compute_covariance", input_.do_compute_covariance, 0);
        private_nh_.param("debug_verify_tricks", input_.debug_verify_tricks, 0);
        private_nh_.param("use_ml_weights", input_.use_ml_weights, 0);
        private_nh_.param("use_sigma_weights", input_.use_sigma_weights, 0);
        publish_odom_ = publish_odom_ && !odom_topic_.empty();
        kf_dist_linear_sq_ = kf_dist_linear_ * kf_dist_linear_;
        f2b_.setIdentity();
        prev_f2b_.setIdentity();
        f2b_kf_.setIdentity();
        input_.laser[0] = 0.0;
        input_.laser[1] = 0.0;
        input_.laser[2] = 0.0;
        imu_orientation_.setValue(0.0, 0.0, 0.0, 1.0);
        output_.cov_x_m = 0;
        output_.dx_dy1_m = 0;
        output_.dx_dy2_m = 0;
        scan_filter_sub_ = nh_.subscribe("scan", 1, &LaserScanMatcher::scanCallback, this);
        imu_sub_ = nh_.subscribe("/mavros/imu/data", 10, &LaserScanMatcher::imu_pose_callback, this);
        gps_sub_ = nh_.subscribe("/gps_local", 10, &LaserScanMatcher::gpsCallback, this);
        tf_ = boost::make_shared<tf::TransformListener>();
        if (publish_tf_)
        {
            tfB_ = boost::make_shared<tf::TransformBroadcaster>();
        }
        if (publish_odom_)
        {
            odom_publisher_ = nh_.advertise<nav_msgs::Odometry>(odom_topic_, 10);
        }
        mode_sub_ = nh_.subscribe("switch_localization", 10, &LaserScanMatcher::modeCallback, this);
        mode_res_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("response_mode_info", 10);
    }

    LaserScanMatcher::~LaserScanMatcher() {}

    void LaserScanMatcher::createCache(const sensor_msgs::LaserScan::ConstPtr &scan_msg)
    {
        a_cos_.clear();
        a_sin_.clear();
        for (unsigned int i = 0; i < scan_msg->ranges.size(); ++i)
        {
            double angle = scan_msg->angle_min + i * scan_msg->angle_increment;
            a_cos_.push_back(cos(angle));
            a_sin_.push_back(sin(angle));
        }
        input_.min_reading = scan_msg->range_min;
        input_.max_reading = scan_msg->range_max;
    }

    void LaserScanMatcher::scanCallback(const sensor_msgs::LaserScan::ConstPtr &scan_msg)
    {
        if (!initialized_)
        {
            createCache(scan_msg);
            if (!getBaseToLaserTf(scan_msg->header.frame_id.empty() ? laser_frame_ : scan_msg->header.frame_id))
            {
                return;
            }
            laserScanToLDP(scan_msg, prev_ldp_scan_);
            last_icp_time_ = scan_msg->header.stamp;
            initialized_ = true;
        }

        unsigned int n = scan_msg->ranges.size();
        unsigned int invalid_count = 0;
        for (unsigned int i = 0; i < n; ++i)
        {
            double r = scan_msg->ranges[i];
            if (std::isinf(r) || r < scan_msg->range_min || r > scan_msg->range_max)
            {
                invalid_count++;
            }
        }
        double invalid_ratio = n > 0 ? static_cast<double>(invalid_count) / n : 1.0;

        if (invalid_ratio >= infinite_scan_threshold_ && gps_valid_)
        {
            tf::Transform gps_tf;
            gps_tf.setOrigin(tf::Vector3(latest_gps_pose_.position.x, latest_gps_pose_.position.y, latest_gps_pose_.position.z));
            // GPS gives position only; heading comes from the IMU yaw.
            tf::Quaternion q;
            q.setRPY(0.0, 0.0, tf::getYaw(imu_orientation_));
            gps_tf.setRotation(q);

            f2b_ = gps_tf;
            f2b_kf_ = gps_tf;
            prev_f2b_ = gps_tf;

            if (publish_odom_)
            {
                nav_msgs::Odometry odom_msg;
                odom_msg.header.stamp = scan_msg->header.stamp;
                odom_msg.header.frame_id = odom_frame_;
                odom_msg.child_frame_id = base_frame_;
                odom_msg.pose.pose.position.x = f2b_.getOrigin().x();
                odom_msg.pose.pose.position.y = f2b_.getOrigin().y();
                odom_msg.pose.pose.position.z = f2b_.getOrigin().z();
                odom_msg.pose.pose.orientation.x = f2b_.getRotation().x();
                odom_msg.pose.pose.orientation.y = f2b_.getRotation().y();
                odom_msg.pose.pose.orientation.z = f2b_.getRotation().z();
                odom_msg.pose.pose.orientation.w = f2b_.getRotation().w();
                odom_msg.twist.twist.linear.x = 0.0;
                odom_msg.twist.twist.linear.y = 0.0;
                odom_msg.twist.twist.angular.z = 0.0;
                odom_publisher_.publish(odom_msg);
            }

            if (publish_tf_)
            {
                geometry_msgs::TransformStamped tf_msg;
                tf_msg.transform.translation.x = f2b_.getOrigin().x();
                tf_msg.transform.translation.y = f2b_.getOrigin().y();
                tf_msg.transform.translation.z = f2b_.getOrigin().z();
                tf_msg.transform.rotation.x = f2b_.getRotation().x();
                tf_msg.transform.rotation.y = f2b_.getRotation().y();
                tf_msg.transform.rotation.z = f2b_.getRotation().z();
                tf_msg.transform.rotation.w = f2b_.getRotation().w();
                tf_msg.header.stamp = scan_msg->header.stamp;
                tf_msg.header.frame_id = odom_frame_;
                tf_msg.child_frame_id = base_frame_;
                tfB_->sendTransform(tf_msg);
            }

            ROS_INFO_THROTTLE(2.0, "%.0f%% of beams invalid: using GPS position", invalid_ratio * 100.0);
            ld_free(prev_ldp_scan_);
            laserScanToLDP(scan_msg, prev_ldp_scan_);
            last_icp_time_ = scan_msg->header.stamp;
        }
        else
        {
            LDP curr_ldp_scan;
            laserScanToLDP(scan_msg, curr_ldp_scan);
            processScan(curr_ldp_scan, scan_msg->header.stamp);
        }
    }

    bool LaserScanMatcher::getBaseToLaserTf(const std::string &frame_id)
    {
        // Look up the static base -> laser transform. If no TF is available after
        // several attempts, assume the laser sits at the base origin (identity).
        static int failed_attempts = 0;
        tf::StampedTransform base_to_laser_tf;
        try
        {
            tf_->waitForTransform(base_frame_, frame_id, ros::Time(0), ros::Duration(1.0));
            tf_->lookupTransform(base_frame_, frame_id, ros::Time(0), base_to_laser_tf);
        }
        catch (const tf::TransformException &ex)
        {
            if (++failed_attempts < 10)
            {
                ROS_WARN("Could not get transform %s -> %s (%s); retrying", base_frame_.c_str(), frame_id.c_str(), ex.what());
                return false;
            }
            ROS_WARN("No transform %s -> %s after %d attempts; assuming the laser is at the base origin.",
                     base_frame_.c_str(), frame_id.c_str(), failed_attempts);
            base_to_laser_.setIdentity();
            laser_to_base_.setIdentity();
            return true;
        }

        base_to_laser_ = base_to_laser_tf;
        laser_to_base_ = base_to_laser_.inverse();
        ROS_INFO("Using transform %s -> %s", base_frame_.c_str(), frame_id.c_str());
        return true;
    }

    bool LaserScanMatcher::processScan(LDP &curr_ldp_scan, const ros::Time &time)
    {
        prev_ldp_scan_->odometry[0] = 0.0;
        prev_ldp_scan_->odometry[1] = 0.0;
        prev_ldp_scan_->odometry[2] = 0.0;
        prev_ldp_scan_->estimate[0] = 0.0;
        prev_ldp_scan_->estimate[1] = 0.0;
        prev_ldp_scan_->estimate[2] = 0.0;
        prev_ldp_scan_->true_pose[0] = 0.0;
        prev_ldp_scan_->true_pose[1] = 0.0;
        prev_ldp_scan_->true_pose[2] = 0.0;
        input_.laser_ref = prev_ldp_scan_;
        input_.laser_sens = curr_ldp_scan;
        tf::Transform pr_ch_l;
        double dt = (time - last_icp_time_).toSec();
        tf::Transform pr_ch;
        createTfFromXYTheta(0.0, 0.0, 0.0, pr_ch);
        // Use the current IMU yaw as the rotation prior: the yaw change since the
        // last keyframe becomes part of the initial guess handed to CSM.
        {
            tf::Quaternion imu_yaw;
            imu_yaw.setRPY(0.0, 0.0, tf::getYaw(imu_orientation_));
            f2b_.setRotation(imu_yaw);
        }
        pr_ch = pr_ch * (f2b_ * f2b_kf_.inverse());
        pr_ch_l = laser_to_base_ * f2b_.inverse() * pr_ch * f2b_ * base_to_laser_;
        input_.first_guess[0] = pr_ch_l.getOrigin().getX();
        input_.first_guess[1] = pr_ch_l.getOrigin().getY();
        input_.first_guess[2] = tf::getYaw(pr_ch_l.getRotation());
        if (output_.cov_x_m)
        {
            gsl_matrix_free(output_.cov_x_m);
            output_.cov_x_m = 0;
        }
        if (output_.dx_dy1_m)
        {
            gsl_matrix_free(output_.dx_dy1_m);
            output_.dx_dy1_m = 0;
        }
        if (output_.dx_dy2_m)
        {
            gsl_matrix_free(output_.dx_dy2_m);
            output_.dx_dy2_m = 0;
        }
        sm_icp(&input_, &output_);
        tf::Transform corr_ch;
        if (output_.valid)
        {
            tf::Transform corr_ch_l;
            createTfFromXYTheta(output_.x[0], output_.x[1], output_.x[2], corr_ch_l);
            corr_ch = base_to_laser_ * corr_ch_l * laser_to_base_;
            tf::Transform position_only;
            position_only.setOrigin(corr_ch.getOrigin());
            position_only.setRotation(tf::Quaternion(0.0, 0.0, 0.0, 1.0));
            f2b_ = f2b_kf_ * position_only;
            tf::Quaternion yaw_only;
            yaw_only.setRPY(0.0, 0.0, tf::getYaw(imu_orientation_));
            f2b_.setRotation(yaw_only);
        }
        else
        {
            corr_ch.setIdentity();
            ROS_WARN_THROTTLE(1.0, "Error in scan matching");
            ld_free(curr_ldp_scan);
            return false;
        }
        if (publish_odom_)
        {
            nav_msgs::Odometry odom_msg;
            odom_msg.header.stamp = time;
            odom_msg.header.frame_id = odom_frame_;
            odom_msg.child_frame_id = base_frame_;
            odom_msg.pose.pose.position.x = f2b_.getOrigin().x();
            odom_msg.pose.pose.position.y = f2b_.getOrigin().y();
            odom_msg.pose.pose.position.z = f2b_.getOrigin().z();
            odom_msg.pose.pose.orientation.x = f2b_.getRotation().x();
            odom_msg.pose.pose.orientation.y = f2b_.getRotation().y();
            odom_msg.pose.pose.orientation.z = f2b_.getRotation().z();
            odom_msg.pose.pose.orientation.w = f2b_.getRotation().w();
            auto pose_difference = prev_f2b_.inverse() * f2b_;
            if (dt > 0.0)
            {
                odom_msg.twist.twist.linear.x = pose_difference.getOrigin().getX() / dt;
                odom_msg.twist.twist.linear.y = pose_difference.getOrigin().getY() / dt;
                odom_msg.twist.twist.angular.z = tf::getYaw(pose_difference.getRotation()) / dt;
            }
            prev_f2b_ = f2b_;
            odom_publisher_.publish(odom_msg);
        }
        if (publish_tf_)
        {
            geometry_msgs::TransformStamped tf_msg;
            tf_msg.transform.translation.x = f2b_.getOrigin().x();
            tf_msg.transform.translation.y = f2b_.getOrigin().y();
            tf_msg.transform.translation.z = f2b_.getOrigin().z();
            tf_msg.transform.rotation.x = f2b_.getRotation().x();
            tf_msg.transform.rotation.y = f2b_.getRotation().y();
            tf_msg.transform.rotation.z = f2b_.getRotation().z();
            tf_msg.transform.rotation.w = f2b_.getRotation().w();
            tf_msg.header.stamp = time;
            tf_msg.header.frame_id = odom_frame_;
            tf_msg.child_frame_id = base_frame_;
            tfB_->sendTransform(tf_msg);
        }
        if (newKeyframeNeeded(corr_ch))
        {
            ld_free(prev_ldp_scan_);
            prev_ldp_scan_ = curr_ldp_scan;
            f2b_kf_ = f2b_;
        }
        else
        {
            ld_free(curr_ldp_scan);
        }
        last_icp_time_ = time;
        return true;
    }

    bool LaserScanMatcher::newKeyframeNeeded(const tf::Transform &d)
    {
        if (fabs(tf::getYaw(d.getRotation())) > kf_dist_angular_)
            return true;
        double x = d.getOrigin().getX();
        double y = d.getOrigin().getY();
        if (x * x + y * y > kf_dist_linear_sq_)
            return true;
        return false;
    }

    void LaserScanMatcher::laserScanToLDP(const sensor_msgs::LaserScan::ConstPtr &scan, LDP &ldp)
    {
        unsigned int n = scan->ranges.size();
        ldp = ld_alloc_new(n);
        for (unsigned int i = 0; i < n; i++)
        {
            double r = scan->ranges[i];
            if ((r > scan->range_min) && (r < scan->range_max))
            {
                ldp->valid[i] = 1;
                ldp->readings[i] = r;
            }
            else
            {
                ldp->valid[i] = 0;
                ldp->readings[i] = -1;
            }
            ldp->theta[i] = scan->angle_min + i * scan->angle_increment;
            ldp->cluster[i] = -1;
        }
        ldp->min_theta = ldp->theta[0];
        ldp->max_theta = ldp->theta[n - 1];
        ldp->odometry[0] = 0.0;
        ldp->odometry[1] = 0.0;
        ldp->odometry[2] = 0.0;
        ldp->true_pose[0] = 0.0;
        ldp->true_pose[1] = 0.0;
        ldp->true_pose[2] = 0.0;
    }

    void LaserScanMatcher::createTfFromXYTheta(double x, double y, double theta, tf::Transform &t)
    {
        t.setOrigin(tf::Vector3(x, y, 0.0));
        tf::Quaternion q;
        q.setRPY(0.0, 0.0, theta);
        t.setRotation(q);
    }

    void LaserScanMatcher::extractTransformValues(const tf::Transform &t, double &x, double &y, double &yaw)
    {
        x = t.getOrigin().x();
        y = t.getOrigin().y();
        yaw = tf::getYaw(t.getRotation());
    }

    void LaserScanMatcher::imu_pose_callback(const sensor_msgs::Imu::ConstPtr &msg)
    {
        imu_orientation_.setX(msg->orientation.x);
        imu_orientation_.setY(msg->orientation.y);
        imu_orientation_.setZ(msg->orientation.z);
        imu_orientation_.setW(msg->orientation.w);
    }

    void LaserScanMatcher::gpsCallback(const geometry_msgs::Pose::ConstPtr &msg)
    {
        latest_gps_pose_ = *msg;
        gps_valid_ = true;
    }

    void LaserScanMatcher::modeCallback(const std_msgs::Float32MultiArray::ConstPtr &msg)
    {
        if (msg->data.size() < 4)
        {
            return;
        }
        double x = msg->data[0];
        double y = msg->data[1];
        double yaw = msg->data[2] * M_PI / 180.0;
        update_msg_.publish_tf = msg->data[3] > 0.5;
        createTfFromXYTheta(x, y, yaw, f2b_kf_update_);
        extractTransformValues(f2b_kf_update_, x, y, yaw);
    }

    void LaserScanMatcher::delay(int seconds)
    {
        ros::Duration(seconds).sleep();
    }
} // namespace scan_tools

int main(int argc, char **argv)
{
    ros::init(argc, argv, "laser_scan_matcher");
    scan_tools::LaserScanMatcher node;
    ros::spin();
    return 0;
}