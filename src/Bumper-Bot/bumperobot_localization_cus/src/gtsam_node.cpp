/**
 * gtsam_node.cpp — PHIÊN BẢN HOÀN CHỈNH (ACADEMIC STANDARD)
 * Tôn trọng Vật lý IMU, sử dụng màng lọc Loop Closure khắt khe.
 * Đánh giá tỷ lệ (Scale) bằng thuật toán Umeyama (evo -as) ở bước hậu xử lý.
 * Đã tích hợp TF Broadcaster chuẩn REP-105 cho Nav2/AMCL.
 * Đã cập nhật: Chống lỗi PointCloud rỗng, Nội suy TF tần số cao,
 * ĐỒNG BỘ THỜI GIAN và RÀNG BUỘC KHÔNG GIAN 2D.
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <cmath>

// GTSAM
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>

// PCL & Laser
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>
#include <laser_geometry/laser_geometry.hpp>
#include <pcl/console/print.h>

using namespace gtsam;
using symbol_shorthand::X;
using symbol_shorthand::V;
using symbol_shorthand::B;

class GtsamLidarFusionNode : public rclcpp::Node {
public:
    GtsamLidarFusionNode() : Node("gtsam_fusion_node") {

        // =========================================================
        // 0. Runtime parameters: control GTSAM role
        // =========================================================
        this->declare_parameter<bool>("use_lidar_factor", true);
        this->declare_parameter<bool>("enable_loop_closure", false);
        this->declare_parameter<bool>("publish_tf", true);

        this->declare_parameter<std::string>("imu_topic", "/imu/out");
        this->declare_parameter<std::string>("odom_topic", "bumperbot_controller/odom");
        this->declare_parameter<std::string>("scan_topic", "/scan");

        this->declare_parameter<double>("keyframe_min_distance", 0.18);
        this->declare_parameter<double>("keyframe_min_heading", 0.12);

        this->declare_parameter<double>("lidar_icp_max_correspondence_distance", 0.30);
        this->declare_parameter<double>("lidar_icp_max_fitness", 0.03);
        this->declare_parameter<double>("lidar_factor_max_translation", 0.25);
        this->declare_parameter<double>("lidar_factor_max_yaw", 0.30);
        this->declare_parameter("lidar_factor_stride", 4);
        this->declare_parameter("lidar_warmup_keyframes", 10);
        this->declare_parameter("lidar_min_points", 80);

        this->declare_parameter("lidar_odom_consistency_translation", 0.07);
        this->declare_parameter("lidar_odom_consistency_yaw", 0.07);

        this->declare_parameter<double>("loop_icp_max_correspondence_distance", 0.25);
        this->declare_parameter<double>("loop_icp_max_fitness", 0.012);
        this->declare_parameter<double>("loop_search_radius", 0.8);
        this->declare_parameter<int>("loop_min_key_gap", 60);

        this->get_parameter("use_lidar_factor", use_lidar_factor_);
        this->get_parameter("enable_loop_closure", enable_loop_closure_);
        this->get_parameter("publish_tf", publish_tf_);

        this->get_parameter("imu_topic", imu_topic_);
        this->get_parameter("odom_topic", odom_topic_);
        this->get_parameter("scan_topic", scan_topic_);

        this->get_parameter("keyframe_min_distance", keyframe_min_distance_);
        this->get_parameter("keyframe_min_heading", keyframe_min_heading_);

        this->get_parameter("lidar_icp_max_correspondence_distance", lidar_icp_max_correspondence_distance_);
        this->get_parameter("lidar_icp_max_fitness", lidar_icp_max_fitness_);
        this->get_parameter("lidar_factor_max_translation", lidar_factor_max_translation_);
        this->get_parameter("lidar_factor_max_yaw", lidar_factor_max_yaw_);
        this->get_parameter("lidar_factor_stride", lidar_factor_stride_);
        this->get_parameter("lidar_warmup_keyframes", lidar_warmup_keyframes_);
        this->get_parameter("lidar_min_points", lidar_min_points_);

        this->get_parameter("lidar_odom_consistency_translation",lidar_odom_consistency_translation_);

        this->get_parameter("lidar_odom_consistency_yaw",lidar_odom_consistency_yaw_);

        this->get_parameter("loop_icp_max_correspondence_distance", loop_icp_max_correspondence_distance_);
        this->get_parameter("loop_icp_max_fitness", loop_icp_max_fitness_);
        this->get_parameter("loop_search_radius", loop_search_radius_);
        this->get_parameter("loop_min_key_gap", loop_min_key_gap_);

        RCLCPP_INFO(
            this->get_logger(),
            "GTSAM role: lidar_factor=%s | loop_closure=%s | publish_tf=%s",
            use_lidar_factor_ ? "true" : "false",
            enable_loop_closure_ ? "true" : "false",
            publish_tf_ ? "true" : "false"
        );    


        // =========================================================
        // 1. Cấu hình IMU Params (Đã nới lỏng integrationCovariance)
        // =========================================================
        auto p = PreintegratedImuMeasurements::Params::MakeSharedU(9.81);
        p->accelerometerCovariance = Eigen::Matrix3d::Identity() * pow(0.05, 2);
        p->gyroscopeCovariance     = Eigen::Matrix3d::Identity() * pow(0.001, 2);
        p->integrationCovariance   = Eigen::Matrix3d::Identity() * 1e-3; 
        
        imu_preintegrator_ = std::make_unique<PreintegratedImuMeasurements>(p, prev_bias_);

        // =========================================================
        // 2. Cấu hình Noise Models (Chuẩn bảo toàn Hình dáng)
        // =========================================================
        odom_noise_  = noiseModel::Diagonal::Sigmas((Vector(6) << 1e-5, 1e-5, 0.05, 0.05, 0.05, 1e-5).finished());

        auto lidar_base_noise = noiseModel::Diagonal::Sigmas(
            (Vector(6) << 
                1.0,   // roll: loose
                1.0,   // pitch: loose
                0.35,  // yaw: moderate, not too strong
                0.50,  // x: weak LiDAR correction
                0.50,  // y: weak LiDAR correction
                1.0    // z: loose
            ).finished());

        lidar_noise_ = noiseModel::Robust::Create(
            noiseModel::mEstimator::Huber::Create(1.345),
            lidar_base_noise);
        
        bias_noise_  = noiseModel::Isotropic::Sigma(6, 1e-2);
        loop_noise_  = noiseModel::Diagonal::Sigmas((Vector(6) << 0.01, 0.01, 0.01, 0.005, 0.005, 0.005).finished());

        // =========================================================
        // 3. Khởi tạo ISAM2 & TF Broadcaster
        // =========================================================
        ISAM2Params parameters;
        parameters.relinearizeThreshold = 0.01;
        parameters.relinearizeSkip      = 1;
        isam_ = std::make_unique<ISAM2>(parameters);

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this); 

        // Subscriptions & Publishers
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            imu_topic_, 10,
            std::bind(&GtsamLidarFusionNode::imuCallback, this, std::placeholders::_1));

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            odom_topic_, 10,
            std::bind(&GtsamLidarFusionNode::odomCallback, this, std::placeholders::_1));

        if (use_lidar_factor_ || enable_loop_closure_) {
            scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
                scan_topic_, 10,
                std::bind(&GtsamLidarFusionNode::scanCallback, this, std::placeholders::_1));

            RCLCPP_INFO(this->get_logger(), "GTSAM scan subscription enabled: %s", scan_topic_.c_str());
        } else {
            RCLCPP_WARN(this->get_logger(), "GTSAM scan subscription disabled.");
        }

        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odometry/filtered", 10);

        RCLCPP_INFO(this->get_logger(), "Node GTSAM Final Academic Version Da Kich Hoat!");

        pcl::console::setVerbosityLevel(pcl::console::L_ERROR);
    }

private:
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        double current_time = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        if (last_imu_time_ < 0) { last_imu_time_ = current_time; return; }
        double dt = current_time - last_imu_time_;
        if (dt <= 0.0) return;

        imu_preintegrator_->integrateMeasurement(
            Vector3(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z),
            Vector3(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z), dt);
        last_imu_time_ = current_time;
    }

    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        sensor_msgs::msg::PointCloud2 cloud_msg;
        projector_.projectLaser(*msg, cloud_msg);
        pcl::PointCloud<pcl::PointXYZ>::Ptr current_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(cloud_msg, *current_cloud);
        
        latest_cloud_ = current_cloud; 
        cloud_updated_ = true; // [ĐÃ SỬA] Bật cờ báo hiệu có đám mây điểm mới
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        Pose3 current_odom_pose(
            Rot3::Quaternion(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                             msg->pose.pose.orientation.y, msg->pose.pose.orientation.z),
            Point3(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z));

        if (!system_initialized_) {
            initializeGraph(current_odom_pose);
            publishOptimizedOdom(msg->header.stamp, prev_state_, msg->twist);
            return;
        }
        
        // NỘI SUY TF: Phát TF liên tục ở tần số cao dù không phải Keyframe
        if (!isKeyframe(current_odom_pose)) {
            Pose3 odom_delta = prev_odom_pose_gtsam_.between(current_odom_pose);
            Pose3 high_freq_pose = prev_state_.compose(odom_delta);
            publishOptimizedOdom(msg->header.stamp, high_freq_pose, msg->twist);
            return; 
        }

        key_++;

        Pose3 odom_delta = prev_odom_pose_gtsam_.between(current_odom_pose);
        new_factors_.add(BetweenFactor<Pose3>(X(key_-1), X(key_), odom_delta, odom_noise_));

        // BẢO VỆ PCL & ĐỒNG BỘ THỜI GIAN: Kiểm tra cờ cloud_updated_
        // [ĐÃ SỬA] Thêm điều kiện cloud_updated_
        const bool lidar_stride_ok =
            key_ >= lidar_warmup_keyframes_ &&
            lidar_factor_stride_ > 0 &&
            (key_ % lidar_factor_stride_ == 0);

        if (use_lidar_factor_ &&
            lidar_stride_ok &&
            cloud_updated_ &&
            prev_keyframe_cloud_ &&
            latest_cloud_ &&
            !latest_cloud_->empty() &&
            !prev_keyframe_cloud_->empty() &&
            latest_cloud_->size() >= static_cast<size_t>(lidar_min_points_) &&
            prev_keyframe_cloud_->size() >= static_cast<size_t>(lidar_min_points_))
        {
            cloud_updated_ = false;

            pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
            icp.setInputSource(latest_cloud_);
            icp.setInputTarget(prev_keyframe_cloud_);
            icp.setMaxCorrespondenceDistance(lidar_icp_max_correspondence_distance_);
            icp.setMaximumIterations(30);
            icp.setTransformationEpsilon(1e-6);
            icp.setEuclideanFitnessEpsilon(1e-6);

            // IMPORTANT:
            // ICP source = current cloud, target = previous cloud.
            // PCL returns a transform that maps source -> target.
            // Therefore the correct initial guess is prev_T_curr, i.e. odom_delta.
            Pose3 guess_curr_to_prev_pose = odom_delta;

            Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
            guess.block<3, 3>(0, 0) =
                guess_curr_to_prev_pose.rotation().matrix().cast<float>();
            guess.block<3, 1>(0, 3) =
                guess_curr_to_prev_pose.translation().cast<float>();

            pcl::PointCloud<pcl::PointXYZ> final_cloud;
            icp.align(final_cloud, guess);

            const double fitness = icp.getFitnessScore();

            if (icp.hasConverged() && fitness < lidar_icp_max_fitness_)
            {
                // ICP returns source -> target.
                // source = current cloud, target = previous cloud.
                // This is prev_T_curr, exactly the convention needed by
                // BetweenFactor(X(key_-1), X(key_)).
                Eigen::Matrix4f T_prev_to_curr = icp.getFinalTransformation();

                double yaw = std::atan2(T_prev_to_curr(1, 0), T_prev_to_curr(0, 0));

                Point3 t(
                    T_prev_to_curr(0, 3),
                    T_prev_to_curr(1, 3),
                    0.0);

                const double trans_norm =
                    std::sqrt(t.x() * t.x() + t.y() * t.y());

                const double abs_yaw = std::abs(normalizeAngle(yaw));

                Pose3 lidar_delta(Rot3::Yaw(yaw), t);

                // Consistency gate: LiDAR delta must agree with wheel odom delta.
                Pose3 disagreement = odom_delta.between(lidar_delta);

                const double trans_error =
                    std::sqrt(
                        disagreement.x() * disagreement.x() +
                        disagreement.y() * disagreement.y());

                const double yaw_error =
                    std::abs(normalizeAngle(disagreement.rotation().yaw()));

                const bool motion_gate_ok =
                    trans_norm < lidar_factor_max_translation_ &&
                    abs_yaw < lidar_factor_max_yaw_;

                const bool odom_consistency_ok =
                    trans_error < lidar_odom_consistency_translation_ &&
                    yaw_error < lidar_odom_consistency_yaw_;

                if (motion_gate_ok && odom_consistency_ok)
                {
                    new_factors_.add(
                        BetweenFactor<Pose3>(
                            X(key_ - 1),
                            X(key_),
                            lidar_delta,
                            lidar_noise_));

                    RCLCPP_INFO(
                        this->get_logger(),
                        "LiDAR factor ACCEPTED | key=%d fitness=%.5f trans=%.3f yaw=%.3f odom_err=%.3f yaw_err=%.3f",
                        key_,
                        fitness,
                        trans_norm,
                        yaw,
                        trans_error,
                        yaw_error);
                }
                else
                {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "LiDAR factor REJECTED | key=%d fitness=%.5f trans=%.3f yaw=%.3f odom_err=%.3f yaw_err=%.3f",
                        key_,
                        fitness,
                        trans_norm,
                        yaw,
                        trans_error,
                        yaw_error);
                }
            }
            else
            {
                RCLCPP_WARN(
                    this->get_logger(),
                    "LiDAR ICP rejected | key=%d converged=%d fitness=%.5f",
                    key_,
                    icp.hasConverged(),
                    fitness);
            }
        }

        if (use_lidar_factor_ || enable_loop_closure_) {
            if (latest_cloud_ && !latest_cloud_->empty()) {
                prev_keyframe_cloud_ =
                    pcl::PointCloud<pcl::PointXYZ>::Ptr(
                        new pcl::PointCloud<pcl::PointXYZ>(*latest_cloud_));
            }

            history_clouds_.push_back(prev_keyframe_cloud_);
        }

        new_factors_.add(boost::make_shared<ImuFactor>(X(key_-1), V(key_-1), X(key_), V(key_), B(key_-1), *imu_preintegrator_));
        new_factors_.add(BetweenFactor<imuBias::ConstantBias>(B(key_-1), B(key_), imuBias::ConstantBias(), bias_noise_));

        // detectAndAddLoops(current_odom_pose);
        if (enable_loop_closure_) {
            detectAndAddLoops(current_odom_pose);
        }       

        Values initial_values;
        NavState predicted = imu_preintegrator_->predict(NavState(prev_state_, prev_vel_), prev_bias_);
        initial_values.insert(X(key_), predicted.pose());
        initial_values.insert(V(key_), predicted.v());
        initial_values.insert(B(key_), prev_bias_);

        isam_->update(new_factors_, initial_values);
        isam_->update();
        Values result = isam_->calculateEstimate();

        prev_state_ = result.at<Pose3>(X(key_));
        prev_vel_   = result.at<Vector3>(V(key_));
        prev_bias_  = result.at<imuBias::ConstantBias>(B(key_));
        prev_odom_pose_gtsam_ = current_odom_pose;

        history_poses_.push_back(prev_state_);
        history_keys_.push_back(key_);
        new_factors_.resize(0);
        imu_preintegrator_->resetIntegrationAndSetBias(prev_bias_);
        
        // Phát pose đã tối ưu
        publishOptimizedOdom(msg->header.stamp, prev_state_, msg->twist);
    }

    void detectAndAddLoops(const Pose3& current_pose) {
        // BẢO VỆ PCL: Đảm bảo đám mây hiện tại hợp lệ
        if (!prev_keyframe_cloud_ || prev_keyframe_cloud_->empty()) return; 
        
        for (int i = (int)history_poses_.size() - 1; i >= 0; --i) {
            if (key_ - history_keys_[i] < loop_min_key_gap_) continue;
            
            if (current_pose.range(history_poses_[i]) > loop_search_radius_) continue;

            // BẢO VỆ PCL: Đảm bảo đám mây trong lịch sử hợp lệ
            if (!history_clouds_[i] || history_clouds_[i]->empty()) continue; 

            pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
            icp.setInputSource(prev_keyframe_cloud_);
            icp.setInputTarget(history_clouds_[i]);
            icp.setMaxCorrespondenceDistance(loop_icp_max_correspondence_distance_);

            Pose3 guess_delta = history_poses_[i].between(current_pose);
            Eigen::Matrix4f init_guess = Eigen::Matrix4f::Identity();
            init_guess.block<3,3>(0,0) = guess_delta.rotation().matrix().cast<float>();
            init_guess.block<3,1>(0,3) = guess_delta.translation().cast<float>();

            pcl::PointCloud<pcl::PointXYZ> aligned;
            icp.align(aligned, init_guess);

            const double fitness = icp.getFitnessScore();

            if (icp.hasConverged() && fitness < loop_icp_max_fitness_) {
                // ICP returns source -> target.
                // source = current keyframe cloud, target = historical cloud.
                // This is hist_T_curr, exactly the convention needed by
                // BetweenFactor(X(history_key), X(current_key)).
                Eigen::Matrix4f T_hist_to_curr = icp.getFinalTransformation();
                
                // Ràng buộc không gian 2D cho Loop Closure
                double yaw = std::atan2(T_hist_to_curr(1, 0), T_hist_to_curr(0, 0));
                Rot3 R = Rot3::Yaw(yaw);
                Point3 t(T_hist_to_curr(0, 3), T_hist_to_curr(1, 3), 0.0);

                new_factors_.add(BetweenFactor<Pose3>(X(history_keys_[i]), X(key_), Pose3(R,t), loop_noise_));
                RCLCPP_INFO(this->get_logger(), "LOOP DETECTED! Key %d <-> %d", history_keys_[i], key_);
                break; 
            }
        }
    }

    void initializeGraph(const Pose3& pose) {
        Values initial_values;
        initial_values.insert(X(0), pose);
        initial_values.insert(V(0), Vector3(0, 0, 0));
        initial_values.insert(B(0), prev_bias_);

        RCLCPP_INFO(this->get_logger(), "\n[GTSAM INIT] Robot bat dau tai: X = %.3f | Y = %.3f | Z = %.3f", 
                    pose.x(), pose.y(), pose.z());
        
        new_factors_.add(PriorFactor<Pose3>(X(0), pose, noiseModel::Isotropic::Sigma(6, 0.001)));
        new_factors_.add(PriorFactor<Vector3>(V(0), Vector3(0, 0, 0), noiseModel::Isotropic::Sigma(3, 1.0)));
        new_factors_.add(PriorFactor<imuBias::ConstantBias>(B(0), prev_bias_, noiseModel::Isotropic::Sigma(6, 0.2)));
        
        isam_->update(new_factors_, initial_values);
        new_factors_.resize(0);
        
        prev_state_ = pose; 
        prev_odom_pose_gtsam_ = pose; 
        last_keyframe_pose_ = pose; 
        system_initialized_ = true;
    }

    bool isKeyframe(const Pose3& current_pose) {
        Pose3 delta = last_keyframe_pose_.between(current_pose);
        if (delta.translation().norm() > keyframe_min_distance_ ||
            std::abs(delta.rotation().yaw()) > keyframe_min_heading_) {
            last_keyframe_pose_ = current_pose;
            return true;
        }
        return false;
    }

    double normalizeAngle(double angle) const
    {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    void publishOptimizedOdom(
        rclcpp::Time stamp,
        const Pose3& pose_to_publish,
        const geometry_msgs::msg::TwistWithCovariance& source_twist) {
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = stamp; 
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_footprint"; 
        
        odom_msg.pose.pose.position.x = pose_to_publish.x();
        odom_msg.pose.pose.position.y = pose_to_publish.y();
        odom_msg.pose.pose.position.z = pose_to_publish.z();
        gtsam::Quaternion q = pose_to_publish.rotation().toQuaternion();
        odom_msg.pose.pose.orientation.x = q.x(); 
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z(); 
        odom_msg.pose.pose.orientation.w = q.w();

        // Copy twist from wheel odometry so Nav2 MPPI has current velocity feedback.
        odom_msg.twist = source_twist;

        // Give Nav2 usable covariance. Keep planar variables confident, non-planar variables loose.
        odom_msg.pose.covariance = {
            0.001, 0.0,   0.0,  0.0,  0.0,  0.0,
            0.0,   0.001, 0.0,  0.0,  0.0,  0.0,
            0.0,   0.0,   1.0,  0.0,  0.0,  0.0,
            0.0,   0.0,   0.0,  1.0,  0.0,  0.0,
            0.0,   0.0,   0.0,  0.0,  1.0,  0.0,
            0.0,   0.0,   0.0,  0.0,  0.0,  0.01
        };

        odom_pub_->publish(odom_msg);

        // Phát TF để AMCL có thể tính toán nhánh map -> odom
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = "odom";
        t.child_frame_id = "base_footprint";
        
        t.transform.translation.x = pose_to_publish.x();
        t.transform.translation.y = pose_to_publish.y();
        t.transform.translation.z = pose_to_publish.z();
        
        t.transform.rotation.x = q.x();
        t.transform.rotation.y = q.y();
        t.transform.rotation.z = q.z();
        t.transform.rotation.w = q.w();
        
        if (publish_tf_) {
            tf_broadcaster_->sendTransform(t);
        }   
    }

    std::unique_ptr<PreintegratedImuMeasurements> imu_preintegrator_;
    std::unique_ptr<ISAM2> isam_;
    NonlinearFactorGraph new_factors_;
    SharedNoiseModel odom_noise_, lidar_noise_, bias_noise_, loop_noise_;
    imuBias::ConstantBias prev_bias_ = imuBias::ConstantBias();
    Pose3 prev_state_, last_keyframe_pose_, prev_odom_pose_gtsam_;
    Vector3 prev_vel_ = Vector3(0, 0, 0);
    std::vector<Pose3> history_poses_; std::vector<int> history_keys_;
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> history_clouds_;
    double last_imu_time_ = -1.0; int key_ = 0; bool system_initialized_ = false;
    
    bool cloud_updated_ = false; // [ĐÃ SỬA] Khai báo cờ

    // THÊM MỚI
    // Runtime role control
    bool use_lidar_factor_ = true;
    bool enable_loop_closure_ = false;
    bool publish_tf_ = true;

    // Topic names
    std::string imu_topic_ = "/imu/out";
    std::string odom_topic_ = "bumperbot_controller/odom";
    std::string scan_topic_ = "/scan";

    // Keyframe thresholds
    double keyframe_min_distance_ = 0.18;
    double keyframe_min_heading_ = 0.12;

    // LiDAR ICP gating
    double lidar_icp_max_correspondence_distance_ = 0.30;
    double lidar_icp_max_fitness_ = 0.03;
    double lidar_factor_max_translation_ = 0.25;
    double lidar_factor_max_yaw_ = 0.30;

    int lidar_factor_stride_ = 4;
    int lidar_warmup_keyframes_ = 10;
    int lidar_min_points_ = 80;

    double lidar_odom_consistency_translation_ = 0.07;
    double lidar_odom_consistency_yaw_ = 0.07;

    // Loop closure gating
    double loop_icp_max_correspondence_distance_ = 0.25;
    double loop_icp_max_fitness_ = 0.012;
    double loop_search_radius_ = 0.8;
    int loop_min_key_gap_ = 60;

    //////////////////////////////////////////////


    laser_geometry::LaserProjection projector_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr latest_cloud_, prev_keyframe_cloud_;
    
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_; 
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GtsamLidarFusionNode>());
    rclcpp::shutdown();
    return 0;
}