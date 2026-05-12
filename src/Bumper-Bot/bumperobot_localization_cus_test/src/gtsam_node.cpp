/**
 * gtsam_node.cpp — MASTER VERSION (TIGHT COUPLING + HIGH PERFORMANCE)
 * Kết hợp Toán học (Độ chính xác milimet) & Kỹ thuật Phần mềm (Chống crash, Tối ưu CPU).
 * Cấu hình chuẩn Academic cho hệ thống ROS 2 Mobile Robot.
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h> 

// GTSAM
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/LossFunctions.h> // Bắt buộc cho Huber Kernel

// PCL & Filters
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <laser_geometry/laser_geometry.hpp>

using namespace gtsam;
using symbol_shorthand::X;
using symbol_shorthand::V;
using symbol_shorthand::B;

class GtsamLidarFusionNode : public rclcpp::Node {
public:
    GtsamLidarFusionNode() : Node("gtsam_lidar_fusion_node") {
        // =========================================================
        // 1. Cấu hình IMU Params
        // =========================================================
        auto p = PreintegratedImuMeasurements::Params::MakeSharedU(9.81);
        p->accelerometerCovariance = Eigen::Matrix3d::Identity() * pow(0.01, 2);
        p->gyroscopeCovariance     = Eigen::Matrix3d::Identity() * pow(0.001, 2);
        p->integrationCovariance   = Eigen::Matrix3d::Identity() * 1e-4; 
        imu_preintegrator_ = std::make_unique<PreintegratedImuMeasurements>(p, prev_bias_);

        // =========================================================
        // 2. Cấu hình Noise Models (Giữ nguyên chuẩn Toán học)
        // =========================================================
        odom_noise_  = noiseModel::Diagonal::Sigmas((Vector(6) << 0.05, 0.05, 0.05, 0.01, 0.01, 0.01).finished());
        
        auto base_lidar_noise = noiseModel::Diagonal::Sigmas((Vector(6) << 0.02, 0.02, 0.02, 0.01, 0.01, 0.01).finished());
        lidar_noise_ = noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.345), base_lidar_noise);
        
        bias_noise_  = noiseModel::Isotropic::Sigma(6, 1e-2);
        
        auto base_loop_noise = noiseModel::Diagonal::Sigmas((Vector(6) << 0.01, 0.01, 0.01, 0.005, 0.005, 0.005).finished());
        loop_noise_  = noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.345), base_loop_noise);

        // =========================================================
        // 3. Khởi tạo ISAM2 & TF Broadcaster
        // =========================================================
        ISAM2Params parameters;
        parameters.relinearizeThreshold = 0.01;
        parameters.relinearizeSkip      = 1;
        isam_ = std::make_unique<ISAM2>(parameters);
        
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this); 

        // Subscriptions & Publishers
        imu_sub_  = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data", 10, std::bind(&GtsamLidarFusionNode::imuCallback, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&GtsamLidarFusionNode::odomCallback, this, std::placeholders::_1));
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, std::bind(&GtsamLidarFusionNode::scanCallback, this, std::placeholders::_1));
        
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/gtsam/odometry", 10);

        RCLCPP_INFO(this->get_logger(), "Node GTSAM MASTER: Da tich hop Huber Kernel, VoxelGrid & TF Broadcaster!");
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
        // [Cải tiến Kỹ thuật]: Giảm tải CPU bằng cách bỏ qua 2/3 frame
        static int scan_count = 0;
        if (++scan_count % 3 != 0) return; 

        sensor_msgs::msg::PointCloud2 cloud_msg;
        projector_.projectLaser(*msg, cloud_msg);
        pcl::PointCloud<pcl::PointXYZ>::Ptr current_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(cloud_msg, *current_cloud);
        
        // [Cải tiến Kỹ thuật]: Lọc VoxelGrid 0.05m giúp ICP chạy nhanh hơn
        pcl::VoxelGrid<pcl::PointXYZ> vox;
        vox.setLeafSize(0.05f, 0.05f, 0.05f); 
        latest_cloud_ = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>());
        vox.setInputCloud(current_cloud);
        vox.filter(*latest_cloud_);
        
        has_new_cloud_ = true;
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        Pose3 current_odom_pose(
            Rot3::Quaternion(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                             msg->pose.pose.orientation.y, msg->pose.pose.orientation.z),
            Point3(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z));

        if (!system_initialized_) { initializeGraph(current_odom_pose); return; }
        
        Pose3 raw_odom_delta = prev_odom_pose_gtsam_.between(current_odom_pose);
        
        // [Cải tiến Kỹ thuật]: Bắn Odom/TF tần số cao cho Nav2 nếu chưa đến lúc chốt Keyframe
        if (!isKeyframe(current_odom_pose)) {
            Pose3 high_freq_pose = prev_state_.compose(raw_odom_delta);
            publishOptimizedOdom(msg->header.stamp, high_freq_pose);
            return; 
        }

        key_++;
        new_factors_.add(BetweenFactor<Pose3>(X(key_-1), X(key_), raw_odom_delta, odom_noise_));

        // --- ICP Xử lý (Có màng lọc An toàn & Siết khoảng cách) ---
        if (prev_keyframe_cloud_ && !prev_keyframe_cloud_->empty() && latest_cloud_ && !latest_cloud_->empty() && has_new_cloud_) {
            pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
            icp.setInputSource(latest_cloud_);
            icp.setInputTarget(prev_keyframe_cloud_);
            
            // [Giữ nguyên Toán học]: Siết chặt 0.15m để bám sát thực tế, loại nhiễu
            icp.setMaxCorrespondenceDistance(0.15); 
            icp.setMaximumIterations(25);
            icp.setTransformationEpsilon(1e-6);

            Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
            guess.block<3,3>(0,0) = raw_odom_delta.rotation().matrix().cast<float>();
            guess.block<3,1>(0,3) = raw_odom_delta.translation().cast<float>();

            pcl::PointCloud<pcl::PointXYZ> final_cloud;
            icp.align(final_cloud, guess);

            if (icp.hasConverged() && icp.getFitnessScore() < 0.1) {
                Eigen::Matrix4f T = icp.getFinalTransformation();
                Rot3 R(T(0,0),T(0,1),T(0,2),T(1,0),T(1,1),T(1,2),T(2,0),T(2,1),T(2,2));
                Point3 t(T(0,3),T(1,3),T(2,3));
                new_factors_.add(BetweenFactor<Pose3>(X(key_-1), X(key_), Pose3(R,t), lidar_noise_));
            }
        }
        
        // [Cải tiến Kỹ thuật]: Chống Crash khi Lidar trống
        if (latest_cloud_ && !latest_cloud_->empty() && has_new_cloud_) {
            pcl::PointCloud<pcl::PointXYZ>::Ptr target_cloud(new pcl::PointCloud<pcl::PointXYZ>(*latest_cloud_));
            prev_keyframe_cloud_ = target_cloud;
            history_clouds_.push_back(prev_keyframe_cloud_);
            has_new_cloud_ = false;
        } else {
            // Không có mây mới, lưu null để giữ kích thước mảng lịch sử đồng bộ
            history_clouds_.push_back(nullptr); 
        }

        // --- IMU Factors ---
        new_factors_.add(boost::make_shared<ImuFactor>(X(key_-1), V(key_-1), X(key_), V(key_), B(key_-1), *imu_preintegrator_));
        new_factors_.add(BetweenFactor<imuBias::ConstantBias>(B(key_-1), B(key_), imuBias::ConstantBias(), bias_noise_));

        // --- Loop Closure ---
        detectAndAddLoops(raw_odom_delta);

        // --- Cập nhật ISAM2 ---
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
        
        publishOptimizedOdom(msg->header.stamp, prev_state_);
    }

    void detectAndAddLoops(const Pose3& current_odom_delta) {
        if (key_ % 15 != 0) return; // Tiết kiệm CPU
        
        // [Giữ nguyên Toán học]: Mớm Initial Guess chuẩn xác cho đồ thị
        Pose3 current_optimized_guess = prev_state_.compose(current_odom_delta); 

        int search_count = 0;
        for (int i = (int)history_poses_.size() - 1; i >= 0; --i) {
            if (key_ - history_keys_[i] < 40) continue; 
            if (current_optimized_guess.range(history_poses_[i]) > 1.5) continue; 
            
            if (search_count++ > 3) break; 

            // Kiểm tra an toàn bộ nhớ
            if (!prev_keyframe_cloud_ || prev_keyframe_cloud_->empty() || !history_clouds_[i] || history_clouds_[i]->empty()) continue;

            pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
            icp.setInputSource(prev_keyframe_cloud_);
            icp.setInputTarget(history_clouds_[i]);
            icp.setMaxCorrespondenceDistance(0.3); // Giữ ngưỡng khắt khe
            icp.setMaximumIterations(35);

            Pose3 guess_delta = history_poses_[i].between(current_optimized_guess);
            Eigen::Matrix4f init_guess = Eigen::Matrix4f::Identity();
            init_guess.block<3,3>(0,0) = guess_delta.rotation().matrix().cast<float>();
            init_guess.block<3,1>(0,3) = guess_delta.translation().cast<float>();

            pcl::PointCloud<pcl::PointXYZ> aligned;
            icp.align(aligned, init_guess);

            if (icp.hasConverged() && icp.getFitnessScore() < 0.015) {
                Eigen::Matrix4f T = icp.getFinalTransformation();
                Rot3 R(T(0,0),T(0,1),T(0,2),T(1,0),T(1,1),T(1,2),T(2,0),T(2,1),T(2,2));
                Point3 t(T(0,3),T(1,3),T(2,3));
                new_factors_.add(BetweenFactor<Pose3>(X(history_keys_[i]), X(key_), Pose3(R,t), loop_noise_));
                RCLCPP_INFO(this->get_logger(), "== LOOP CLOSURE DETECTED ==");
                break; 
            }
        }
    }

    void initializeGraph(const Pose3& pose) {
        Values initial_values;
        initial_values.insert(X(0), pose);
        initial_values.insert(V(0), Vector3(0, 0, 0));
        initial_values.insert(B(0), prev_bias_);
        new_factors_.add(PriorFactor<Pose3>(X(0), pose, noiseModel::Isotropic::Sigma(6, 0.001)));
        new_factors_.add(PriorFactor<Vector3>(V(0), Vector3(0, 0, 0), noiseModel::Isotropic::Sigma(3, 1.0)));
        new_factors_.add(PriorFactor<imuBias::ConstantBias>(B(0), prev_bias_, noiseModel::Isotropic::Sigma(6, 0.2)));
        isam_->update(new_factors_, initial_values);
        new_factors_.resize(0);
        prev_state_ = pose; 
        prev_odom_pose_gtsam_ = pose; 
        last_keyframe_pose_ = pose; 
        system_initialized_ = true;

        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), ">>> DA KHOI TAO HE THONG (NODE X0) <<<");
        RCLCPP_INFO(this->get_logger(), "Toa do xuat phat (m): X = %.3f, Y = %.3f, Z = %.3f", 
                    pose.x(), pose.y(), pose.z());
        
        // (Tùy chọn) In thêm góc Yaw (xoay quanh trục Z) theo độ để dễ hình dung
        double yaw_degrees = pose.rotation().yaw() * 180.0 / M_PI;
        RCLCPP_INFO(this->get_logger(), "Goc huong dau (Yaw): %.2f do", yaw_degrees);
        RCLCPP_INFO(this->get_logger(), "========================================");

    }

    bool isKeyframe(const Pose3& current_pose) {
        Pose3 delta = last_keyframe_pose_.between(current_pose);
        // [Giữ nguyên Toán học]: Mật độ dày 0.08m giúp bo cua sát Ground Truth
        if (delta.translation().norm() > 0.08 || std::abs(delta.rotation().yaw()) > 0.05) {
            last_keyframe_pose_ = current_pose; 
            return true;
        }
        return false;
    }

    void publishOptimizedOdom(rclcpp::Time stamp, const Pose3& pose_to_publish) {
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = stamp; // Khôi phục lại tem thời gian thực tế để tương thích evo
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_link"; 
        
        odom_msg.pose.pose.position.x = pose_to_publish.x();
        odom_msg.pose.pose.position.y = pose_to_publish.y();
        odom_msg.pose.pose.position.z = pose_to_publish.z();
        gtsam::Quaternion q = pose_to_publish.rotation().toQuaternion();
        odom_msg.pose.pose.orientation.x = q.x(); odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z(); odom_msg.pose.pose.orientation.w = q.w();
        odom_pub_->publish(odom_msg);

        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = "odom";
        t.child_frame_id = "base_link";
        t.transform.translation.x = pose_to_publish.x();
        t.transform.translation.y = pose_to_publish.y();
        t.transform.translation.z = pose_to_publish.z();
        t.transform.rotation.x = q.x(); t.transform.rotation.y = q.y();
        t.transform.rotation.z = q.z(); t.transform.rotation.w = q.w();
        tf_broadcaster_->sendTransform(t);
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
    bool has_new_cloud_ = false;
    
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