/**
 * gtsam_node.cpp — 2D Optimized Version
 * IMU + Odom + LiDAR ICP + GTSAM/iSAM2
 * Tối ưu cho mobile robot chạy mặt phẳng 2D.
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/LossFunctions.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <laser_geometry/laser_geometry.hpp>

#include <cmath>

using namespace gtsam;
using symbol_shorthand::X;
using symbol_shorthand::V;
using symbol_shorthand::B;

class GtsamLidarFusionNode : public rclcpp::Node {
public:
    GtsamLidarFusionNode() : Node("gtsam_lidar_fusion_node") {
        auto p = PreintegratedImuMeasurements::Params::MakeSharedU(9.81);
        p->accelerometerCovariance = Eigen::Matrix3d::Identity() * pow(0.01, 2);
        p->gyroscopeCovariance     = Eigen::Matrix3d::Identity() * pow(0.001, 2);
        p->integrationCovariance   = Eigen::Matrix3d::Identity() * 1e-4;

        imu_preintegrator_ =
            std::make_unique<PreintegratedImuMeasurements>(p, prev_bias_);

        /*
         * GTSAM Pose3 ordering:
         * Vector(6) = [rot_x, rot_y, rot_z, trans_x, trans_y, trans_z]
         *
         * Robot 2D:
         * - Tin mạnh yaw, x, y
         * - Tin yếu roll, pitch, z
         */
        odom_noise_ = noiseModel::Diagonal::Sigmas(
            (Vector(6) << 0.20, 0.20, 0.02, 0.04, 0.04, 0.20).finished());

        auto base_lidar_noise = noiseModel::Diagonal::Sigmas(
            (Vector(6) << 0.20, 0.20, 0.008, 0.015, 0.015, 0.20).finished());

        lidar_noise_ = noiseModel::Robust::Create(
            noiseModel::mEstimator::Huber::Create(1.345),
            base_lidar_noise);

        bias_noise_ = noiseModel::Isotropic::Sigma(6, 1e-2);

        auto base_loop_noise = noiseModel::Diagonal::Sigmas(
            (Vector(6) << 0.20, 0.20, 0.005, 0.01, 0.01, 0.20).finished());

        loop_noise_ = noiseModel::Robust::Create(
            noiseModel::mEstimator::Huber::Create(1.345),
            base_loop_noise);

        ISAM2Params parameters;
        parameters.relinearizeThreshold = 0.01;
        parameters.relinearizeSkip = 1;
        isam_ = std::make_unique<ISAM2>(parameters);

        tf_broadcaster_ =
            std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data", 50,
            std::bind(&GtsamLidarFusionNode::imuCallback, this, std::placeholders::_1));

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 50,
            std::bind(&GtsamLidarFusionNode::odomCallback, this, std::placeholders::_1));

        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10,
            std::bind(&GtsamLidarFusionNode::scanCallback, this, std::placeholders::_1));

        odom_pub_ =
            this->create_publisher<nav_msgs::msg::Odometry>("/gtsam/odometry", 10);

        RCLCPP_INFO(this->get_logger(),
                    "GTSAM 2D Optimized Node started: IMU + Odom + ICP + iSAM2");
    }

private:
    Pose3 forcePose2D(const Pose3& pose) {
        double yaw = pose.rotation().yaw();
        return Pose3(
            Rot3::Yaw(yaw),
            Point3(pose.x(), pose.y(), 0.0)
        );
    }

    Pose3 matrixToPose2D(const Eigen::Matrix4f& T) {
        double yaw = std::atan2(T(1, 0), T(0, 0));
        return Pose3(
            Rot3::Yaw(yaw),
            Point3(T(0, 3), T(1, 3), 0.0)
        );
    }

    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        double current_time =
            msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

        if (last_imu_time_ < 0) {
            last_imu_time_ = current_time;
            return;
        }

        double dt = current_time - last_imu_time_;
        if (dt <= 0.0 || dt > 1.0) {
            last_imu_time_ = current_time;
            return;
        }

        imu_preintegrator_->integrateMeasurement(
            Vector3(msg->linear_acceleration.x,
                    msg->linear_acceleration.y,
                    msg->linear_acceleration.z),
            Vector3(msg->angular_velocity.x,
                    msg->angular_velocity.y,
                    msg->angular_velocity.z),
            dt);

        last_imu_time_ = current_time;
    }

    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        static int scan_count = 0;

        // Dùng 1/2 scan thay vì 1/3 để ICP bám sát hơn.
        // if (++scan_count % 2 != 0) return;

        sensor_msgs::msg::PointCloud2 cloud_msg;
        projector_.projectLaser(*msg, cloud_msg);

        pcl::PointCloud<pcl::PointXYZ>::Ptr current_cloud(
            new pcl::PointCloud<pcl::PointXYZ>());

        pcl::fromROSMsg(cloud_msg, *current_cloud);

        if (current_cloud->empty()) return;

        pcl::VoxelGrid<pcl::PointXYZ> vox;
        vox.setLeafSize(0.03f, 0.03f, 0.03f);
        vox.setInputCloud(current_cloud);

        latest_cloud_ =
            pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>());

        vox.filter(*latest_cloud_);

        if (!latest_cloud_->empty()) {
            has_new_cloud_ = true;
        }
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        Pose3 current_odom_pose(
            Rot3::Quaternion(
                msg->pose.pose.orientation.w,
                msg->pose.pose.orientation.x,
                msg->pose.pose.orientation.y,
                msg->pose.pose.orientation.z),
            Point3(
                msg->pose.pose.position.x,
                msg->pose.pose.position.y,
                msg->pose.pose.position.z));

        current_odom_pose = forcePose2D(current_odom_pose);

        if (!system_initialized_) {
            initializeGraph(current_odom_pose);
            return;
        }

        Pose3 raw_odom_delta =
            forcePose2D(prev_odom_pose_gtsam_.between(current_odom_pose));

        if (!isKeyframe(current_odom_pose)) {
            Pose3 high_freq_pose =
                forcePose2D(prev_state_.compose(raw_odom_delta));

            publishOptimizedOdom(msg->header.stamp, high_freq_pose);
            return;
        }

        key_++;

        new_factors_.add(BetweenFactor<Pose3>(
            X(key_ - 1), X(key_), raw_odom_delta, odom_noise_));

        if (prev_keyframe_cloud_ &&
            !prev_keyframe_cloud_->empty() &&
            latest_cloud_ &&
            !latest_cloud_->empty() &&
            has_new_cloud_) {

            pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;

            icp.setInputSource(latest_cloud_);
            icp.setInputTarget(prev_keyframe_cloud_);

            icp.setMaxCorrespondenceDistance(0.20);
            icp.setMaximumIterations(30);
            icp.setTransformationEpsilon(1e-7);
            icp.setEuclideanFitnessEpsilon(1e-6);

            Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
            guess.block<3, 3>(0, 0) =
                raw_odom_delta.rotation().matrix().cast<float>();
            guess.block<3, 1>(0, 3) =
                raw_odom_delta.translation().cast<float>();

            pcl::PointCloud<pcl::PointXYZ> final_cloud;
            icp.align(final_cloud, guess);

            double fitness = icp.getFitnessScore();

            if (icp.hasConverged() && fitness < 0.035) {
                Eigen::Matrix4f T = icp.getFinalTransformation();
                Pose3 icp_delta = matrixToPose2D(T);

                new_factors_.add(BetweenFactor<Pose3>(
                    X(key_ - 1), X(key_), icp_delta, lidar_noise_));

                RCLCPP_DEBUG(this->get_logger(),
                             "ICP accepted. fitness = %.6f", fitness);
            } else {
                RCLCPP_DEBUG(this->get_logger(),
                             "ICP rejected. converged = %d, fitness = %.6f",
                             icp.hasConverged(), fitness);
            }
        }

        if (latest_cloud_ && !latest_cloud_->empty() && has_new_cloud_) {
            prev_keyframe_cloud_ =
                pcl::PointCloud<pcl::PointXYZ>::Ptr(
                    new pcl::PointCloud<pcl::PointXYZ>(*latest_cloud_));

            history_clouds_.push_back(prev_keyframe_cloud_);
            has_new_cloud_ = false;
        } else {
            history_clouds_.push_back(nullptr);
        }

        new_factors_.add(boost::make_shared<ImuFactor>(
            X(key_ - 1), V(key_ - 1),
            X(key_), V(key_),
            B(key_ - 1),
            *imu_preintegrator_));

        new_factors_.add(BetweenFactor<imuBias::ConstantBias>(
            B(key_ - 1), B(key_),
            imuBias::ConstantBias(),
            bias_noise_));

        detectAndAddLoops(raw_odom_delta);

        Values initial_values;
        NavState predicted =
            imu_preintegrator_->predict(
                NavState(prev_state_, prev_vel_),
                prev_bias_);

        Pose3 predicted_pose = forcePose2D(predicted.pose());

        initial_values.insert(X(key_), predicted_pose);
        initial_values.insert(V(key_), predicted.v());
        initial_values.insert(B(key_), prev_bias_);

        try {
            isam_->update(new_factors_, initial_values);
            isam_->update();

            Values result = isam_->calculateEstimate();

            prev_state_ = forcePose2D(result.at<Pose3>(X(key_)));
            prev_vel_   = result.at<Vector3>(V(key_));
            prev_bias_  = result.at<imuBias::ConstantBias>(B(key_));

            prev_odom_pose_gtsam_ = current_odom_pose;

            history_poses_.push_back(prev_state_);
            history_keys_.push_back(key_);

            publishOptimizedOdom(msg->header.stamp, prev_state_);
        }
        catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(),
                         "GTSAM update failed: %s", e.what());
        }

        new_factors_.resize(0);
        imu_preintegrator_->resetIntegrationAndSetBias(prev_bias_);
    }

    void detectAndAddLoops(const Pose3& current_odom_delta) {
        if (key_ % 15 != 0) return;

        Pose3 current_optimized_guess =
            forcePose2D(prev_state_.compose(current_odom_delta));

        int search_count = 0;

        for (int i = static_cast<int>(history_poses_.size()) - 1; i >= 0; --i) {
            if (key_ - history_keys_[i] < 40) continue;
            if (current_optimized_guess.range(history_poses_[i]) > 1.5) continue;

            if (search_count++ > 3) break;

            if (!prev_keyframe_cloud_ ||
                prev_keyframe_cloud_->empty() ||
                !history_clouds_[i] ||
                history_clouds_[i]->empty()) {
                continue;
            }

            pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;

            icp.setInputSource(prev_keyframe_cloud_);
            icp.setInputTarget(history_clouds_[i]);
            icp.setMaxCorrespondenceDistance(0.30);
            icp.setMaximumIterations(40);
            icp.setTransformationEpsilon(1e-7);

            Pose3 guess_delta =
                forcePose2D(history_poses_[i].between(current_optimized_guess));

            Eigen::Matrix4f init_guess = Eigen::Matrix4f::Identity();
            init_guess.block<3, 3>(0, 0) =
                guess_delta.rotation().matrix().cast<float>();
            init_guess.block<3, 1>(0, 3) =
                guess_delta.translation().cast<float>();

            pcl::PointCloud<pcl::PointXYZ> aligned;
            icp.align(aligned, init_guess);

            double fitness = icp.getFitnessScore();

            if (icp.hasConverged() && fitness < 0.015) {
                Eigen::Matrix4f T = icp.getFinalTransformation();
                Pose3 loop_delta = matrixToPose2D(T);

                new_factors_.add(BetweenFactor<Pose3>(
                    X(history_keys_[i]), X(key_),
                    loop_delta,
                    loop_noise_));

                RCLCPP_INFO(this->get_logger(),
                            "LOOP CLOSURE DETECTED: key %d <-> key %d, fitness = %.6f",
                            history_keys_[i], key_, fitness);
                break;
            }
        }
    }

    void initializeGraph(const Pose3& pose_in) {
        Pose3 pose = forcePose2D(pose_in);

        Values initial_values;
        initial_values.insert(X(0), pose);
        initial_values.insert(V(0), Vector3(0, 0, 0));
        initial_values.insert(B(0), prev_bias_);

        new_factors_.add(PriorFactor<Pose3>(
            X(0),
            pose,
            noiseModel::Diagonal::Sigmas(
                (Vector(6) << 0.20, 0.20, 0.001, 0.001, 0.001, 0.20).finished())));

        new_factors_.add(PriorFactor<Vector3>(
            V(0),
            Vector3(0, 0, 0),
            noiseModel::Isotropic::Sigma(3, 1.0)));

        new_factors_.add(PriorFactor<imuBias::ConstantBias>(
            B(0),
            prev_bias_,
            noiseModel::Isotropic::Sigma(6, 0.2)));

        isam_->update(new_factors_, initial_values);
        new_factors_.resize(0);

        prev_state_ = pose;
        prev_odom_pose_gtsam_ = pose;
        last_keyframe_pose_ = pose;

        history_poses_.push_back(prev_state_);
        history_keys_.push_back(0);

        system_initialized_ = true;

        RCLCPP_INFO(this->get_logger(), "GTSAM initialized at x=%.3f, y=%.3f, yaw=%.2f deg",
                    pose.x(),
                    pose.y(),
                    pose.rotation().yaw() * 180.0 / M_PI);
    }

    bool isKeyframe(const Pose3& current_pose) {
        Pose3 delta = forcePose2D(last_keyframe_pose_.between(current_pose));

        if (delta.translation().norm() > 0.08 ||
            std::abs(delta.rotation().yaw()) > 0.05) {
            last_keyframe_pose_ = current_pose;
            return true;
        }

        return false;
    }

    void publishOptimizedOdom(rclcpp::Time stamp, const Pose3& pose_in) {
        Pose3 pose = forcePose2D(pose_in);

        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = stamp;
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_link";

        odom_msg.pose.pose.position.x = pose.x();
        odom_msg.pose.pose.position.y = pose.y();
        odom_msg.pose.pose.position.z = 0.0;

        gtsam::Quaternion q = pose.rotation().toQuaternion();

        odom_msg.pose.pose.orientation.x = q.x();
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z();
        odom_msg.pose.pose.orientation.w = q.w();

        odom_pub_->publish(odom_msg);

        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = "odom";
        t.child_frame_id = "base_link";

        t.transform.translation.x = pose.x();
        t.transform.translation.y = pose.y();
        t.transform.translation.z = 0.0;

        t.transform.rotation.x = q.x();
        t.transform.rotation.y = q.y();
        t.transform.rotation.z = q.z();
        t.transform.rotation.w = q.w();

        tf_broadcaster_->sendTransform(t);
    }

private:
    std::unique_ptr<PreintegratedImuMeasurements> imu_preintegrator_;
    std::unique_ptr<ISAM2> isam_;

    NonlinearFactorGraph new_factors_;

    SharedNoiseModel odom_noise_;
    SharedNoiseModel lidar_noise_;
    SharedNoiseModel bias_noise_;
    SharedNoiseModel loop_noise_;

    imuBias::ConstantBias prev_bias_ = imuBias::ConstantBias();

    Pose3 prev_state_;
    Pose3 last_keyframe_pose_;
    Pose3 prev_odom_pose_gtsam_;

    Vector3 prev_vel_ = Vector3(0, 0, 0);

    std::vector<Pose3> history_poses_;
    std::vector<int> history_keys_;
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> history_clouds_;

    double last_imu_time_ = -1.0;
    int key_ = 0;

    bool system_initialized_ = false;
    bool has_new_cloud_ = false;

    laser_geometry::LaserProjection projector_;

    pcl::PointCloud<pcl::PointXYZ>::Ptr latest_cloud_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr prev_keyframe_cloud_;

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