#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <fstream>
#include <iomanip>
#include <string>

class TrajectoryLogger : public rclcpp::Node
{
public:
    TrajectoryLogger() : Node("trajectory_logger_node")
    {
        std::string file_path = "/home/dat/mobile_robot/quydao.txt"; 
        file_.open(file_path, std::ios::out | std::ios::trunc);

        if (!file_.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Khong the mo file de ghi: %s", file_path.c_str());
            return;
        }

        // SỬA LỖI 1: Thay \n bằng std::endl để ép ghi ngay header xuống file
        file_ << "# timestamp tx ty tz qx qy qz qw" << std::endl;

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odometry/filtered", 10,
            std::bind(&TrajectoryLogger::odom_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Da bat dau thu quy dao tai: %s", file_path.c_str());
    }

    ~TrajectoryLogger()
    {
        if (file_.is_open()) {
            file_.close();
            RCLCPP_INFO(this->get_logger(), "Da dong file quy dao.");
        }
    }

private:
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        if (!file_.is_open()) return;

        double timestamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        double tx = msg->pose.pose.position.x;
        double ty = msg->pose.pose.position.y;
        double tz = msg->pose.pose.position.z;
        double qx = msg->pose.pose.orientation.x;
        double qy = msg->pose.pose.orientation.y;
        double qz = msg->pose.pose.orientation.z;
        double qw = msg->pose.pose.orientation.w;

        // SỬA LỖI 2: Thay \n bằng std::endl để ép ghi liên tục xuống đĩa cứng
        file_ << std::fixed << std::setprecision(6) 
              << timestamp << " "
              << tx << " " << ty << " " << tz << " "
              << qx << " " << qy << " " << qz << " " << qw << std::endl;

        // BỔ SUNG: In thông báo ra màn hình mỗi 1 giây (để tránh spam nhưng vẫn biết node đang sống)
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                             "Dang ghi quy dao... (GTSAM dang chay)");
    }

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    std::ofstream file_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TrajectoryLogger>());
    rclcpp::shutdown();
    return 0;
}