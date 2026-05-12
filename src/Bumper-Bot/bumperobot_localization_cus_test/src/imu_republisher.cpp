#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

class ImuRepublisher : public rclcpp::Node
{
public:
    ImuRepublisher() : Node("imu_republisher_node")
    {
        // 1. Tạo Publisher phát dữ liệu đã gộp ra topic /imu/data
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);

        // 2. Tạo Subscriber lắng nghe Gia tốc (Accel)
        accel_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/d400/accel/sample", 10,
            std::bind(&ImuRepublisher::accel_callback, this, std::placeholders::_1));

        // 3. Tạo Subscriber lắng nghe Vận tốc góc (Gyro)
        gyro_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/d400/gyro/sample", 10,
            std::bind(&ImuRepublisher::gyro_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Node gop IMU (Accel + Gyro) da khoi dong thanh cong!");
    }

private:
    // Hàm này chạy mỗi khi có dữ liệu Gyro mới tới -> Chỉ lưu lại giá trị mới nhất
    void gyro_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        last_gyro_msg_ = msg;
    }

    // Hàm này chạy mỗi khi có dữ liệu Accel mới tới -> Gộp và Phát
    void accel_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        // Nếu chưa nhận được dữ liệu Gyro nào thì bỏ qua để tránh lỗi
        if (!last_gyro_msg_) {
            return; 
        }

        auto imu_msg = sensor_msgs::msg::Imu();
        
        // Đồng bộ thời gian theo gói Accel
        imu_msg.header = msg->header; 
        // Ép khung tọa độ về base_link để đồng nhất với hệ thống EKF
        imu_msg.header.frame_id = "base_link"; 

        // Lấy Gia tốc tuyến tính từ topic Accel
        //imu_msg.linear_acceleration = msg->linear_acceleration;

        // THÊM 3 DÒNG NÀY VÀO (Map trục chuẩn ROS Base_link):
        // Trục Z quang học -> Trục X tiến tới
        imu_msg.linear_acceleration.x = msg->linear_acceleration.z;  
        // Trục X quang học -> Trục Y sang trái (đảo ngược)
        imu_msg.linear_acceleration.y = -msg->linear_acceleration.x; 
        // Trục Y quang học cắm xuống -> Trục Z hướng lên trời (đảo ngược)
        imu_msg.linear_acceleration.z = -msg->linear_acceleration.y;

        // Lấy Vận tốc góc từ gói Gyro lưu gần nhất
        //imu_msg.angular_velocity = last_gyro_msg_->angular_velocity;

        imu_msg.angular_velocity.x = last_gyro_msg_->angular_velocity.z; 
        imu_msg.angular_velocity.y = -last_gyro_msg_->angular_velocity.x; 
        imu_msg.angular_velocity.z = -last_gyro_msg_->angular_velocity.y; // ĐÂY LÀ TRỤC YAW QUAN TRỌNG NHẤT

        // Báo cho EKF biết là ta KHÔNG có dữ liệu góc xoay tuyệt đối (Orientation)
        // Đặt phần tử đầu tiên của ma trận hiệp phương sai bằng -1 là quy ước chuẩn của ROS
        imu_msg.orientation_covariance[0] = -1.0;

        // Phát gói tin IMU hoàn chỉnh ra ngoài
        imu_pub_->publish(imu_msg);
    }

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr accel_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gyro_sub_;
    sensor_msgs::msg::Imu::SharedPtr last_gyro_msg_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImuRepublisher>());
    rclcpp::shutdown();
    return 0;
}