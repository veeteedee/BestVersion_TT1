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

        // 1. Swap trục cơ bản từ Optical sang dạng Base (như bạn đã làm)
        double raw_a_x = msg->linear_acceleration.z;
        double raw_a_y = -msg->linear_acceleration.x;
        double raw_a_z = -msg->linear_acceleration.y;

        double raw_g_x = last_gyro_msg_->angular_velocity.z;
        double raw_g_y = -last_gyro_msg_->angular_velocity.x;
        double raw_g_z = -last_gyro_msg_->angular_velocity.y;

        // 2. Góc bù trừ vật lý (tính bằng radian từ dữ liệu thực tế bạn cung cấp)
        // Khử gia tốc 1.1 m/s^2 trên trục X và -0.27 m/s^2 trên trục Y
        double pitch = -0.055; // Bù góc chúi (Pitch)
        double roll = -0.0277; // Bù góc nghiêng (Roll)

        // 3. Xoay bù trục Gia tốc (Accel)
        // Xoay quanh trục Y (Pitch)
        double a_x_p = raw_a_x * cos(pitch) + raw_a_z * sin(pitch);
        double a_z_p = -raw_a_x * sin(pitch) + raw_a_z * cos(pitch);
        // Xoay quanh trục X (Roll)
        double a_y_pr = raw_a_y * cos(roll) - a_z_p * sin(roll);
        double a_z_pr = raw_a_y * sin(roll) + a_z_p * cos(roll);

        imu_msg.linear_acceleration.x = a_x_p + 0.1245;
        imu_msg.linear_acceleration.y = a_y_pr;
        imu_msg.linear_acceleration.z = a_z_pr;

        // 4. Xoay bù trục Vận tốc góc (Gyro) - Phải xoay cùng hệ Ma trận!
        double g_x_p = raw_g_x * cos(pitch) + raw_g_z * sin(pitch);
        double g_z_p = -raw_g_x * sin(pitch) + raw_g_z * cos(pitch);
        
        double g_y_pr = raw_g_y * cos(roll) - g_z_p * sin(roll);
        double g_z_pr = raw_g_y * sin(roll) + g_z_p * cos(roll);

        imu_msg.angular_velocity.x = g_x_p;
        imu_msg.angular_velocity.y = g_y_pr;
        imu_msg.angular_velocity.z = g_z_pr;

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