cmake_minimum_required(VERSION 3.8)
project(bumperobot_localization_cus_test)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++17)
endif()

# 1. Tìm các phụ thuộc ROS 2
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
# Thêm vào phần find_package
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(laser_geometry REQUIRED)

# 2. Tìm GTSAM và TBB (Bắt buộc phải có TBB để fix lỗi của Đạt)
find_package(GTSAM REQUIRED)
# Thư viện TBB thường đi kèm với GTSAM trên Ubuntu 22.04
find_package(TBB REQUIRED)

# Node imu_republisher
add_executable(imu_republisher src/imu_republisher.cpp)
ament_target_dependencies(imu_republisher rclcpp sensor_msgs)

# Node trajectory_logger
add_executable(trajectory_logger src/trajectory_logger.cpp)
ament_target_dependencies(trajectory_logger rclcpp nav_msgs)

# --- Node gtsam_node (Nơi xảy ra lỗi) ---
add_executable(gtsam_node src/gtsam_node.cpp)

# Đảm bảo trình biên dịch tìm thấy Header
target_include_directories(gtsam_node PUBLIC ${GTSAM_INCLUDE_DIR})

# LIÊN KẾT THƯ VIỆN: Đây là phần quan trọng nhất để fix lỗi undefined reference
# Chúng ta sẽ link trực tiếp tới 'gtsam' và 'tbb'
target_link_libraries(gtsam_node 
    ${GTSAM_LIBRARIES} 
    ${PCL_LIBRARIES}
    gtsam 
    tbb 
)

# Liên kết các gói ROS 2
ament_target_dependencies(gtsam_node 
    rclcpp 
    sensor_msgs 
    nav_msgs 
    geometry_msgs 
    tf2 
    tf2_geometry_msgs 
    tf2_ros
    pcl_conversions
    laser_geometry
)

# 3. Cài đặt
install(TARGETS
  imu_republisher
  trajectory_logger
  gtsam_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()