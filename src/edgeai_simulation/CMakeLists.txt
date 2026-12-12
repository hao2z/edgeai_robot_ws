cmake_minimum_required(VERSION 3.8)
project(edgeai_simulation)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(gyro_odometry src/gyro_odometry.cpp)
target_compile_features(gyro_odometry PRIVATE cxx_std_17)
ament_target_dependencies(gyro_odometry rclcpp geometry_msgs nav_msgs sensor_msgs tf2_ros)
install(TARGETS gyro_odometry DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch worlds models maps tools scripts DESTINATION share/${PROJECT_NAME})
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../config/arenas/
  DESTINATION share/${PROJECT_NAME}/config FILES_MATCHING PATTERN "*.yaml" PATTERN "real_test.yaml" EXCLUDE)
ament_package()
