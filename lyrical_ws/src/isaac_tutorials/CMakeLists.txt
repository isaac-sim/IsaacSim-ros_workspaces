cmake_minimum_required(VERSION 3.5)
project(isaac_tutorials)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rmw_implementation REQUIRED)
find_package(rosidl_buffer REQUIRED)
find_package(rosidl_buffer_backend_registry REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(ros2_native_buffer_subscriber src/ros2_native_buffer_subscriber.cpp)
target_compile_features(ros2_native_buffer_subscriber PRIVATE cxx_std_17)
target_link_libraries(ros2_native_buffer_subscriber PRIVATE
  rclcpp::rclcpp
  rcpputils::rcpputils
  rmw_implementation::rmw_implementation
  rosidl_buffer::rosidl_buffer
  rosidl_buffer_backend_registry::rosidl_buffer_backend_registry
  sensor_msgs::sensor_msgs
  ${CMAKE_DL_LIBS}
)
install(TARGETS ros2_native_buffer_subscriber
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  rviz2
  scripts
  DESTINATION share/${PROJECT_NAME})

# Install Python executables
install(PROGRAMS
  scripts/ros2_publisher.py
  scripts/ros2_ackermann_publisher.py
  scripts/ros2_object_id_subscriber.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
