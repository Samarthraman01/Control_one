cmake_minimum_required(VERSION 3.8)
project(plate_inspection)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

# Tell compiler where header files are
include_directories(include)

# Create executable from our source file
add_executable(plate_inspection_node
  src/plate_inspection_node.cpp
)
add_executable(image_publisher_node
  src/image_publisher_node.cpp
)

# Link all dependencies to our executable
ament_target_dependencies(plate_inspection_node
  rclcpp
  sensor_msgs
  cv_bridge
  OpenCV
)

ament_target_dependencies(image_publisher_node
  rclcpp
  sensor_msgs
  cv_bridge
  OpenCV
)

# Install the executable so ROS 2 can find it
install(TARGETS plate_inspection_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS image_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()