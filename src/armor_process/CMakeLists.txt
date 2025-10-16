cmake_minimum_required(VERSION 3.10)
project(armor_process)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Python3 COMPONENTS Development REQUIRED)

# 包含目录
include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${Python3_INCLUDE_DIRS}
)

# 可执行文件
add_executable(armor_detector_node
  src/armor_detector_node.cpp
)

# 链接库
ament_target_dependencies(armor_detector_node
  rclcpp
  sensor_msgs
  cv_bridge
  OpenCV
)

target_link_libraries(armor_detector_node
  ${OpenCV_LIBS}
  Python3::Python
)

# 安装
install(TARGETS
  armor_detector_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY models
        DESTINATION share/${PROJECT_NAME})
# install(DIRECTORY launch
#   DESTINATION share/${PROJECT_NAME}
# )

ament_package()
