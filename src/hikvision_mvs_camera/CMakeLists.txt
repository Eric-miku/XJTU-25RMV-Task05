cmake_minimum_required(VERSION 3.8)
project(hikvision_mvs_camera)

# 设置C++标准
set(CMAKE_CXX_STANDARD 14)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)

# 添加 Hikvision MVS SDK 路径
include_directories(/opt/MVS/include)

# 创建库
add_library(hikvision_wrapper 
  src/hikvision_wrapper.cpp
)

# 链接 Hikvision MVS 库
target_link_libraries(hikvision_wrapper 
  /opt/MVS/lib/64/libMvCameraControl.so
)

# 设置 RPATH，使安装后可执行文件找到 SDK 库
set_target_properties(hikvision_wrapper PROPERTIES
    INSTALL_RPATH "/opt/MVS/lib/64"
)

# 添加依赖
target_include_directories(hikvision_wrapper PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(hikvision_wrapper
  rclcpp
)

# 创建节点
add_executable(hikvision_mvs_node 
  src/hikvision_mvs_node.cpp
)

# 添加依赖
target_include_directories(hikvision_mvs_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(hikvision_mvs_node
  rclcpp
  sensor_msgs
  camera_info_manager
  OpenCV
  cv_bridge
)

# 链接自定义库和系统库
target_link_libraries(hikvision_mvs_node 
  hikvision_wrapper
  ${OpenCV_LIBRARIES}
  cv_bridge::cv_bridge
)

# 设置节点 RPATH
set_target_properties(hikvision_mvs_node PROPERTIES
    INSTALL_RPATH "/opt/MVS/lib/64"
)

# 安装目标
install(TARGETS
  hikvision_mvs_node
  hikvision_wrapper
  DESTINATION lib/${PROJECT_NAME}
)

# 安装包含目录
install(DIRECTORY include/
  DESTINATION include
)

# 安装启动文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
# 安装 videos 目录
install(DIRECTORY videos
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
