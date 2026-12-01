cmake_minimum_required(VERSION 3.8)
project(rm_test)

# 1. C++ 标准
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# 2. 查找依赖：ament_cmake + ROS2 相关 + OpenCV
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(${OpenCV_INCLUDE_DIRS})

# 3. 可执行文件（名字保持唯一）
add_executable(rm_test_image_node image_node.cpp)

# 4. ROS2 依赖统一用 ament_target_dependencies 处理头文件+库
ament_target_dependencies(rm_test_image_node rclcpp sensor_msgs cv_bridge)

# 5. OpenCV 库单独链接
target_link_libraries(rm_test_image_node ${OpenCV_LIBS})

# 6. 安装：没有这段 ros2 run 会找不到节点
install(TARGETS rm_test_image_node
  DESTINATION lib/${PROJECT_NAME}
)

# ---- 中期考核算法第 2 题：订阅相机话题并实时显示（camera_display.cpp）----
# 与上面的 env_check 节点同包、不同可执行文件：image_node.cpp 不动。
add_executable(camera_display_node 2/camera_display.cpp)
ament_target_dependencies(camera_display_node rclcpp sensor_msgs cv_bridge)
target_link_libraries(camera_display_node ${OpenCV_LIBS})

install(TARGETS camera_display_node
  DESTINATION lib/${PROJECT_NAME}
)

# 7. ament_cmake 包必须以此结尾，且必须放在最后
ament_package()

