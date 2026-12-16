cmake_minimum_required(VERSION 3.8)
project(rune_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)

find_package(OpenCV REQUIRED)

add_executable(rune_vision src/rune_vision.cpp src/geometry.cpp src/tracker.cpp)
target_include_directories(rune_vision PRIVATE include ${OpenCV_INCLUDE_DIRS})

find_package(robomini_interfaces REQUIRED)
ament_target_dependencies(rune_vision rclcpp sensor_msgs cv_bridge robomini_interfaces)
target_compile_features(rune_vision PRIVATE cxx_std_17)
target_link_libraries(rune_vision ${OpenCV_LIBS})

install(TARGETS rune_vision DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
