cmake_minimum_required(VERSION 3.5)
project(preprocessor)

# no build type means -O0; a -DCMAKE_BUILD_TYPE given on the command line still wins
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(unitree_go REQUIRED)

set(ros_dependencies geometry_msgs rcl_interfaces rclcpp sensor_msgs std_msgs unitree_go)

# The processing itself, without ROS: range offset, lidar to base_link, robot box, IMU correction.
add_library(preprocessor_core STATIC
    src/core/calibration.cpp
    src/core/cloud.cpp
    src/core/imu.cpp
    src/core/preprocess.cpp
)
target_include_directories(preprocessor_core PUBLIC include)
target_link_libraries(preprocessor_core PUBLIC Eigen3::Eigen)

# The ROS side: message conversions and the node.
add_library(preprocessor_ros STATIC
    src/shell/ros/go2_input.cpp
    src/shell/ros/messages.cpp
    src/shell/ros/node.cpp
    src/shell/ros/robot_input.cpp
)
target_link_libraries(preprocessor_ros preprocessor_core)
ament_target_dependencies(preprocessor_ros ${ros_dependencies})

add_executable(preprocessor src/main.cpp)
target_link_libraries(preprocessor preprocessor_ros)
ament_target_dependencies(preprocessor ${ros_dependencies})

install(TARGETS preprocessor DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_preprocessor
    test/cloud.cpp
    test/imu.cpp
    test/messages.cpp
    test/preprocess.cpp
  )
  target_link_libraries(test_preprocessor preprocessor_ros)
  ament_target_dependencies(test_preprocessor ${ros_dependencies})
endif()

ament_package()
