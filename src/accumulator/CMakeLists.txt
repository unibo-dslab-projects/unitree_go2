cmake_minimum_required(VERSION 3.5)
project(accumulator)

# C++17: std::filesystem, unordered_map::try_emplace.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(accumulator_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

set(ros_dependencies accumulator_msgs builtin_interfaces nav_msgs rclcpp sensor_msgs std_msgs)

# The map and the path, without ROS and without PCL.
add_library(accumulator_core STATIC
    src/core/trajectory.cpp
    src/core/voxel_map.cpp
)
target_include_directories(accumulator_core PUBLIC include)

# Saving to disk: needs PCL for the PCD writer.
add_library(accumulator_io STATIC
    src/shell/io/map_io.cpp
)
target_include_directories(accumulator_io PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(accumulator_io accumulator_core ${PCL_LIBRARIES})

# The ROS side: message conversions and the node.
add_library(accumulator_ros STATIC
    src/shell/ros/messages.cpp
    src/shell/ros/node.cpp
)
target_link_libraries(accumulator_ros accumulator_io)
ament_target_dependencies(accumulator_ros ${ros_dependencies})

add_executable(accumulator src/main.cpp)
target_link_libraries(accumulator accumulator_ros)
ament_target_dependencies(accumulator ${ros_dependencies})

# Offline check of the voxel map on a PCD file, no ROS.
add_executable(voxel_count src/voxel_count.cpp)
target_include_directories(voxel_count PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(voxel_count accumulator_core ${PCL_LIBRARIES})

install(TARGETS accumulator voxel_count DESTINATION lib/${PROJECT_NAME})

ament_package()
