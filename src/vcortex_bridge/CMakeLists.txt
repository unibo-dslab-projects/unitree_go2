cmake_minimum_required(VERSION 3.5)
project(vcortex_bridge)

# no build type means -O0; a -DCMAKE_BUILD_TYPE given on the command line still wins
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# C++17: std::optional
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(accumulator_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
# beast is header-only
find_package(Boost REQUIRED)
find_package(Threads REQUIRED)

add_executable(vcortex_bridge
    src/main.cpp
    src/node.cpp
    src/ingest_client.cpp
)
target_include_directories(vcortex_bridge PRIVATE include ${Boost_INCLUDE_DIRS})
target_link_libraries(vcortex_bridge Threads::Threads)
ament_target_dependencies(vcortex_bridge rclcpp geometry_msgs nav_msgs sensor_msgs accumulator_interfaces)

install(TARGETS vcortex_bridge DESTINATION lib/${PROJECT_NAME})

ament_package()
