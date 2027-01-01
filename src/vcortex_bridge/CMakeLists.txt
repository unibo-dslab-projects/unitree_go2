cmake_minimum_required(VERSION 3.5)
project(vcortex_bridge)

# no build type means -O0; a -DCMAKE_BUILD_TYPE given on the command line still wins
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# C++17: std::filesystem, std::optional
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
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)

# The link to the backend, without ROS.
add_library(vcortex_bridge_client STATIC
    src/ingest_client.cpp
    src/trust.cpp
)
target_include_directories(vcortex_bridge_client PUBLIC include ${Boost_INCLUDE_DIRS})
target_link_libraries(vcortex_bridge_client OpenSSL::SSL OpenSSL::Crypto Threads::Threads)

add_executable(vcortex_bridge
    src/main.cpp
    src/node.cpp
)
target_link_libraries(vcortex_bridge vcortex_bridge_client)
ament_target_dependencies(vcortex_bridge rclcpp geometry_msgs nav_msgs sensor_msgs accumulator_interfaces)

install(TARGETS vcortex_bridge DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_vcortex_bridge
    test/ingest_client.cpp
    test/trust.cpp
  )
  target_link_libraries(test_vcortex_bridge vcortex_bridge_client)
endif()

ament_package()
