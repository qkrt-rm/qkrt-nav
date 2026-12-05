cmake_minimum_required(VERSION 3.8)
project(replay)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

set(CMAKE_CXX_STANDARD 17)  # std::filesystem

# open_bag: opens a recorded bag in Foxglove Studio
add_executable(open_bag src/replay.cpp)
ament_target_dependencies(open_bag rclcpp)
# bake the source bags folder path in, so the node finds bags no matter where it's run from
target_compile_definitions(open_bag PRIVATE REPLAY_BAG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/bags")
install(TARGETS open_bag DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS src/imu_calibration.py src/bag_to_csv.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
