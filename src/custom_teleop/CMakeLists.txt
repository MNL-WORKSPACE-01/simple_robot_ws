cmake_minimum_required(VERSION 3.8)
project(custom_teleop)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(wasd_teleop src/wasd_teleop.cpp)
target_link_libraries(wasd_teleop PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
)

install(TARGETS
  wasd_teleop
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
