cmake_minimum_required(VERSION 3.16)
project(drone_arm_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)

include_directories(include)

file(GLOB all_SRCS
        "include/*.h"
        "include/*.hpp"
        "src/*.cpp"
        "src/*.c"
        )

add_executable(drone_arm_node src/drone_arm_node.cpp)
target_compile_features(drone_arm_node PUBLIC cxx_std_17)
ament_target_dependencies(drone_arm_node rclcpp px4_msgs)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS drone_arm_node DESTINATION lib/${PROJECT_NAME})


ament_package()
