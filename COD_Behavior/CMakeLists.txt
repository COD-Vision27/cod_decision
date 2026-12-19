cmake_minimum_required(VERSION 3.8...3.31)
project(cod_behavior)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rm_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

find_package(auto_aim_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(map_msgs REQUIRED)
find_package(nav2_util REQUIRED)

add_library(decision_logic STATIC
  src/patrol/route.cpp
  src/referee/state.cpp
  src/pursuit/attack_pose_planner.cpp
)
target_include_directories(decision_logic PUBLIC include)
ament_target_dependencies(decision_logic geometry_msgs nav_msgs rm_interfaces)

add_executable(tree_1
  src/main.cpp
  src/runtime/blackboard.cpp
  src/navigation/navigation_nodes.cpp
  src/patrol/patrol_nodes.cpp
  src/referee/referee_nodes.cpp
  src/pursuit/pursuit_nodes.cpp
  src/pursuit/visualization.cpp
)
target_link_libraries(tree_1 decision_logic)

add_executable(test_1 demo/serial/test_GoZone.cpp)
add_executable(test_2 demo/serial/test_OnZone.cpp)
add_executable(test_3 demo/serial/test_LowHp.cpp)
add_executable(test_4 demo/serial/test_Recover.cpp)

add_executable(vision_communication_test demo/vision/vision_communication_test.cpp)
ament_target_dependencies(vision_communication_test
        rclcpp sensor_msgs visualization_msgs geometry_msgs tf2 tf2_geometry_msgs tf2_ros
)

add_executable(vision_test_publisher demo/vision/vision_test_publisher.cpp)
ament_target_dependencies(vision_test_publisher rclcpp sensor_msgs visualization_msgs)

ament_target_dependencies(tree_1
        ament_index_cpp
        auto_aim_interfaces
        nav_msgs
        map_msgs
        nav2_util
        visualization_msgs
        rclcpp
        nav2_msgs
        rclcpp_action
        geometry_msgs
        behaviortree_cpp
        rm_interfaces
        tf2
        tf2_geometry_msgs
        tf2_ros
        behaviortree_ros2
)

set(serial_test_targets test_1 test_2 test_3 test_4)
foreach(target IN LISTS serial_test_targets)
  ament_target_dependencies(${target} rclcpp rm_interfaces)
endforeach()

install(TARGETS tree_1 ${serial_test_targets} vision_communication_test vision_test_publisher
        DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS demo/pursuit_demo.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME pursuit_demo
)

install(DIRECTORY
        launch
        config
        trees
        rviz
        DESTINATION share/${PROJECT_NAME}
        PATTERN "__pycache__" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_decision_logic test/unit/test_decision_logic.cpp)
  if(TARGET test_decision_logic)
    target_link_libraries(test_decision_logic decision_logic)
  endif()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(patrol test/integration/test_patrol.py TIMEOUT 70)
  ament_add_pytest_test(pursuit test/integration/test_pursuit.py TIMEOUT 60)
  # Both trees publish Groot2 data on the same port.
  set_tests_properties(patrol pursuit PROPERTIES RESOURCE_LOCK groot2_port)
endif()

ament_package()
