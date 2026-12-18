cmake_minimum_required(VERSION 3.8)
project(openmanipulator_diagnostics)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(dynamixel_sdk REQUIRED)

set(DIAGNOSTICS
    hw_torque_probe_node
    hw_pid_probe_node
    hw_pid_multi_node
    hw_angle_monitor_node
)

foreach(node IN LISTS DIAGNOSTICS)
    add_executable(${node} src/${node}.cpp)
    ament_target_dependencies(${node} rclcpp)
    target_include_directories(${node} PRIVATE ${dynamixel_sdk_INCLUDE_DIRS})
    target_link_libraries(${node} ${dynamixel_sdk_LIBRARIES})
    target_compile_features(${node} PUBLIC cxx_std_17)
endforeach()

install(TARGETS ${DIAGNOSTICS} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
