cmake_minimum_required(VERSION 3.8)
project(potential_field)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(highlevel_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
add_executable(potential_field_task src/potential_field_task.cpp)
ament_target_dependencies(potential_field_task rclcpp sensor_msgs std_srvs geometry_msgs std_msgs highlevel_interfaces)
# 4) Make sure the client can find the generated headers DURING THE BUILD
#    (they are created under build/second_pkg/rosidl_generator_cpp)
#target_include_directories(client PUBLIC
#  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>
#  $<INSTALL_INTERFACE:include>
#)
add_executable(potential_field_joint src/potential_field_joint.cpp)
ament_target_dependencies(potential_field_joint rclcpp sensor_msgs std_srvs geometry_msgs std_msgs highlevel_interfaces)

add_executable(potential_field_action_server src/potential_field_action_server.cpp)
ament_target_dependencies(potential_field_action_server rclcpp sensor_msgs std_srvs rclcpp_action geometry_msgs std_msgs highlevel_interfaces)

add_executable(final_client src/final_client.cpp)
ament_target_dependencies(final_client rclcpp sensor_msgs std_srvs rclcpp_action geometry_msgs std_msgs highlevel_interfaces ament_index_cpp control_msgs)


target_link_libraries(final_client
  Eigen3::Eigen 
  yaml-cpp
)

target_link_libraries(potential_field_task
  Eigen3::Eigen
)
target_link_libraries(potential_field_joint
  Eigen3::Eigen
)
target_link_libraries(potential_field_action_server
  Eigen3::Eigen
)

# --- Server ---
#target_include_directories(server PUBLIC
#  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>
#  $<INSTALL_INTERFACE:include>
#)
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS 
  #client 
  #server
  potential_field_action_server
  potential_field_joint
  potential_field_task
  final_client
  DESTINATION lib/${PROJECT_NAME})

ament_package()
