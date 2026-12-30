cmake_minimum_required(VERSION 3.8)
project(kinematic_controller)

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
find_package(pinocchio REQUIRED)
#add_executable(client src/service_client.cpp)
#ament_target_dependencies(client rclcpp highlevel_interfaces) 

#add_executable(server src/service_server.cpp)
#ament_target_dependencies(server rclcpp highlevel_interfaces)
add_executable(kinematic_controller src/kinematic_controller.cpp src/my.cpp)
ament_target_dependencies(kinematic_controller rclcpp sensor_msgs std_srvs geometry_msgs std_msgs highlevel_interfaces)
# 4) Make sure the client can find the generated headers DURING THE BUILD
#    (they are created under build/second_pkg/rosidl_generator_cpp)
#target_include_directories(client PUBLIC
#  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>
#  $<INSTALL_INTERFACE:include>
#)
target_link_libraries(kinematic_controller
  Eigen3::Eigen pinocchio::pinocchio
)

target_compile_definitions(kinematic_controller
  PRIVATE COAL_DISABLE_HPP_FCL_WARNINGS
)

# --- Server ---
#target_include_directories(server PUBLIC
#  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>
#  $<INSTALL_INTERFACE:include>
#)
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)


install(TARGETS 
  #client 
  #server
  kinematic_controller  
  DESTINATION lib/${PROJECT_NAME})

ament_package()
