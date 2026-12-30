cmake_minimum_required(VERSION 3.8)
project(highlevel_interfaces)

# find dependencies
# find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED) # the package that generates message code from msg/srv files:

# Generate a list of msg/srv
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/Move2d.srv"
  "srv/Move3d.srv"
  "srv/SetKD.srv"
  "action/PoseCommand.action"
)

# Export runtime so other packages (and this one at run time) can use the types
ament_export_dependencies(rosidl_default_runtime)

ament_package()
