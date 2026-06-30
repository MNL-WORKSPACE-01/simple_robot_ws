cmake_minimum_required(VERSION 3.8)
project(patrol_arm)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)

# action/ArmTask.action needs rosidl generation, which ament_python packages
# cannot do on their own - this package is ament_cmake + ament_cmake_python
# so it can host both the action and the rest of the python package in one
# place, matching the requested layout (action/ as a sibling of patrol_arm/).
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ArmTask.action"
  DEPENDENCIES action_msgs
)

# rosidl_generate_interfaces() already calls ament_python_install_package()
# once for ${PROJECT_NAME} (to install the generated patrol_arm.action python
# bindings) - calling it again ourselves would collide on the same target
# name. Instead, merge our own hand-written patrol_arm/ python sources into
# that same install destination with a plain install(DIRECTORY).
install(
  DIRECTORY ${PROJECT_NAME}/
  DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}"
  PATTERN "*.pyc" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)

# ament_cmake_python installs the python package itself but, unlike
# ament_python's setup.py, doesn't wire up console_scripts - install the
# thin scripts/ wrappers as the `ros2 run patrol_arm <name>` executables.
install(PROGRAMS
  scripts/arm_driver_node
  scripts/arm_perception_node
  scripts/arm_task_server
  scripts/gui_control
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  urdf
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
