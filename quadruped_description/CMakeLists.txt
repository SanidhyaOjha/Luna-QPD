cmake_minimum_required(VERSION 3.8)
project(quadruped_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
# find_package(ros2_control REQUIRED)
find_package(ros_gz_sim REQUIRED)
find_package(rosidl_default_generators REQUIRED)

ament_export_dependencies(rclcpp rclpy)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

install(
  DIRECTORY urdf meshes rviz launch config
  DESTINATION share/${PROJECT_NAME}/
)

install(PROGRAMS 
  python/joint_states_modifier/joint_publisher.py
  python/joint_states_modifier/control_publisher.py
  python/joint_states_modifier/gazebo_joint_states_modifier.py
  python/joint_states_modifier/gui_to_gazebo_mod.py
  python/joint_states_modifier/control_angles_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

rosidl_generate_interfaces(${PROJECT_NAME}
  "interfaces/msg/SingleLegJointState.msg"
  "interfaces/msg/LegJointStates.msg"
)


ament_package()
