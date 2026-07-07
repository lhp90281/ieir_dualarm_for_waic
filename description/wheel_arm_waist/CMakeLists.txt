cmake_minimum_required(VERSION 3.8)
project(wheel_arm_waist)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes mjcf urdf
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY ../dual_arm_support/meshes/
  DESTINATION share/${PROJECT_NAME}/meshes
  PATTERN "base_link.STL" EXCLUDE
)

install(PROGRAMS scripts/generate_waist_dual_arm_mjcf.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
