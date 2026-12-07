cmake_minimum_required(VERSION 3.8)
project(car_drone_sim)

find_package(ament_cmake REQUIRED)

# The simulation project (worlds/, car_drone/, plugins/) is the sibling folder src/car_drone_joint_test.
# Resolve symlinks (a workspace may link to this package) and remember the real path.
get_filename_component(PKG_REAL "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(CAR_DRONE_DIR "${PKG_REAL}/../car_drone_joint_test" ABSOLUTE)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/project_dir.txt" "${CAR_DRONE_DIR}")
message(STATUS "car_drone_sim: simulation project = ${CAR_DRONE_DIR}")

install(FILES "${CMAKE_CURRENT_BINARY_DIR}/project_dir.txt" DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/fc_bridge.py DESTINATION lib/${PROJECT_NAME})

ament_package()
