cmake_minimum_required(VERSION 3.16)
project(mobile_manipulator)
find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(out ${CMAKE_CURRENT_BINARY_DIR}/description)
add_custom_command(OUTPUT ${out}/robot.urdf ${out}/lab.sdf ${out}/base.sdf
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/generate.py ${out}
  DEPENDS generate.py models/wildthumper/model.sdf VERBATIM)
add_custom_target(description ALL DEPENDS ${out}/robot.urdf ${out}/lab.sdf ${out}/base.sdf)
install(DIRECTORY launch models rviz ${out} DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/arm.py scripts/check_motion.py DESTINATION lib/${PROJECT_NAME})
ament_package()
