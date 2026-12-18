cmake_minimum_required(VERSION 3.15)
project(ping360_sonar)

option(PING360_CPP ON)

find_package(ament_cmake_auto REQUIRED)
find_package(ament_cmake_python REQUIRED)

message(STATUS "PKG=${PROJECT_NAME} DIR=${CMAKE_CURRENT_LIST_DIR} PING360_CPP='${PING360_CPP}'")
if(${PING360_CPP})
  message(FATAL_ERROR "am I here? $CMAKE_CURRENT_LIST_DIR")

  set(CMAKE_CXX_STANDARD 17)

  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
  endif()

  ament_auto_find_build_dependencies()

  # find_package(rclcpp REQUIRED)
  # find_package(std_msgs REQUIRED)
  # find_package(sensor_msgs REQUIRED)
  # find_package(ping360_sonar_msgs REQUIRED)
  # find_package(image_transport REQUIRED)

  # build BlueRobotics' ping-cpp  standalone
  add_subdirectory(src)

  # main code is a node class + standalone executable
  ament_auto_add_executable(ping360_node src/ping360_node.cpp src/ping360.cpp src/sonar_interface.cpp src/sector.cpp)
  # avoid this warning from BlueRobotics' ping-cpp
  target_compile_options(ping360_node PRIVATE "-Wno-unused-function")
  if(REAL_SONAR)
      target_compile_definitions(ping360_node PUBLIC REAL_SONAR)
  endif()
  target_include_directories(ping360_node PRIVATE include src/ping-cpp/src)
  target_link_libraries(ping360_node ping-cpp)

install(TARGETS ping-cpp
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

endif()
  
# Install
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS src/ping360.py DESTINATION lib/${PROJECT_NAME})
#install(DIRECTORY python/ping360_sonar DESTINATION lib/${PROJECT_NAME})


ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
