cmake_minimum_required(VERSION 3.0.2)
project(carrier)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  sensor_msgs
  std_msgs
)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS})

add_executable(carrier_node src/carrier_node.cpp)
target_link_libraries(carrier_node ${catkin_LIBRARIES})
