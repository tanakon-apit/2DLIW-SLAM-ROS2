cmake_minimum_required(VERSION 3.8)
project(lvio_2d)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_definitions(NDEBUG)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc highgui video calib3d features2d)
find_package(Eigen3 3.4.0 EXACT REQUIRED)
# Some Eigen config packages expose only the modern mixed-case version variable,
# while Ceres 2.0 still validates the legacy uppercase spelling.
if(NOT EIGEN3_VERSION_STRING AND Eigen3_VERSION)
  set(EIGEN3_VERSION_STRING "${Eigen3_VERSION}")
endif()
find_package(Ceres 2 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

set(ROS_DEPENDENCIES
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
  builtin_interfaces
  cv_bridge
  image_transport
  tf2_ros
  tf2_geometry_msgs
)

add_library(utilies STATIC
  src/utilies/common.cpp
  src/utilies/params.cpp
  src/utilies/visualization.cpp
)
target_include_directories(utilies PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(utilies PUBLIC
  Ceres::ceres
  Eigen3::Eigen
  ${OpenCV_LIBS}
  yaml-cpp
  Threads::Threads
)
ament_target_dependencies(utilies PUBLIC ${ROS_DEPENDENCIES})

add_library(trajectory STATIC
  src/trajectory/trajectory.cpp
  src/trajectory/camera_manager.cpp
  src/trajectory/laser_manager.cpp
  src/trajectory/keyframe_manager.cpp
  src/factor/solver.cpp
)
target_include_directories(trajectory PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(trajectory PUBLIC
  utilies
  Ceres::ceres
  Eigen3::Eigen
  ${OpenCV_LIBS}
  Threads::Threads
)
ament_target_dependencies(trajectory PUBLIC ${ROS_DEPENDENCIES})

add_executable(lvio_2d_node src/lvio_2d_node.cpp)
target_include_directories(lvio_2d_node PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(lvio_2d_node PUBLIC
  trajectory
  utilies
  Ceres::ceres
  Eigen3::Eigen
  ${OpenCV_LIBS}
  yaml-cpp
  Threads::Threads
)
ament_target_dependencies(lvio_2d_node PUBLIC ${ROS_DEPENDENCIES})

install(TARGETS lvio_2d_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE README.md DESTINATION share/${PROJECT_NAME})

ament_package()
