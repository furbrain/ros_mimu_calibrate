cmake_minimum_required(VERSION 3.8)
project(mimu_calibrate)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}  -Wall -O3 -fPIC")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -O3 -fPIC")

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

# --- C++ node ---
add_executable(collate_node src/collate_node.cpp)
add_executable(rectify_node src/rectify_node.cpp)

target_compile_features(collate_node PUBLIC cxx_std_17)
target_compile_features(rectify_node PUBLIC cxx_std_17)

ament_target_dependencies(collate_node
  rclcpp
  sensor_msgs
  std_msgs
  std_srvs
  geometry_msgs
  message_filters
)

ament_target_dependencies(rectify_node
  rclcpp sensor_msgs std_srvs geometry_msgs
)
target_link_libraries(rectify_node
  Eigen3::Eigen
  yaml-cpp
)


install(TARGETS collate_node rectify_node
  DESTINATION lib/${PROJECT_NAME}
)

# --- Python nodes ---
# Installs the package so 'import mimu_calibrate' works from Python nodes
ament_python_install_package(${PROJECT_NAME})

# Install each Python node as a runnable script
install(PROGRAMS
  scripts/calibrate
  scripts/cloud_scale
  scripts/rectify
  scripts/variance
  scripts/scaled_marker
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()
