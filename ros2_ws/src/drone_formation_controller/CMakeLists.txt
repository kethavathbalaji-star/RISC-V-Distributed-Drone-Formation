cmake_minimum_required(VERSION 3.8)
project(drone_formation_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Find Gazebo vendor packages
find_package(gz_transport_vendor REQUIRED)
find_package(gz_msgs_vendor REQUIRED)

# Find Gazebo libraries
find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)

# Create executable
add_executable(gazebo_pose_subscriber
  src/gazebo_pose_subscriber.cpp
)

target_compile_features(gazebo_pose_subscriber
  PRIVATE cxx_std_17
)

# Link Gazebo libraries
target_link_libraries(gazebo_pose_subscriber
  PRIVATE
  gz-transport::core
  gz-msgs::core
)

# Install executable
install(TARGETS gazebo_pose_subscriber
  DESTINATION lib/${PROJECT_NAME}
)

# Automatic formation controller
add_executable(gazebo_formation_controller
  src/gazebo_formation_controller.cpp
)

target_compile_features(gazebo_formation_controller
  PRIVATE cxx_std_17
)

target_link_libraries(gazebo_formation_controller
  PRIVATE
  gz-transport::core
  gz-msgs::core
)

install(TARGETS gazebo_formation_controller
  DESTINATION lib/${PROJECT_NAME}
)


# Automatic leader trajectory
add_executable(leader_trajectory
  src/leader_trajectory.cpp
)

target_compile_features(leader_trajectory
  PRIVATE cxx_std_17
)

target_link_libraries(leader_trajectory
  PRIVATE
  gz-transport::core
  gz-msgs::core
)

install(TARGETS leader_trajectory
  DESTINATION lib/${PROJECT_NAME}
)

# Formation controller with velocity feedforward
add_executable(gazebo_feedforward_controller
  src/gazebo_feedforward_controller.cpp
)

target_compile_features(gazebo_feedforward_controller
  PRIVATE cxx_std_17
)

target_link_libraries(gazebo_feedforward_controller
  PRIVATE
  gz-transport::core
  gz-msgs::core
)

install(TARGETS gazebo_feedforward_controller
  DESTINATION lib/${PROJECT_NAME}
)



# PD formation controller with velocity feedforward

add_executable(gazebo_pd_controller
  src/gazebo_pd_controller.cpp
)

target_compile_features(gazebo_pd_controller
  PRIVATE cxx_std_17
)

target_link_libraries(gazebo_pd_controller
  PRIVATE
  gz-transport::core
  gz-msgs::core
)

install(TARGETS gazebo_pd_controller
  DESTINATION lib/${PROJECT_NAME}
)

# Distributed follower controller

add_executable(distributed_follower
  src/distributed_follower.cpp
)

target_compile_features(distributed_follower
  PRIVATE cxx_std_17
)

target_link_libraries(distributed_follower
  PRIVATE
  gz-transport::core
  gz-msgs::core
)

install(TARGETS distributed_follower
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
