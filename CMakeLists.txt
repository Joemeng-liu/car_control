cmake_minimum_required(VERSION 3.0.2)
project(my_diffbot)

find_package(catkin REQUIRED COMPONENTS
  urdf xacro gazebo_ros robot_state_publisher tf
)

catkin_package()

install(DIRECTORY urdf launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)