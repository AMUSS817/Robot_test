cmake_minimum_required(VERSION 3.0.2)
project(prelim_ros_tasks)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  message_generation
)

add_service_files(
  FILES
  CityInfo.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime rospy std_msgs geometry_msgs nav_msgs
)

catkin_install_python(PROGRAMS
  scripts/city_info_server.py
  scripts/city_info_client.py
  scripts/turtle_run_driver.py
  scripts/auto_map_save.py
  scripts/draw_ma_nav.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
