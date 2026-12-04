cmake_minimum_required(VERSION 3.0.2)
project(hex_se3)

find_package(catkin REQUIRED COMPONENTS hex_kinematic map_robot_voxles)
catkin_python_setup()
catkin_package(CATKIN_DEPENDS hex_kinematic map_robot_voxles)

catkin_install_python(PROGRAMS
  scripts/keyboard_pose_labeler.py
  scripts/optimize_path.py
  scripts/se3_animation_vis.py
  scripts/se3_static_vis.py
  scripts/full_traj_robot_vis.py
  scripts/view_path.py
  scripts/get_initial_path.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config data
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(tests)
endif()
