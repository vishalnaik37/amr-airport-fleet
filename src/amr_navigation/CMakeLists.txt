cmake_minimum_required(VERSION 3.8)
project(amr_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/prepare_map.py scripts/make_keepout_mask.py scripts/nav2_baseline_test.py scripts/scan_accumulator.py
  scripts/lane_drive.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
