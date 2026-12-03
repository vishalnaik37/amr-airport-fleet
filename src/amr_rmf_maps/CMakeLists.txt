cmake_minimum_required(VERSION 3.8)
project(amr_rmf_maps)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config nav_graphs
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/generate_nav_graph.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
