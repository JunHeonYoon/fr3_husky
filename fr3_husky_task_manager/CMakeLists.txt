cmake_minimum_required(VERSION 3.10)
project(task_manager)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/collect_joint_data.py
  scripts/run_validation.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
