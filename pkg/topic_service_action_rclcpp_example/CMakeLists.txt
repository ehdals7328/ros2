cmake_minimum_required(VERSION 3.8)
project(topic_service_action_rclcpp_example)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(msg_srv_action_interface_example REQUIRED)

include_directories(include)

# 1. 실행 파일 생성 
add_executable(argument src/arithmetic/argument.cpp)
ament_target_dependencies(argument
  rclcpp
  msg_srv_action_interface_example
)

add_executable(operator src/arithmetic/operator.cpp)
ament_target_dependencies(operator
  rclcpp
  msg_srv_action_interface_example
)

add_executable(calculator src/calculator/calculator.cpp src/calculator/main.cpp)
ament_target_dependencies(calculator
  rclcpp
  rclcpp_action
  msg_srv_action_interface_example
)

add_executable(checker src/checker/checker.cpp src/checker/main.cpp)
ament_target_dependencies(checker
  rclcpp
  rclcpp_action
  msg_srv_action_interface_example
)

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

# 2. 빌드된 실행 파일을 install 폴더로 복사
install(TARGETS
  argument
  operator
  calculator
  checker
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch param
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
