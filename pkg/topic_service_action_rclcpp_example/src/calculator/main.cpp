#include <cstdio>
#include <memory>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rcutils/cmdline_parser.h"

#include "calculator/calculator.hpp"

void print_help()
{
  printf("For calculator node:\n");
  printf("node_name [-h]\n");
  printf("Options:\n");
  printf("\t-h Help           : Print this help function.\n");
}

int main(int argc, char * argv[])
{
  if (rcutils_cli_option_exist(argv, argv + argc, "-h")) {
    print_help();
    return 0;
  }

  rclcpp::init(argc, argv);

  auto calculator = std::make_shared<Calculator>();

  // 단일 스레드(rclcpp::spin) 대신 MultiThreadedExecutor 사용
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(calculator);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
