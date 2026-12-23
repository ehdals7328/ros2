#ifndef ARITHMETIC__ARGUMENT_HPP_
#define ARITHMETIC__ARGUMENT_HPP_

#include "rclcpp/rclcpp.hpp"
#include "msg_srv_action_interface_example/msg/arithmetic_argument.hpp"


class Argument : public rclcpp::Node
{
public:
  using ArithmeticArgument = msg_srv_action_interface_example::msg::ArithmeticArgument;

  explicit Argument(const rclcpp::NodeOptions & node_options = rclcpp::NodeOptions());
  // explicit: 이 생성자를 자동(암시적) 형 변환에 쓰지 마라
  // 빼면? -> Argument를 받는 함수에 실수로 NodeOptions를 넣었을 때,
  //          컴파일러가 임의로 Argument 노드 객체를 하나 더 만들어서 넣어버림
  virtual ~Argument();
  // 가상 소멸자를 선언, 자식 소멸자 -> 부모 소멸자 -> 최상위 소멸자 순서대로 정리
private:
  void publish_random_arithmetic_arguments();
  void update_parameter();

  float min_random_num_;
  float max_random_num_;

  rclcpp::Publisher<ArithmeticArgument>::SharedPtr arithmetic_argument_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<rcl_interfaces::msg::ParameterEvent>::SharedPtr parameter_event_sub_;
  rclcpp::AsyncParametersClient::SharedPtr parameters_client_;
};

#endif  // ARITHMETIC__ARGUMENT_HPP_