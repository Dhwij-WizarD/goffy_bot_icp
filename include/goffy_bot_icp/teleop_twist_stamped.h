#ifndef GOFFY_BOT__TELEOP_TWIST_STAMPED_H_
#define GOFFY_BOT__TELEOP_TWIST_STAMPED_H_

#include <string>
#include <termios.h>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

class TeleopTwistStamped : public rclcpp::Node {
public:
  TeleopTwistStamped();
  ~TeleopTwistStamped();

private:
  void configure_terminal();
  void restore_terminal();
  void print_instructions();
  void timer_callback();

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  struct termios orig_termios_;

  std::string frame_id_;
  double linear_step_;
  double angular_step_;
  double linear_x_{0.0};
  double angular_z_{0.0};
};

#endif // GOFFY_BOT__TELEOP_TWIST_STAMPED_H_
