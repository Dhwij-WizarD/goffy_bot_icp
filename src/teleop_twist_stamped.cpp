#include "goffy_bot_icp/teleop_twist_stamped.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <unistd.h>

using namespace std::chrono_literals;

TeleopTwistStamped::TeleopTwistStamped() : Node("teleop_twist_stamped") {
  this->declare_parameter<std::string>("frame_id", "base_link");
  this->declare_parameter<double>("linear_step", 0.1);
  this->declare_parameter<double>("angular_step", 0.2);

  frame_id_ = this->get_parameter("frame_id").as_string();
  linear_step_ = this->get_parameter("linear_step").as_double();
  angular_step_ = this->get_parameter("angular_step").as_double();

  publisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
      "/diff_drive_base_controller/cmd_vel", 10);

  timer_ = this->create_wall_timer(
      50ms, std::bind(&TeleopTwistStamped::timer_callback, this));

  configure_terminal();
  print_instructions();
}

TeleopTwistStamped::~TeleopTwistStamped() { restore_terminal(); }

void TeleopTwistStamped::configure_terminal() {
  tcgetattr(STDIN_FILENO, &orig_termios_);
  struct termios raw = orig_termios_;
  raw.c_lflag &= ~(ICANON | ECHO);
  raw.c_cc[VMIN] = 0;
  raw.c_cc[VTIME] = 0;
  tcsetattr(STDIN_FILENO, TCSANOW, &raw);
}

void TeleopTwistStamped::restore_terminal() {
  tcsetattr(STDIN_FILENO, TCSANOW, &orig_termios_);
}

void TeleopTwistStamped::print_instructions() {
  std::cout << "\n----------------------------------------\n"
            << "ROS 2 TwistStamped Teleop Keyboard\n"
            << "----------------------------------------\n"
            << "Moving around:\n"
            << "   w : + linear x\n"
            << "   s : - linear x\n"
            << "   a : + angular z\n"
            << "   d : - angular z\n"
            << "   x / space : force stop (zero velocities)\n"
            << "   q : quit\n"
            << "----------------------------------------\n"
            << "Linear step: " << linear_step_
            << " | Angular step: " << angular_step_ << "\n"
            << "----------------------------------------\n";
}

void TeleopTwistStamped::timer_callback() {
  char c = 0;
  if (read(STDIN_FILENO, &c, 1) > 0) {
    bool updated = true;
    switch (c) {
    case 'w':
    case 'W':
      linear_x_ += linear_step_;
      break;
    case 's':
    case 'S':
      linear_x_ -= linear_step_;
      break;
    case 'a':
    case 'A':
      angular_z_ += angular_step_;
      break;
    case 'd':
    case 'D':
      angular_z_ -= angular_step_;
      break;
    case 'x':
    case 'X':
    case ' ':
      linear_x_ = 0.0;
      angular_z_ = 0.0;
      break;
    case 'q':
    case 'Q':
      std::cout << "\nQuitting teleop...\n";
      rclcpp::shutdown();
      return;
    default:
      updated = false;
      break;
    }

    if (updated) {
      printf("\rCurrent -> Linear X: %6.2f m/s | Angular Z: %6.2f rad/s   ",
             linear_x_, angular_z_);
      fflush(stdout);
    }
  }

  auto msg = geometry_msgs::msg::TwistStamped();
  msg.header.stamp = this->get_clock()->now();
  msg.header.frame_id = frame_id_;
  msg.twist.linear.x = linear_x_;
  msg.twist.angular.z = angular_z_;

  publisher_->publish(msg);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TeleopTwistStamped>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
