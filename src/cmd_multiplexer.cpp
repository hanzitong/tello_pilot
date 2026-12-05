// tello_pilot cmd_multiplexer.cpp
//
// Selects the velocity command sent to the Tello (/cmd_vel) from the
// joystick (manual) or the PID controller (/pid_vel, auto) every 100 ms.

#include <chrono>
#include <functional>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <geometry_msgs/msg/twist.hpp>

using namespace std::chrono_literals;

class CmdMultiplexer : public rclcpp::Node
{
public:
  CmdMultiplexer()
  : Node("cmd_multiplexer")
  {
    // [API] create_subscription<MsgT>(topic, qos, callback)
    //   qos as int = history depth. callback receives MsgT::SharedPtr.
    //   std::bind(&Class::method, this, std::placeholders::_1) turns a member
    //   function into a callable that takes one argument (the message).
    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      "joy", 10, std::bind(&CmdMultiplexer::joyCallback, this, std::placeholders::_1));
    pid_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "pid_vel", 10, std::bind(&CmdMultiplexer::pidCallback, this, std::placeholders::_1));
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    timer_ = create_wall_timer(100ms, std::bind(&CmdMultiplexer::timerCallback, this));
  }

private:
  void joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    last_joy_ = *msg;
    got_joy_ = true;
  }

  // If /pid_vel stops, the last received value keeps being used.
  void pidCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_pid_ = *msg;
  }

  void timerCallback()
  {
    // [API] geometry_msgs::msg::Twist
    //   linear  (x, y, z): velocity, [m/s] by ROS convention
    //   angular (x, y, z): angular velocity, [rad/s] by ROS convention
    //   All fields are 0.0 after default construction.
    // MEMO: tello_driver converts Twist to the Tello "rc" command; values
    //       outside [-1, 1] seemed to be ignored (comment in the original code).
    geometry_msgs::msg::Twist twist;  // all zero by default

    // [API] sensor_msgs::msg::Joy
    //   axes:    std::vector<float>    stick values, usually in [-1.0, 1.0]
    //   buttons: std::vector<int32_t>  1 = pressed, 0 = released
    //   Index -> physical button/stick depends on the controller and driver.
    //   Check with: ros2 topic echo /joy
    // MEMO: joy_node publishes only when the input changes (plus
    //       autorepeat_rate, default 20 Hz), so last_joy_ is "latest state".
    //       There is no timeout: if joy_node dies, the last command is kept.
    //
    // Joy indices used below: buttons[4], buttons[5], axes[0], axes[1], axes[3], axes[4]
    // The size check prevents out-of-range access (crash) with a smaller controller.
    bool joy_ok = got_joy_ && last_joy_.buttons.size() > 5 && last_joy_.axes.size() > 4;

    if (joy_ok) {
      // angular.x / angular.y are ignored by tello_driver, so they stay 0.
      if (last_joy_.buttons[5] == 1) {          // auto mode (PID)
        twist.linear.x = last_pid_.linear.x;
        twist.linear.y = last_pid_.linear.y;
        twist.angular.z = last_pid_.angular.z;
      } else if (last_joy_.buttons[4] == 1) {   // fly forward at constant speed
        twist.linear.x = 0.5;
      } else {                                  // manual mode
        twist.linear.x = last_joy_.axes[4];
        twist.linear.y = last_joy_.axes[3];
        twist.angular.z = last_joy_.axes[0];
      }
      twist.linear.z = last_joy_.axes[1];       // altitude is always manual
    }

    cmd_vel_pub_->publish(twist);
  }

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr pid_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  sensor_msgs::msg::Joy last_joy_;
  geometry_msgs::msg::Twist last_pid_;
  bool got_joy_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdMultiplexer>());
  rclcpp::shutdown();
  return 0;
}
