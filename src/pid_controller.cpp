// tello_pilot pid_controller.cpp
//
// Looks up the transform between the camera center frame and the AR marker
// frame and publishes an xy velocity command (/pid_vel) that moves the
// drone over the marker.

#include <chrono>
#include <functional>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include "pid_controller.hpp"

using namespace std::chrono_literals;

class PidVelPublisher : public rclcpp::Node
{
public:
  PidVelPublisher()
  : Node("pid_controller"),
    pid_x_(0.55, 0.0, 0.0),
    pid_y_(0.55, 0.0, 0.0)
  {
    // [API] create_publisher<MsgT>(topic, qos)
    //   qos given as an int = history depth (KEEP_LAST, RELIABLE, VOLATILE).
    //   "pid_vel" has no leading '/', so it is resolved in the node namespace
    //   (= "/pid_vel" when no namespace is set).
    publisher_ = create_publisher<geometry_msgs::msg::Twist>("pid_vel", 10);

    // [API] tf2_ros::Buffer(clock)  stores received TFs (default cache: 10 s).
    // [API] tf2_ros::TransformListener(buffer)  subscribes to /tf and /tf_static
    //   and fills the buffer. It must stay alive (kept as a member), otherwise
    //   the buffer stops receiving TFs.
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // [API] create_wall_timer(period, callback)
    //   uses the wall (system) clock: ignores use_sim_time.
    //   100ms is a std::chrono literal (needs `using namespace std::chrono_literals`).
    timer_ = create_wall_timer(100ms, std::bind(&PidVelPublisher::timerCallback, this));
  }

private:
  void timerCallback()
  {
    geometry_msgs::msg::Twist pid_vel;  // all zero by default

    try {
      // target: marker frame, source: camera center frame
      // [API] lookupTransform(target_frame, source_frame, time)
      //   returns the transform that converts data expressed in source_frame
      //   into target_frame. Equivalently, translation/rotation = pose of
      //   source_frame (camera center) seen from target_frame (marker).
      //   tf2::TimePointZero = "latest available", even if it is old.
      //   Throws tf2::TransformException (LookupException,
      //   ConnectivityException, ExtrapolationException, ...) on failure.
      // MEMO: translation here is in [100 * pixel], not [m]
      //       (see ar_detector_tf2.cpp and the launch file).
      auto t_tello = tf_buffer_->lookupTransform(
        "marker_23_frame", "camera_center_frame", tf2::TimePointZero);

      // TODO: check the stamp of the transform (stale TF is still used now)

      // 0.1: timer period [s], 4.0: heuristic normalization [100 * pixel]
      pid_vel.linear.x = pid_x_.compute(t_tello.transform.translation.x, 0.0, 0.1) / 4.0;
      pid_vel.linear.y = pid_y_.compute(t_tello.transform.translation.y, 0.0, 0.1) / 4.0;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(
        get_logger(),
        "Could not transform from camera_center_frame to marker_23_frame: %s", ex.what());
    }

    // NOTE: same as the original code: |v| > 0.8 becomes 0.5
    // MEMO: this is not a normal clamp. Values in (0.5, 0.8] pass through,
    //       but values above 0.8 drop to 0.5 (output is not monotonic).
    //       A normal clamp would be std::clamp(v, -0.5, 0.5).
    if (pid_vel.linear.x > 0.8) {pid_vel.linear.x = 0.5;}
    if (pid_vel.linear.x < -0.8) {pid_vel.linear.x = -0.5;}
    if (pid_vel.linear.y > 0.8) {pid_vel.linear.y = 0.5;}
    if (pid_vel.linear.y < -0.8) {pid_vel.linear.y = -0.5;}

    publisher_->publish(pid_vel);
  }

  PIDController pid_x_;
  PIDController pid_y_;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PidVelPublisher>());
  rclcpp::shutdown();
  return 0;
}
