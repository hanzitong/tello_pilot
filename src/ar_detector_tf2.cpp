// tello_pilot ar_detector_tf2.cpp  (built as the "ar_detector" executable)
//
// Detects an ArUco marker in /cam_image_raw and
//   - broadcasts TF: camera_cv_frame -> marker_<id>_frame
//   - publishes /land_direction (Vector3Stamped)
//   - publishes /image_ar (annotated image)

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>

class ArucoDetectorNode : public rclcpp::Node
{
public:
  ArucoDetectorNode()
  : Node("ar_detector")
  {
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/cam_image_raw", 10,
      std::bind(&ArucoDetectorNode::imageCallback, this, std::placeholders::_1));
    image_pub_ = create_publisher<sensor_msgs::msg::Image>("/image_ar", 10);
    land_direction_pub_ =
      create_publisher<geometry_msgs::msg::Vector3Stamped>("/land_direction", 10);

    dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    parameters_ = cv::aruco::DetectorParameters::create();
  }

private:
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    cv::Mat image = cv_bridge::toCvCopy(msg, "bgr8")->image;

    // image center [pixel]
    const int cx = image.cols / 2;
    const int cy = image.rows / 2;

    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    cv::aruco::detectMarkers(image, dictionary_, corners, ids, parameters_);

    // Only the first detected marker is used.
    if (!ids.empty()) {
      // marker center [pixel]
      const auto & c = corners[0];
      const int marker_x = cvRound((c[0].x + c[1].x + c[2].x + c[3].x) * 0.25);
      const int marker_y = cvRound((c[0].y + c[1].y + c[2].y + c[3].y) * 0.25);

      // Camera calibration is skipped (identity matrix, no distortion).
      const cv::Mat camera_matrix = cv::Mat::eye(3, 3, CV_64F);
      const cv::Mat dist_coeffs = cv::Mat::zeros(5, 1, CV_64F);
      const double marker_length = 0.5;  // [m] (test marker: 0.03)

      std::vector<cv::Vec3d> rvecs, tvecs;
      cv::aruco::estimatePoseSingleMarkers(
        corners, marker_length, camera_matrix, dist_coeffs, rvecs, tvecs);

      /* BE CAREFUL !!!  by Han Zitong :
       When we use this system in the intended way,
       the camera_frame and aruco_marker frame are placed flipped position for each other,
       so x and z axis look like inversed in only 2D image (It's not a bug).
       When we convert 3D pose to 2D pose, x-axis will be flipped !!
       For avoiding tf confusion, I registered tf in the correct 3D frame translation.
       This isn't a bug but when we control drone in 2D PID, flipped x causes sign problem.
       Please keep it in your mind !!
      */

      // ---- TF: camera_cv_frame -> marker_<id>_frame ----
      geometry_msgs::msg::TransformStamped tf_ar;
      tf_ar.header.stamp = msg->header.stamp;
      tf_ar.header.frame_id = "camera_cv_frame";
      tf_ar.child_frame_id = "marker_" + std::to_string(ids[0]) + "_frame";  // test marker: 23
      tf_ar.transform.translation.x = marker_x / 100.0;  // [100 * pixel]
      tf_ar.transform.translation.y = marker_y / 100.0;  // [100 * pixel]
      tf_ar.transform.translation.z = 0.0;

      // rotation: marker pose flipped 180 deg around its x-axis
      cv::Mat R_ar;
      cv::Rodrigues(rvecs[0], R_ar);
      const cv::Mat R_x180 = (cv::Mat_<double>(3, 3) <<
        1, 0, 0,
        0, -1, 0,
        0, 0, -1);
      const cv::Mat R = R_ar * R_x180;
      const tf2::Matrix3x3 tf_R(
        R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
        R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
        R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
      tf2::Quaternion q;
      tf_R.getRotation(q);
      tf_ar.transform.rotation = tf2::toMsg(q);

      tf_broadcaster_->sendTransform(tf_ar);

      // ---- /land_direction ----
      // NOTE: kept as in the original code. translation is [100 * pixel] but
      // cx, cy are [pixel], so the units do not match.
      geometry_msgs::msg::Vector3Stamped land_dir;
      land_dir.header.stamp = msg->header.stamp;
      land_dir.header.frame_id = "camera_center_frame";
      land_dir.vector.x = -1.0 * (tf_ar.transform.translation.x - cx);
      land_dir.vector.y = -1.0 * (tf_ar.transform.translation.y - cy);
      land_dir.vector.z = 0.0;
      land_direction_pub_->publish(land_dir);

      // ---- drawing ----
      // marker axes
      cv::aruco::drawAxis(
        image, camera_matrix, dist_coeffs, rvecs[0], tvecs[0],
        static_cast<float>(marker_length * 0.5));

      // arrow from the image center to the marker center [pixel]
      cv::arrowedLine(
        image, cv::Point(cx, cy), cv::Point(marker_x, marker_y),
        cv::Scalar(100, 20, 200), 3, cv::LINE_8, 0, 0.1);

      // boxes around all detected markers
      for (const auto & mc : corners) {
        for (int k = 0; k < 4; ++k) {
          cv::line(image, mc[k], mc[(k + 1) % 4], cv::Scalar(255, 255, 0), 7);
        }
      }
    }

    // red cross at the image center
    cv::line(image, {cx - 10, cy}, {cx + 10, cy}, {0, 0, 255}, 2);
    cv::line(image, {cx, cy - 10}, {cx, cy + 10}, {0, 0, 255}, 2);

    image_pub_->publish(*cv_bridge::CvImage(msg->header, "bgr8", image).toImageMsg());
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr land_direction_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> parameters_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArucoDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
