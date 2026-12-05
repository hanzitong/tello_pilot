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

    // [API] getPredefinedDictionary(DICT_4X4_50)
    //   4x4-bit markers, ids 0..49. Must match the dictionary used to print
    //   the marker (script/gen_ar.py).
    // [API] DetectorParameters::create()
    //   OpenCV <= 4.6 API (ROS 2 Humble / Ubuntu 22.04 ships 4.5.4).
    //   Removed in OpenCV 4.7+: there use cv::aruco::DetectorParameters() and
    //   cv::aruco::ArucoDetector instead.
    dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    parameters_ = cv::aruco::DetectorParameters::create();
  }

private:
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    // [API] cv_bridge::toCvCopy(msg, encoding)
    //   deep-copies the ROS image into a cv::Mat (converted to "bgr8" if
    //   needed), so it is safe to draw on it. Returns CvImagePtr; ->image is the Mat.
    cv::Mat image = cv_bridge::toCvCopy(msg, "bgr8")->image;

    // image center [pixel]  (cols = width, rows = height)
    const int cx = image.cols / 2;
    const int cy = image.rows / 2;

    // [API] cv::aruco::detectMarkers(image, dictionary, corners, ids, params)
    //   ids[i]     : id of the i-th detected marker
    //   corners[i] : its 4 corners in pixels, order = top-left, top-right,
    //                bottom-right, bottom-left (clockwise, in the marker's
    //                own orientation, not the image orientation)
    //   ids and corners are empty when nothing is detected.
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    cv::aruco::detectMarkers(image, dictionary_, corners, ids, parameters_);

    // Only the first detected marker is used.
    if (!ids.empty()) {
      // marker center [pixel] = average of the 4 corners
      // [API] cvRound(x): rounds to the nearest int
      const auto & c = corners[0];
      const int marker_x = cvRound((c[0].x + c[1].x + c[2].x + c[3].x) * 0.25);
      const int marker_y = cvRound((c[0].y + c[1].y + c[2].y + c[3].y) * 0.25);

      // Camera calibration is skipped (identity matrix, no distortion).
      const cv::Mat camera_matrix = cv::Mat::eye(3, 3, CV_64F);
      const cv::Mat dist_coeffs = cv::Mat::zeros(5, 1, CV_64F);
      const double marker_length = 0.5;  // [m] (test marker: 0.03)

      // [API] estimatePoseSingleMarkers(corners, marker_length, K, dist, rvecs, tvecs)
      //   pose of each marker in the CAMERA frame (OpenCV camera frame:
      //   x right, y down, z forward).
      //   rvecs[i]: rotation vector (axis * angle [rad]), see cv::Rodrigues
      //   tvecs[i]: translation, same unit as marker_length ([m] here)
      // MEMO: with the identity camera matrix (focal length = 1 px) the
      //       tvecs are not physically meaningful. rvecs (orientation) go
      //       into the TF; tvecs are used only for drawing the axes.
      // MEMO: deprecated in OpenCV 4.7+ (use cv::solvePnP).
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
      // MEMO: pid_controller looks up only "marker_23_frame". A marker with
      //       another id is broadcast but not used for control.
      // MEMO: translation is the marker center in [100 * pixel]
      //       (e.g. 640 px -> 6.4), not a 3D position in [m].
      tf_ar.transform.translation.x = marker_x / 100.0;  // [100 * pixel]
      tf_ar.transform.translation.y = marker_y / 100.0;  // [100 * pixel]
      tf_ar.transform.translation.z = 0.0;

      // rotation: marker pose flipped 180 deg around its x-axis
      // [API] cv::Rodrigues(src, dst)
      //   3x1 rotation vector -> 3x3 rotation matrix (and the reverse).
      cv::Mat R_ar;
      cv::Rodrigues(rvecs[0], R_ar);
      // [API] cv::Mat_<double>(rows, cols) << ...  fills values row by row
      const cv::Mat R_x180 = (cv::Mat_<double>(3, 3) <<
        1, 0, 0,
        0, -1, 0,
        0, 0, -1);
      // MEMO: R_ar * R_x180 (multiply on the right) = rotate around the
      //       marker's OWN x-axis. R_x180 * R_ar would rotate around the
      //       camera's x-axis instead.
      const cv::Mat R = R_ar * R_x180;
      // [API] tf2::Matrix3x3(m00, m01, m02, m10, ..., m22): 9 values, row-major
      // [API] Matrix3x3::getRotation(q): rotation matrix -> quaternion
      // [API] tf2::toMsg(tf2::Quaternion) -> geometry_msgs::msg::Quaternion
      //   (needs <tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
      const tf2::Matrix3x3 tf_R(
        R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
        R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
        R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
      tf2::Quaternion q;
      tf_R.getRotation(q);
      tf_ar.transform.rotation = tf2::toMsg(q);

      // [API] TransformBroadcaster::sendTransform(tf)
      //   publishes to /tf (dynamic TF). header.frame_id = parent,
      //   child_frame_id = child. The stamp is copied from the camera image.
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
      // MEMO: OpenCV colors are BGR, not RGB. cv::Scalar(B, G, R).
      //       (255, 255, 0) = cyan, (0, 0, 255) = red, (100, 20, 200) = purple-red.

      // marker axes
      // [API] cv::aruco::drawAxis(image, K, dist, rvec, tvec, length)
      //   x = red, y = green, z = blue. length in the same unit as tvec.
      //   Removed in OpenCV 4.7+: use cv::drawFrameAxes (same arguments).
      cv::aruco::drawAxis(
        image, camera_matrix, dist_coeffs, rvecs[0], tvecs[0],
        static_cast<float>(marker_length * 0.5));

      // arrow from the image center to the marker center [pixel]
      // [API] cv::arrowedLine(img, from, to, color, thickness, line_type, shift, tip_length)
      //   shift = number of fractional bits in the points (0 = integer pixels)
      //   tip_length = arrow head size relative to the arrow length (0.1 = 10 %)
      cv::arrowedLine(
        image, cv::Point(cx, cy), cv::Point(marker_x, marker_y),
        cv::Scalar(100, 20, 200), 3, cv::LINE_8, 0, 0.1);

      // boxes around all detected markers
      // [API] cv::line(img, p1, p2, color, thickness)
      for (const auto & mc : corners) {
        for (int k = 0; k < 4; ++k) {
          cv::line(image, mc[k], mc[(k + 1) % 4], cv::Scalar(255, 255, 0), 7);
        }
      }
    }

    // red cross at the image center
    cv::line(image, {cx - 10, cy}, {cx + 10, cy}, {0, 0, 255}, 2);
    cv::line(image, {cx, cy - 10}, {cx, cy + 10}, {0, 0, 255}, 2);

    // [API] cv_bridge::CvImage(header, encoding, mat).toImageMsg()
    //   cv::Mat -> sensor_msgs::msg::Image (shared_ptr, so dereference with *)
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
