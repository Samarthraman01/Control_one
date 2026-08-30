#include "plate_inspection/plate_inspection_node.hpp"
#include <algorithm>
#include <iterator>

PlateInspectionNode::PlateInspectionNode()
: Node("plate_inspection_node")
{
  subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
    "/test/color/image_raw",
    10,
    std::bind(&PlateInspectionNode::imageCallback, this, std::placeholders::_1)
  );

  debug_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/plate/debug", 10); //publisher for debug image

  RCLCPP_INFO(this->get_logger(), "Plate Inspection Node started");
}
//------------------------------------------------------------------------------------------------------------------------------------------------------------------
void PlateInspectionNode::imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  // Step 1 — convert ROS image to OpenCV Mat
  cv::Mat frame;
  try {
    frame = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::RGB8)->image;
  } catch (cv_bridge::Exception & e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge error: %s", e.what());
    return;
  }

  // Stream is RGB — swap to OpenCV's native BGR order
  cv::cvtColor(frame, frame, cv::COLOR_RGB2BGR); // opencv need BRG format to process


  // Step 2 — convert to HSV
  cv::Mat hsv;
  cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

  // Step 3 — mask for dark region (low V = dark tray)
  // H: 0-180, S: 0-255, V: 0-255
  cv::Mat dark_mask;
  cv::inRange(hsv, 
    cv::Scalar(0, 0, 0),      // lower bound — any hue, any sat, very dark
    cv::Scalar(180, 255, 80), // upper bound — any hue, any sat, V < 80
    dark_mask);

  // Step 4 — clean up mask with morphological operations
  cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
  cv::morphologyEx(dark_mask, dark_mask, cv::MORPH_CLOSE, kernel);
  cv::morphologyEx(dark_mask, dark_mask, cv::MORPH_OPEN, kernel);

  // Step 5 — find contours on the mask
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(dark_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  if (contours.empty()) {
    RCLCPP_WARN(this->get_logger(), "No plate found");
    // Publish mask overlay so we can see why nothing matched
    cv::Mat mask_bgr;
    cv::cvtColor(dark_mask, mask_bgr, cv::COLOR_GRAY2BGR);
    cv::Mat overlay;
    cv::addWeighted(frame, 0.7, mask_bgr, 0.3, 0.0, overlay);
    auto debug_msg = cv_bridge::CvImage(msg->header, "bgr8", overlay).toImageMsg();
    debug_pub_->publish(*debug_msg);
    return;
  }

  // Step 6 — pick largest contour (the tray)
  auto largest = std::max_element(contours.begin(), contours.end(),
    [](const std::vector<cv::Point>& a, const std::vector<cv::Point>& b) {
      return cv::contourArea(a) < cv::contourArea(b);
    });

  // Step 7 — get bounding box and area
  cv::Rect plate_rect = cv::boundingRect(*largest);
  double plate_area = cv::contourArea(*largest);

  RCLCPP_INFO(this->get_logger(), 
    "Plate detected — x:%d y:%d w:%d h:%d area:%.0f px",
    plate_rect.x, plate_rect.y, 
    plate_rect.width, plate_rect.height,
    plate_area);

  // Step 8 — annotate frame: mask tint, detected contour, bounding box
  cv::Mat mask_bgr;
  cv::cvtColor(dark_mask, mask_bgr, cv::COLOR_GRAY2BGR);
  cv::addWeighted(frame, 0.7, mask_bgr, 0.3, 0.0, frame);
  cv::drawContours(frame,
    std::vector<std::vector<cv::Point>>{*largest}, -1,
    cv::Scalar(0, 0, 255), 2);
  cv::rectangle(frame, plate_rect, cv::Scalar(0, 255, 0), 2);

  // Step 9 — publish debug image
  auto debug_msg = cv_bridge::CvImage(msg->header, "bgr8", frame).toImageMsg();
  debug_pub_->publish(*debug_msg);
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PlateInspectionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}