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

  debug_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/plate/debug", 10);

  RCLCPP_INFO(this->get_logger(), "Plate Inspection Node started");
}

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
  cv::cvtColor(frame, frame, cv::COLOR_RGB2BGR);

  // Step 2 — convert to grayscale
  cv::Mat gray;
  cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

  // Step 3 — CLAHE to normalize contrast
  // clipLimit=2.0 — how much contrast amplification is allowed
  // tileGridSize=8x8 — image divided into 8x8 tiles, each equalized independently
  cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(2.0, cv::Size(8, 8));
  cv::Mat clahe_gray;
  clahe->apply(gray, clahe_gray);

  // Step 4 — Gaussian blur to smooth noise after CLAHE
  cv::Mat blurred;
  cv::GaussianBlur(clahe_gray, blurred, cv::Size(5, 5), 1);

  // Step 5 — Adaptive threshold
  // Instead of fixed value (80), computes threshold per local region
  // blockSize=11 — size of local region
  // C=2 — subtract this from local mean to get threshold
  cv::Mat binary;
  cv::adaptiveThreshold(
    blurred,
    binary,
    255,
    cv::ADAPTIVE_THRESH_GAUSSIAN_C,
    cv::THRESH_BINARY,
    11,   // blockSize — must be odd
    2     // C
  );

  // Step 6 — estimate hole size from image
  // Holes are dark blobs — use SimpleBlobDetector to find them
  cv::SimpleBlobDetector::Params blob_params;
  blob_params.filterByColor = true;
  blob_params.blobColor = 0;          // dark blobs
  blob_params.filterByArea = true;
  blob_params.minArea = 50;           // ignore tiny noise
  blob_params.maxArea = 50000;        // ignore huge regions
  blob_params.filterByCircularity = true;
  blob_params.minCircularity = 0.7;   // holes are roughly circular
  blob_params.filterByConvexity = true;
  blob_params.minConvexity = 0.8;

  auto detector = cv::SimpleBlobDetector::create(blob_params);
  std::vector<cv::KeyPoint> keypoints;
  detector->detect(gray, keypoints);  // detect on original gray

  // Estimate radius from detected blobs
  int min_radius = 5;
  int max_radius = 50;

  if (!keypoints.empty()) {
    // Compute median blob size
    std::vector<float> sizes;
    for (const auto& kp : keypoints) sizes.push_back(kp.size);
    std::sort(sizes.begin(), sizes.end());
    float median_size = sizes[sizes.size() / 2];
    float estimated_radius = median_size / 2.0f;

    // Set range around estimated radius
    min_radius = std::max(5, (int)(estimated_radius * 0.6f));
    max_radius = (int)(estimated_radius * 1.4f);

    RCLCPP_INFO(this->get_logger(),
      "Estimated hole radius: %.1f px — range [%d, %d]",
      estimated_radius, min_radius, max_radius);
  }

  // Step 7 — multi-scale Hough
  // Run at 3 scales around estimated radius range
  std::vector<cv::Vec3f> all_circles;

  for (float scale : {0.8f, 1.0f, 1.2f}) {
    int r_min = (int)(min_radius * scale);
    int r_max = (int)(max_radius * scale);
    if (r_min < 1) r_min = 1;

    std::vector<cv::Vec3f> circles;
    cv::HoughCircles(
      blurred,
      circles,
      cv::HOUGH_GRADIENT,
      1,                        // dp
      min_radius * 1.5,         // minDist — based on estimated size
      80,                       // param1
      20,                       // param2
      r_min,
      r_max
    );

    for (const auto& c : circles) all_circles.push_back(c);
  }

  // Step 8 — Non-Maximum Suppression
  // Remove duplicate circles that overlap the same hole
  std::vector<cv::Vec3f> final_circles;
  std::vector<bool> suppressed(all_circles.size(), false);

  for (size_t i = 0; i < all_circles.size(); i++) {
    if (suppressed[i]) continue;
    final_circles.push_back(all_circles[i]);

    for (size_t j = i + 1; j < all_circles.size(); j++) {
      float dx = all_circles[i][0] - all_circles[j][0];
      float dy = all_circles[i][1] - all_circles[j][1];
      float dist = std::sqrt(dx*dx + dy*dy);

      // If centers are close — same hole, suppress the weaker one
      if (dist < all_circles[i][2] * 0.8f) {
        suppressed[j] = true;
      }
    }
  }

  RCLCPP_INFO(this->get_logger(),
    "Holes detected: %zu (from %zu raw detections)",
    final_circles.size(), all_circles.size());

  // Step 9 — draw results
  for (const auto& circle : final_circles) {
    cv::Point center(cvRound(circle[0]), cvRound(circle[1]));
    int radius = cvRound(circle[2]);
    cv::circle(frame, center, radius, cv::Scalar(0, 255, 0), 2);
    cv::circle(frame, center, 3, cv::Scalar(0, 0, 255), -1);
  }

  // Step 10 — publish debug image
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
}// updated
