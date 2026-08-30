#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <opencv2/opencv.hpp>
#include "cv_bridge/cv_bridge.h"

class ImagePublisherNode : public rclcpp::Node
{
public:
  ImagePublisherNode() : Node("image_publisher_node")
  {
    // Declare a parameter for image path — so you can change it without recompiling
    this->declare_parameter<std::string>("image_path", "/home/samarthws/test_plate.jpg");
    std::string image_path = this->get_parameter("image_path").as_string();

    // Load image from disk
    image_ = cv::imread(image_path);
    if (image_.empty()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load image from: %s", image_path.c_str());
      return;
    }

    // Convert BGR to RGB — our inspection node expects rgb8
    cv::cvtColor(image_, image_, cv::COLOR_BGR2RGB);

    RCLCPP_INFO(this->get_logger(), "Loaded image: %dx%d from %s",
      image_.cols, image_.rows, image_path.c_str());

    // Publisher on same topic inspection node subscribes to
    publisher_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/test/color/image_raw", 10);

    // Publish at 10 Hz
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&ImagePublisherNode::publishImage, this));
  }

private:
  void publishImage()
  {
    if (image_.empty()) return;

    auto msg = cv_bridge::CvImage(
      std_msgs::msg::Header(),
      "rgb8",
      image_
    ).toImageMsg();

    msg->header.stamp = this->now();
    msg->header.frame_id = "camera";

    publisher_->publish(*msg);
  }

  cv::Mat image_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ImagePublisherNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}