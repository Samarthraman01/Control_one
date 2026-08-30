#ifndef PLATE_INSPECTION_NODE_HPP
#define PLATE_INSPECTION_NODE_HPP

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"
#include <opencv2/opencv.hpp>

class PlateInspectionNode : public rclcpp::Node
{
public:
  PlateInspectionNode();

private:
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg);

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
};

#endif // PLATE_INSPECTION_NODE_HPP