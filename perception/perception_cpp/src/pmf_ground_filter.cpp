#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "pcl_conversions/pcl_conversions.h"

#include <pcl/point_types.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/segmentation/approximate_progressive_morphological_filter.h>
#include <pcl/common/transforms.h>

using PointT = pcl::PointXYZ;

class GroundFilter : public rclcpp::Node {
public:
  GroundFilter() : Node("pmf_ground_filter") {
    subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/rslidar_points", 10,
      std::bind(&GroundFilter::pointcloudCallback, this, std::placeholders::_1));

    publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/filtered_points", 10);

    RCLCPP_INFO(this->get_logger(), "PMF Ground Filter node started");
  }

private:
  void pointcloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    pcl::PointCloud<PointT>::Ptr input_cloud(new pcl::PointCloud<PointT>());
    pcl::fromROSMsg(*msg, *input_cloud);

    RCLCPP_INFO(this->get_logger(), "Input cloud size: %zu", input_cloud->size());

    // Remove NaNs
    std::vector<int> indices;
    pcl::removeNaNFromPointCloud(*input_cloud, *input_cloud, indices);
    RCLCPP_INFO(this->get_logger(), "After removing NaNs: %zu", input_cloud->size());

    // Apply pitch correction: rotate around Y-axis by +4.8 degrees
    float pitch_deg = 4.8f;
    float pitch_rad = pitch_deg * M_PI / 180.0f;
    Eigen::Affine3f correction = Eigen::Affine3f::Identity();
    correction.rotate(Eigen::AngleAxisf(-pitch_rad, Eigen::Vector3f::UnitY()));
    pcl::transformPointCloud(*input_cloud, *input_cloud, correction);

    // PMF setup with aggressive params
    pcl::ApproximateProgressiveMorphologicalFilter<PointT> pmf;
    pmf.setInputCloud(input_cloud);
    pmf.setMaxWindowSize(50);       // Bigger window
    pmf.setSlope(0.03f);            // Lower slope tolerance (flatter surface)
    pmf.setInitialDistance(0.01f);  // Tiny tolerance
    pmf.setMaxDistance(0.05f);      // Very strict max elevation change


    pcl::PointIndicesPtr ground_indices(new pcl::PointIndices);
    try {
      pmf.extract(ground_indices->indices);
    } catch (const std::exception &e) {
      RCLCPP_ERROR(this->get_logger(), "PMF extraction failed: %s", e.what());
      return;
    }

    // Extract non-ground
    pcl::ExtractIndices<PointT> extract;
    extract.setInputCloud(input_cloud);
    extract.setIndices(ground_indices);
    extract.setNegative(true);

    pcl::PointCloud<PointT>::Ptr filtered_cloud(new pcl::PointCloud<PointT>());
    extract.filter(*filtered_cloud);

    RCLCPP_INFO(this->get_logger(), "Filtered cloud size (non-ground): %zu", filtered_cloud->size());

    // Publish result
    sensor_msgs::msg::PointCloud2 output_msg;
    pcl::toROSMsg(*filtered_cloud, output_msg);
    output_msg.header = msg->header;
    publisher_->publish(output_msg);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundFilter>());
  rclcpp::shutdown();
  return 0;
}
