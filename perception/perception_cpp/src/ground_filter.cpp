#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "pcl_conversions/pcl_conversions.h"

#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <chrono>  // <-- add at the top

using PointT = pcl::PointXYZ;

class GroundFilter : public rclcpp::Node {
public:
  GroundFilter() : Node("ground_filter") {
    subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/rslidar_points", 10,
      std::bind(&GroundFilter::pointcloudCallback, this, std::placeholders::_1));

    publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/filtered_points", 10);

    RCLCPP_INFO(this->get_logger(), "GroundFilter node started and listening on /rslidar_points");
  }

private:
  void pointcloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    auto start = std::chrono::high_resolution_clock::now();

    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>());
    pcl::fromROSMsg(*msg, *cloud);

    std::vector<int> indices;
    pcl::removeNaNFromPointCloud(*cloud, *cloud, indices);

    // RANSAC segmentation
    pcl::SACSegmentation<PointT> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.15);  // Adjust as needed
    seg.setMaxIterations(100);

    pcl::PointIndices::Ptr ground_indices(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);

    seg.setInputCloud(cloud);
    seg.segment(*ground_indices, *coefficients);

    if (ground_indices->indices.empty()) {
      RCLCPP_WARN(this->get_logger(), "No ground plane found!");
      publisher_->publish(*msg);
      return;
    }

    // Print normal vector of detected plane
    if (coefficients->values.size() >= 4) {
      RCLCPP_INFO(this->get_logger(),
        "Detected plane: ax + by + cz + d = 0  -> normal = [%.3f, %.3f, %.3f], d = %.3f",
        coefficients->values[0], coefficients->values[1],
        coefficients->values[2], coefficients->values[3]);
    }

    // Extract non-ground
    pcl::ExtractIndices<PointT> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(ground_indices);
    extract.setNegative(true);
    pcl::PointCloud<PointT>::Ptr cloud_no_ground(new pcl::PointCloud<PointT>());
    extract.filter(*cloud_no_ground);

    sensor_msgs::msg::PointCloud2 output_msg;
    pcl::toROSMsg(*cloud_no_ground, output_msg);
    output_msg.header = msg->header;
    publisher_->publish(output_msg);

    auto end = std::chrono::high_resolution_clock::now();
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();

    RCLCPP_INFO(this->get_logger(), "Ground filtering took %ld ms", duration_ms);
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
