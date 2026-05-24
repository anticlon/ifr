#ifndef IFR_ROS2_CV__PACKAGE_PCD_LASER_TO_FOOT__PCD_LASER_TO_FOOT__POINTCLOUD_TRANSFORMER__HPP
#define IFR_ROS2_CV__PACKAGE_PCD_LASER_TO_FOOT__PCD_LASER_TO_FOOT__POINTCLOUD_TRANSFORMER__HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace pcd_laser_to_foot {

class PointCloudTransformer : public rclcpp::Node {
public:
    explicit PointCloudTransformer(const rclcpp::NodeOptions &options);

private:
    bool is_little_endian();
    void process_pointcloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void save_as_pcd(const sensor_msgs::msg::PointCloud2 &cloud);

    std::string save_dir_;
    std::string laser_map_topic_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
};

}  // namespace pcd_laser_to_foot

#endif
