#include "pcd_laser_to_foot/pointcloud_transformer.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <vector>

using namespace std::chrono_literals;

namespace pcd_laser_to_foot {

PointCloudTransformer::PointCloudTransformer(const rclcpp::NodeOptions &options)
    : Node("pointcloud_transformer", options) {
    std::string save_dir;
    this->declare_parameter("save_dir", "");
    this->get_parameter("save_dir", save_dir);

    this->declare_parameter("laser_map_topic", "/Laser_map");
    this->get_parameter("laser_map_topic", laser_map_topic_);

    if (save_dir.empty()) {
        auto share_dir = ament_index_cpp::get_package_share_directory("rm_localizer");
        save_dir_ = (std::filesystem::path(share_dir)
            .parent_path().parent_path().parent_path().parent_path()
            / "src" / "rm_localizer" / "pcd_save").string();
    } else {
        save_dir_ = save_dir;
    }

    std::filesystem::create_directories(save_dir_);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        laser_map_topic_, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            process_pointcloud(msg);
        });

    RCLCPP_INFO(get_logger(), "节点已启动，等待数据...");
}

bool PointCloudTransformer::is_little_endian() {
    uint16_t test = 0x0001;
    return reinterpret_cast<char *>(&test)[0] == 0x01;
}

void PointCloudTransformer::process_pointcloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    try {
        auto transform = tf_buffer_->lookupTransform("map", msg->header.frame_id,
                                                     tf2::TimePoint(), 1s);

        sensor_msgs::msg::PointCloud2 transformed_cloud;
        tf2::doTransform(*msg, transformed_cloud, transform);
        transformed_cloud.header.stamp = now();
        transformed_cloud.header.frame_id = "map";

        save_as_pcd(transformed_cloud);
    } catch (const tf2::TransformException &ex) {
        RCLCPP_ERROR(get_logger(), "变换失败: %s", ex.what());
    } catch (const std::exception &e) {
        RCLCPP_ERROR(get_logger(), "处理错误: %s", e.what());
    }
}

void PointCloudTransformer::save_as_pcd(const sensor_msgs::msg::PointCloud2 &cloud) {
    struct FieldInfo {
        bool exists;
        uint32_t offset;
        uint8_t type;
    };
    std::map<std::string, FieldInfo> fields{{"x", {false, 0, 0}},
                                            {"y", {false, 0, 0}},
                                            {"z", {false, 0, 0}},
                                            {"intensity", {false, 0, 0}}};

    for (const auto &field: cloud.fields) {
        if (fields.count(field.name)) {
            fields[field.name] = {true, field.offset, field.datatype};
        }
    }

    for (const auto &[name, info]: fields) {
        if (!info.exists || info.type != sensor_msgs::msg::PointField::FLOAT32) {
            RCLCPP_ERROR(get_logger(), "无效或缺失字段: %s", name.c_str());
            return;
        }
    }

    const bool sys_le = is_little_endian();
    const size_t point_count = cloud.width * cloud.height;
    std::vector<std::array<float, 4>> points;
    points.reserve(point_count);

    const uint8_t *data_ptr = cloud.data.data();
    for (size_t i = 0; i < point_count; ++i) {
        const uint8_t *point_ptr = data_ptr + i * cloud.point_step;
        std::array<float, 4> point;

        auto read_field = [&](const std::string &name) {
            uint32_t bytes;
            memcpy(&bytes, point_ptr + fields[name].offset, 4);
            if (cloud.is_bigendian && sys_le)
                bytes = __builtin_bswap32(bytes);
            return *reinterpret_cast<float *>(&bytes);
        };

        point[0] = read_field("x");
        point[1] = read_field("y");
        point[2] = read_field("z");
        point[3] = read_field("intensity");
        points.emplace_back(point);
    }

    auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::system_clock::now().time_since_epoch())
                             .count();
    std::string filename =
            save_dir_ + "/map_" + std::to_string(timestamp) + ".pcd";

    std::ofstream file(filename);
    if (!file) {
        RCLCPP_ERROR(get_logger(), "文件创建失败: %s", filename.c_str());
        return;
    }

    file << "VERSION .7\n"
         << "FIELDS x y z intensity\n"
         << "SIZE 4 4 4 4\n"
         << "TYPE F F F F\n"
         << "COUNT 1 1 1 1\n"
         << "WIDTH " << points.size() << "\n"
         << "HEIGHT 1\n"
         << "VIEWPOINT 0 0 0 1 0 0 0\n"
         << "POINTS " << points.size() << "\n"
         << "DATA ascii\n";

    for (const auto &p: points) {
        file << p[0] << " " << p[1] << " " << p[2] << " " << p[3] << "\n";
    }

    RCLCPP_INFO(get_logger(), "成功保存地图点云: %s", filename.c_str());
}

}  // namespace pcd_laser_to_foot

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(pcd_laser_to_foot::PointCloudTransformer)
