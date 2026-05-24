/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__NODES__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__NODES__HPP

#include "param.hpp"
#include "rc24_zed_volleyball/dbscan.hpp"
#include "rc24_zed_volleyball/packet.hpp"
#include "rc24_zed_volleyball/pc.hpp"
#include <array>
#include <cmath>
#include <ifr_algorithm_sort/SORT.hpp>
#include <limits>
#include <optional>
#include <rc_serial_lib/serial.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/detail/point_cloud2__struct.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace rc24_zed_volleyball {

    class ZedNode : public rclcpp::Node {
    public:
        ZedNode() : rclcpp::Node("rc24_zed_volleyball_node"),
                    serial(this), serial_reader(&serial) {
            {
                rclcpp::QoS depth_qos(10);
                depth_qos.keep_last(10);
                depth_qos.best_effort();
                depth_qos.durability_volatile();

                // Create depth map subscriber
                sub_depth = create_subscription<sensor_msgs::msg::Image>(
                        "depth", depth_qos,
                        std::bind(&ZedNode::depthCallback, this, std::placeholders::_1));

                // Create depth map subscriber
                sub_pointcloud = create_subscription<sensor_msgs::msg::PointCloud2>(
                        "pointcloud", depth_qos,
                        std::bind(&ZedNode::pcCallback, this, std::placeholders::_1));
            }
            // p_roi_scale_x = Param(this, "roi.scale.x", 0.5)
            //                         .addRange(0, 1)
            //                         .getter();
            // p_roi_scale_y = Param(this, "roi.scale.y", 0.5)
            //                         .addRange(0, 1)
            //                         .getter();

            serial_reader.loop_read([this](const PkgRead &pkg) {
                stage = static_cast<Stage>(pkg.stage);
            });
        }

    protected:
        std::vector<dbscan::point3> cache_points;///[x,y,z]
        void pcCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            cvtPointCloud2Vector(msg, cache_points);
            std::vector<std::vector<size_t>> clusters = dbscan::dbscan(cache_points, 3e-3, 5);
            cluster_infos.reserve(clusters.size());
            cluster_infos.clear();
            for (const auto &cluster: clusters) {
                if (cluster.empty()) continue;
                float x_min = std::numeric_limits<float>::max(), x_max = std::numeric_limits<float>::min();
                float y_min = std::numeric_limits<float>::max(), y_max = std::numeric_limits<float>::min();
                float z_min = std::numeric_limits<float>::max(), z_max = std::numeric_limits<float>::min();
                float x_sum = 0, y_sum = 0, z_sum = 0;

                for (size_t index: cluster) {
                    const auto &[x, y, z] = cache_points[index];
                    x_min = std::min(x_min, x);
                    x_max = std::max(x_max, x);
                    y_min = std::min(y_min, y);
                    y_max = std::max(y_max, y);
                    z_min = std::min(z_min, z);
                    z_max = std::max(z_max, z);
                    x_sum += x;
                    y_sum += y;
                    z_sum += z;
                }
                size_t cluster_size = cluster.size();
                const float cx = x_sum / cluster_size, cy = y_sum / cluster_size, cz = z_sum / cluster_size;
                const float w = x_max - x_min, h = y_max - y_min, l = z_max - z_min;

                cluster_infos.emplace_back(cx - w / 2, cy - h / 2, cz - l / 2, w, h, l);
            }
            auto &result = sort_.handle(cluster_infos);
            if (select_ball) {
                const auto &id = select_ball->id;
                select_ball.reset();//如果本次没有追踪的目标, 则进入丢失状态, 此时需要重新锁定一个最大的目标
                for (const auto &tb: result)
                    if (tb.id == id) {
                        select_ball = tb;
                        break;
                    }
            }
            //检查是否可以初始化
            if (!select_ball) {// 丢失/首次
                float maxArea = std::numeric_limits<float>::min();
                for (const auto &tb: result) {
                    auto area = tb.box.area();
                    if (area > maxArea) {
                        select_ball = tb;
                        maxArea = area;
                    }
                }
            }
            if (!select_ball) return;
            auto center = select_ball->box.center();
            // auto distance = select_ball->box.centerLength();
            serial_send.set(center);
            serial.writeData(serial_send);
        }

        [[nodiscard]] static inline float &getDepth(const sensor_msgs::msg::Image::SharedPtr &msg, uint x, uint y) {
            int idx = x + msg->width * y;
            return reinterpret_cast<float *>(&msg->data[0])[idx];
        }
        static inline constexpr void getROIMinMax(const uint &size, double scale, uint &min, uint &max) {
            if (scale < 0) scale = 0;
            if (scale > 1) scale = 1;
            const auto center = size * 0.5;
            const auto half = center * scale;
            min = static_cast<uint>(std::max(center - half, 0.));
            max = static_cast<uint>(std::min(center + half, static_cast<double>(size)));
        }
        void depthCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
            // if (stage == Stage::INITING) {
            //     const auto step = msg->width;
            //     uint x1, x2, y1, y2;
            //     getROIMinMax(msg->width, p_roi_scale_x.get(), x1, x2);
            //     getROIMinMax(msg->height, p_roi_scale_y.get(), y1, y2);

            //     auto ptr = reinterpret_cast<float *>(&msg->data[0]);
            //     for (uint y = y1; y <= y2; ++y) {
            //         auto line = ptr + step + y;
            //         for (uint x = x1; x <= x2; ++x) {
            //             const auto &depth = line[x];
            //             if (std::isinf(depth) || std::isnan(depth)) continue;
            //         }
            //     }
            // }
        }

    private:
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth;
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pointcloud;

        // ParamGetter<double> p_roi_scale_x, p_roi_scale_y;

        ifr_algorithm_sort::SORT<3> sort_;
        std::vector<decltype(sort_)::BBox> cluster_infos;
        std::optional<decltype(sort_)::TBox> select_ball;

        rc_serial_lib::SerialPort serial;
        rc_serial_lib::SerialReader<PkgRead> serial_reader;
        PkgSend serial_send;

        enum class Stage {
            WAITING = 0,
            RUNNING = 1,
        } stage;
    };

}// namespace rc24_zed_volleyball
#endif// IFR_ROS2_RC24__PACKAGE_RC24_ZED_VOLLEYBALL__NODES__HPP
