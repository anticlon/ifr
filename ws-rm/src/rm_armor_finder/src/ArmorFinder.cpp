#include "rm_armor_finder/ArmorFinder.h"
#include "ifr_common/defs.h"
#include "rm_armor_finder/Armor.h"
//#include "rm_armor_finder/Cudas.h"
#include "rm_armor_finder/PnP.h"
#include "rm_armor_finder/helper.h"
#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cv_bridge/cv_bridge.h>
#include <functional>
#include <geometry_msgs/msg/pose.hpp>
#include <ifr_common/common.h>
#include <memory>
#include <opencv2/core.hpp>
#include <opencv2/core/base.hpp>
#include <opencv2/core/hal/interface.h>
#include <opencv2/core/types.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rcpputils/endian.hpp>
#include <sensor_msgs/msg/detail/image__struct.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/detail/header__struct.hpp>
#include <string>
#include <vector>

namespace rm_armor_finder {


    void ArmorFinder::image_input(const ifr_interface::msg::BayerImage::SharedPtr msg) {
        if (!can_run) return;
        src = cv::Mat(msg->height, msg->width, CV_8UC1, reinterpret_cast<void *>(msg->data));
        // IF_NEED_PUBLISH(pub_debug_target) {
        //     cpu_debug_target = src.clone();
        // }
        frame_header = msg->header;
        step0_prepare();
        msg_back_ptr.ptr = msg->data;
        pub_back_ptr->publish(msg_back_ptr);
        step1_findContours();
        step2_getMinRect();
        step3_goodIndex();
        step4_goodPair();
        step5_calcPairRR();
        step6_sortPair();
        step7_toTarget();
        step8_numberClassify();
        step9_pnp();
        stepA_publish();
        const auto find_time = (this->now() - msg->header.stamp);
        RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 5e3, "time: [ " << find_time.nanoseconds() / 1e6 << "ms ]");
    }


    void ArmorFinder::step0_prepare() {
        src_size = static_cast<float>(src.size().area());
        if (self_team == ifr_interface::defs::Team::BLUE) {
            cv::cvtColor(src, cpu_debug_BGR_image, cv::COLOR_BayerRG2BGR);
            cv::cvtColor(cpu_debug_BGR_image, cpu_enemy, cv::COLOR_BGR2HSV);
            cv::inRange(cpu_enemy,
                        cv::Scalar(values->threshold_cuda_red_hlow,
                                   values->threshold_cuda_red_slow,
                                   values->threshold_cuda_red_vlow),
                        cv::Scalar(values->threshold_cuda_red_hhigh,
                                   values->threshold_cuda_red_shigh,
                                   values->threshold_cuda_red_vhigh),
                        cpu_debug_gray);

        } else {
            cv::cvtColor(src, cpu_debug_BGR_image, cv::COLOR_BayerBG2BGR);
            cv::cvtColor(cpu_debug_BGR_image, cpu_enemy, cv::COLOR_BGR2HSV);

            // 颜色阈值分割
            cv::inRange(cpu_enemy,
                        cv::Scalar(values->threshold_cuda_blue_hlow,
                                   values->threshold_cuda_blue_slow,
                                   values->threshold_cuda_blue_vlow),
                        cv::Scalar(values->threshold_cuda_blue_hhigh,
                                   values->threshold_cuda_blue_shigh,
                                   values->threshold_cuda_blue_vhigh),
                        cpu_debug_gray);
        }
    }

    void ArmorFinder::step1_findContours() {
        cv::findContours(cpu_debug_gray, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    }

    void ArmorFinder::step2_getMinRect() {
        lbs.clear();
        for (const auto &c: contours)
            lbs.push_back(LightBar::getLightBar(cv::minAreaRect(c)));
    }

    void ArmorFinder::step3_goodIndex() {
        goodIndex.clear();
        for (size_t i = 0; i < lbs.size(); i++) {//初步筛选
            const auto &lb = lbs[i];
            if (abs(lb.angle - 90) >= values->rrMaxAngle) continue;//倾斜角度
            const auto sr = src_size / lb.area;                    //面积比(画面大小除以轮廓框大小)
            if (sr < values->minSizeRatio || values->maxSizeRatio < sr) continue;
            const auto ar = lb.aspectRatio;
            if (ar < values->minAspectRatio || values->maxAspectRatio < ar) continue;
            float contourArea = cv::contourArea(contours[i]);
            float contourAreaRatio = contourArea / lb.area;
            if (contourAreaRatio < values->minContourAreaRatio) continue;
            goodIndex.push_back(i);
        }
    }

    void ArmorFinder::step4_goodPair() {
        static const constexpr float r2d = (180.0 / CV_PI);//弧度转角度
        goodPair.clear();
        for (size_t i = 0; i < goodIndex.size(); i++) {//将所有较好的轮廓尝试配对
            const auto &ilb = lbs[goodIndex[i]];       //i的旋转矩形
            for (size_t j = i + 1; j < goodIndex.size(); j++) {
                const auto &jlb = lbs[goodIndex[j]];//j的旋转矩形


                const auto sr = af_helper::getSimilarity(ilb.area, jlb.area);    //面积相似度
                const auto wr = af_helper::getSimilarity(ilb.width, jlb.width);  //宽相似度
                const auto hr = af_helper::getSimilarity(ilb.height, jlb.height);//高相似度
                if (sr < values->minAreaSimilarity || wr < values->minWidthSimilarity || hr < values->minHeightSimilarity) continue;

                const auto dis_a = af_helper::getAngleDistance(ilb.angle, jlb.angle);//灯条角度差

                if (dis_a > values->maxAngleDistance) continue;

                const auto link_vec = ilb.rr.center - jlb.rr.center;                                   //两个轮廓中心点连线
                const auto armor_h = ((ilb.height + jlb.height) / 2) * values->arm_h / values->arm_l_h;//装甲板高度
                const auto armor_w = sqrt(link_vec.dot(link_vec));                                     //装甲板宽度
                const auto armor_r = armor_w / armor_h;                                                //装甲板长宽比

                if (armor_r < values->arm_min_r || values->arm_max_r < armor_r) continue;


                const auto link_a = af_helper::normalizeAngle((atan2(link_vec.y, link_vec.x) * r2d) - 90.F);//连线角度
                const auto midd_a = af_helper::getAngleMiddle(ilb.angle, jlb.angle);                        //灯条角度
                const auto miss_a = af_helper::getAngleDistance(link_a, midd_a);                            //角度差


                //TODO 通过miss_a过滤    这里有问题  无法计算两个灯条的平均角度（0度和180度会被平均为90度），暂时只拿其中一个代替。
                // RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 500, "angle miss = " << miss_a);
                if (miss_a > values->maxAngleMiss) continue;

                goodPair.push_back({goodIndex[i], goodIndex[j], armor_w, armor_h, midd_a, armor_r > values->arm_middle_r,
                                    (1 - sr)                                  //面积比
                                            + (1 - wr)                        //宽比
                                            + (1 - hr)                        //高比
                                            + dis_a / values->maxAngleDistance//灯条角度差
                                            + miss_a / values->maxAngleMiss,  //连线角度与真实连线角度的差值
                                    false});
            }
        }
    }

    void ArmorFinder::step5_calcPairRR() {
        for (auto &p: goodPair) {//
            p.pts.set(*values, p.is_large, lbs[p.i1].rr, lbs[p.i2].rr);
        }
    }

    void ArmorFinder::step6_sortPair() {
        cv::Point2f center = cv::Point2f(src.size()) / 2;
        std::sort(goodPair.begin(), goodPair.end(), [&center](const ContourPair &l, const ContourPair &r) {
            if (l.skip != r.skip) return r.skip;
            const auto dl = l.pts.dot(center);
            const auto dr = r.pts.dot(center);
            return (l.pts.area() - dl - l.bad) > (r.pts.area() - dr - r.bad);
        });
    }

    void ArmorFinder::step7_toTarget() {
        good_targets.clear();
        good_targets.reserve(goodPair.size());

        bad_targets.clear();
        bad_targets.reserve(goodPair.size());

        identify->identifyAll(goodPair, good_targets, bad_targets);
        debug_all_targets = good_targets;
    }

    void ArmorFinder::step8_numberClassify() {

        if (!good_targets.empty()) {

            classifier->extractNumbers(cpu_debug_BGR_image, good_targets);
            for (const auto &armor: good_targets) {
                if (armor.number_img.empty()) {
                    continue;
                }
                cpu_debug_number_image = armor.number_img.clone();
            }
            classifier->classify(good_targets);
        }
    }

    void ArmorFinder::step9_pnp() {
        if (pnp != nullptr) {
            msg_debug_armor.header = msg_armors.header = msg_armor_marker.header = msg_badpnp_marker.header = msg_text_marker.header = frame_header;
            msg_armor_marker.id = 0;
            msg_badpnp_marker.id = 0;
            msg_text_marker.id = 0;
            msg_armors.armors.clear();
            msg_marker_arr.markers.clear();

            float err1, err2;
            float tyaw, tpitch;
            msg_debug_armor.is_valid = false;
            double best_armor_dist2 = std::numeric_limits<double>::max();
            double max_armor_dist2 = 3.5 * 3.5;
            for (const auto &armor: good_targets) {
                if (!pnp->solvePnP(armor, msg_armor.pose, err1, msg_badpnp_marker.pose, err2, tyaw, tpitch)) {
                    RCLCPP_WARN(this->get_logger(), "Pnp Failed: [ %s ]", armor.toString().c_str());
                    continue;
                }
                const auto &pos = msg_armor.pose.position;
                const auto dist2 = pos.x * pos.x + pos.y * pos.y + pos.z * pos.z;
                if (dist2 < best_armor_dist2) {
                    msg_debug_armor.pose = msg_armor.pose;
                    msg_debug_armor.is_valid = true;
                    msg_debug_armor.target_yaw = tyaw;
                    msg_debug_armor.target_pitch = tpitch;
                    best_armor_dist2 = dist2;
                    msg_debug_armor.err1 = err1;
                }

                msg_armor.type = armor.type;
                msg_armor.distance_to_image_center = pnp->calculateDistanceToCenter(armor.center());
                msg_armors.armors.emplace_back(msg_armor);

                IF_NEED_PUBLISH(pub_marker_arr) {
                    msg_text_marker.id++;
                    msg_text_marker.pose.position = msg_armor.pose.position;
                    msg_text_marker.pose.position.y -= 0.1;
                    msg_text_marker.text = armor.toTypeString();
                    msg_marker_arr.markers.emplace_back(msg_text_marker);

                    auto info = msg_text_marker.text + "\npnp_err: ";
                    msg_armor_marker.id++;
                    msg_armor_marker.pose = msg_armor.pose;
                    msg_armor_marker.text = info + std::to_string(err1);
                    msg_marker_arr.markers.emplace_back(msg_armor_marker);

                    msg_badpnp_marker.id++;
                    msg_badpnp_marker.text = info + std::to_string(err2);
                    msg_marker_arr.markers.emplace_back(msg_badpnp_marker);
                }
            }
        }
    }

    void ArmorFinder::stepA_publish() {
        {
            pub_debug_armor->publish(msg_debug_armor);
            pub_armors->publish(msg_armors);
            pub_marker_arr->publish(msg_marker_arr);
            // pub_debug_angle->publish(msg_debug_angle);
        }
        return;
    }

    void ArmorFinder::drawDebug() {
        if (cpu_debug_target.empty()) return;
        cv::cvtColor(cpu_debug_target, cpu_debug_target, cv::COLOR_BayerRG2RGB);
        const cv::Scalar color_light_pt{255, 0, 0};
        const cv::Scalar color_bad_light_pt{0, 0, 255};
        const cv::Scalar color_number_pt{255, 255, 0};
        const cv::Scalar color_bad_number_pt{0, 255, 255};
        const cv::Scalar color_inner_pt{255, 100, 0};
        const cv::Scalar color_bad_inner_pt{0, 100, 255};
        const cv::Scalar color_contours{100, 200, 0};
        const cv::Scalar color_contours_gi{100, 200, 255};

        for (auto &c: contours)
            for (auto &p: c) p *= 2;
        for (const auto &i: goodIndex)
            af_helper::drawRotatedRect(cpu_debug_target, lbs[i].rr, color_contours_gi, 1, cv::LINE_AA);
        cv::drawContours(cpu_debug_target, contours, -1, color_contours, 1, cv::LINE_AA);
        for (const auto &t: good_targets) af_helper::drawPts(cpu_debug_target, t.apt.light_pt, color_light_pt, 1, cv::LINE_AA);
        for (const auto &t: good_targets) af_helper::drawPts(cpu_debug_target, t.apt.number_pt, color_number_pt, 1, cv::LINE_AA);
        for (const auto &t: good_targets) af_helper::drawPts(cpu_debug_target, t.apt.inner_pt, color_inner_pt, 1, cv::LINE_AA);
        for (const auto &t: bad_targets) af_helper::drawPts(cpu_debug_target, t.apt.light_pt, color_bad_light_pt, 1, cv::LINE_AA);
        for (const auto &t: bad_targets) af_helper::drawPts(cpu_debug_target, t.apt.number_pt, color_bad_number_pt, 1, cv::LINE_AA);
        for (const auto &t: bad_targets) af_helper::drawPts(cpu_debug_target, t.apt.inner_pt, color_bad_inner_pt, 1, cv::LINE_AA);
    }


    ArmorFinder::ArmorFinder(const rclcpp::NodeOptions &options)
        : rclcpp::Node("ArmorFinder", options),
          img_publisher(this),
          img_marker_publisher(this, "/rm/finder/debug/img_markers") {

        RCLCPP_INFO(this->get_logger(), "ArmorFinder is starting...");


        // RCLCPP_INFO(this->get_logger(), "Init: MemMapPool...");
        // memMapPool = std::make_unique<MemMapPool>(this);

        RCLCPP_INFO(this->get_logger(), "Init: Values...");
        values = std::make_unique<Values>(this);

        //number classifier init
        std::string model_package_path = ament_index_cpp::get_package_share_directory("rm_armor_finder");
        classifier = std::make_unique<NumberClassifier>(model_package_path + values->model_path, model_package_path + values->label_path, values->classifier_threshold, std::vector<std::string>{"negative"});


        RCLCPP_INFO(this->get_logger(), "Init: ArmorIdentify...");
        identify = std::make_unique<ArmorIdentify>(
                values.get(),
                this->declare_parameter("model_name", "model-test"),
                this->declare_parameter("armor_ignores", std::vector<uint8_t>()));

        RCLCPP_INFO(this->get_logger(), "Init: ROS interface...");
        // 在收到相机参数时同时存储一份
        sub_cam_info = this->create_subscription<sensor_msgs::msg::CameraInfo>(
                "/image_bayer/camera_info", rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::CameraInfo::SharedPtr cam) {
                    RCLCPP_INFO(this->get_logger(), "Received camera infos");

                    // 保存相机参数，用于三分法优化
                    camera_matrix_for_trisection = cv::Mat(3, 3, CV_64F);
                    for (int i = 0; i < 9; i++) {
                        camera_matrix_for_trisection.at<double>(i / 3, i % 3) = cam->k[i];
                    }

                    dist_coeffs_for_trisection = cv::Mat(1, 5, CV_64F);
                    for (int i = 0; i < 5; i++) {
                        dist_coeffs_for_trisection.at<double>(0, i) = cam->d[i];
                    }
                    // 初始化 PnP 求解器，使用相机内参
                    this->pnp = std::make_unique<PnPSolver>(values.get(), cam->k, cam->d);
                    sub_cam_info.reset();
                });

        sub_image = this->create_subscription<ifr_interface::msg::BayerImage>(
                "/image_bayer/image", rclcpp::SensorDataQoS(),
                std::bind(&ArmorFinder::image_input, this, std::placeholders::_1));

        sub_team = this->create_subscription<ifr_interface::msg::Team>(
                "/rm/self_team", rclcpp::SensorDataQoS(),
                [this](ifr_interface::msg::Team::SharedPtr team) {
                    RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1e5, "Received team: " << int(team->team));
                    this->self_team = ifr_interface::defs::toTeam(team);
                });

        sub_aim_type = this->create_subscription<rm_interface::msg::AimType>(
                "/rm/aim_type", rclcpp::SensorDataQoS(),
                [this](rm_interface::msg::AimType::SharedPtr type) {
                    this->can_run = (type->type == 0);
                    RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1e5,
                        "Received aim_type: " << int(type->type) << ", can_run: " << (this->can_run ? "true" : "false"));
                });

        pub_debug_armor = this->create_publisher<decltype(msg_debug_armor)>("/rm/finder/debug/armor", 10);
        pub_armors = this->create_publisher<decltype(msg_armors)>("/rm/finder/armors", 10);
        pub_marker_arr = this->create_publisher<decltype(msg_marker_arr)>("/rm/finder/markers", 10);
        // pub_debug_angle = this->create_publisher<decltype(msg_debug_angle)>("/rm/finder/debug/angle", 10);
        pub_back_ptr = this->create_publisher<decltype(msg_back_ptr)>("image_bayer/return_ptr", 10);
        // pub_debug_light = this->create_publisher<decltype(msg_debug_light)>("/rm/finder/debug/light", 1);
        // pub_debug_gray = this->create_publisher<decltype(msg_debug_gray)>("/rm/finder/debug/gray", 1);
        // pub_debug_target = this->create_publisher<decltype(msg_debug_target)>("/rm/finder/debug/target", 1);


        // Visualization Marker Publisher
        // See http://wiki.ros.org/rviz/DisplayTypes/Marker
        msg_armor_marker.ns = "armors";
        msg_armor_marker.action = visualization_msgs::msg::Marker::ADD;
        msg_armor_marker.type = visualization_msgs::msg::Marker::CUBE;
        msg_armor_marker.scale.x = 0.03;
        msg_armor_marker.scale.y = 0.15;
        msg_armor_marker.scale.z = 0.12;
        msg_armor_marker.color.a = 1.0;
        msg_armor_marker.color.g = 0.5;
        msg_armor_marker.color.r = 0.5;
        msg_armor_marker.lifetime = rclcpp::Duration::from_seconds(0.1);

        msg_badpnp_marker.ns = "bad_pnp";
        msg_badpnp_marker.action = visualization_msgs::msg::Marker::ADD;
        msg_badpnp_marker.type = visualization_msgs::msg::Marker::CUBE;
        msg_badpnp_marker.scale.x = 0.03;
        msg_badpnp_marker.scale.y = 0.15;
        msg_badpnp_marker.scale.z = 0.12;
        msg_badpnp_marker.color.a = 0.5;
        msg_badpnp_marker.color.g = 0.5;
        msg_badpnp_marker.color.r = 0.5;
        msg_badpnp_marker.color.b = 0.5;
        msg_badpnp_marker.lifetime = rclcpp::Duration::from_seconds(0.1);

        msg_text_marker.ns = "classification";
        msg_text_marker.action = visualization_msgs::msg::Marker::ADD;
        msg_text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        msg_text_marker.scale.z = 0.1;
        msg_text_marker.color.a = 1.0;
        msg_text_marker.color.r = 1.0;
        msg_text_marker.color.g = 1.0;
        msg_text_marker.color.b = 1.0;
        msg_text_marker.lifetime = rclcpp::Duration::from_seconds(0.1);

        img_publisher.register_data("raw", "/rm/finder/debug/raw", src);
        // img_publisher.make_data("raw", "/rm/finder/debug/raw_gpu", [this](ImgPublisher::Img &img) {
        //     cv::Mat cpu;
        //     gpu_src.download(cpu);
        //     cv::imencode(".jpg", cpu, img.data);
        // });
        img_publisher.register_data("light", "/rm/finder/debug/light", cpu_debug_gray);
        img_publisher.register_data("number_light", "/rm/finder/debug/number_image", cpu_debug_number_image);

#if USE_MLP
        if (values->mlp_end_to_end) {
            img_publisher.make_data("number", "/rm/finder/debug/number_sm", [this](ImgPublisher::Img &img) {
                cv::Mat cpu, cpu2;
                identify->debug_number_mat(false).download(cpu);
                cpu.convertTo(cpu2, CV_8UC1, 255.0);
                cv::imencode(".jpg", cpu2, img.data);
            });
            img_publisher.make_data("number", "/rm/finder/debug/number_lg", [this](ImgPublisher::Img &img) {
                cv::Mat cpu, cpu2;
                identify->debug_number_mat(true).download(cpu);
                cpu.convertTo(cpu2, CV_8UC1, 255.0);
                cv::imencode(".jpg", cpu2, img.data);
            });
        }
#endif

        img_marker_publisher.register_func("rr", [this](ImgMarkerPublisher &imp, auto &data, const auto &token) {
            const auto color_contours_gi = imp.getColor(100, 200, 255);
            for (const auto &i: goodIndex) imp.draw(token, data, lbs[i].rr, color_contours_gi);
        });
        img_marker_publisher.register_func("contour", [this](ImgMarkerPublisher &imp, auto &data, const auto &token) {
            const auto color_contours = imp.getColor(100, 200, 0);
            for (const auto &c: contours) imp.draw<2>(token, data, c, color_contours);
        });
        img_marker_publisher.register_func("good_light", [this](ImgMarkerPublisher &imp, auto &data, const auto &token) {
            const auto color_light_pt = imp.getColor(255, 0, 0);
            for (const auto &t: good_targets) imp.draw(token, data, t.apt.light_pt, color_light_pt);
        });
        img_marker_publisher.register_func("good_number", [this](ImgMarkerPublisher &imp, auto &data, const auto &token) {
            const auto color_number_pt = imp.getColor(255, 255, 0);
            for (const auto &t: good_targets) imp.draw(token, data, t.apt.number_pt, color_number_pt);
        });
        img_marker_publisher.register_func("good_inner", [this](ImgMarkerPublisher &imp, auto &data, const auto &token) {
            const auto color_inner_pt = imp.getColor(255, 100, 0);
            for (const auto &t: good_targets) imp.draw(token, data, t.apt.inner_pt, color_inner_pt);
        });
        img_marker_publisher.register_func("bad_light", [this](ImgMarkerPublisher &imp, auto &data, const auto &token) {
            const auto color_bad_light_pt = imp.getColor(0, 0, 255);
            for (const auto &t: bad_targets) imp.draw(token, data, t.apt.light_pt, color_bad_light_pt);
        });
        img_marker_publisher.register_func("bad_number", [this](ImgMarkerPublisher &imp, auto &data, const auto &token) {
            const auto color_bad_number_pt = imp.getColor(0, 255, 255);
            for (const auto &t: bad_targets) imp.draw(token, data, t.apt.number_pt, color_bad_number_pt);
        });
        img_marker_publisher.register_func("bad_inner", [this](ImgMarkerPublisher &imp, auto &data, const auto &token) {
            const auto color_bad_inner_pt = imp.getColor(0, 100, 255);
            for (const auto &t: bad_targets) imp.draw(token, data, t.apt.inner_pt, color_bad_inner_pt);
        });
        img_marker_publisher.register_func("debug_all_light", [this](ImgMarkerPublisher &imp, auto &data, const auto &token) {
            const auto color_bad_light_pt = imp.getColor(0, 0, 255);
            for (const auto &t: debug_all_targets) imp.draw(token, data, t.apt.light_pt, color_bad_light_pt);
        });
        img_marker_publisher.register_func("debug_all_number", [this](ImgMarkerPublisher &imp, auto &data, const auto &token) {
            const auto color_bad_number_pt = imp.getColor(0, 255, 255);
            for (const auto &t: debug_all_targets) imp.draw(token, data, t.apt.number_pt, color_bad_number_pt);
        });
        img_marker_publisher.register_func("debug_all_inner", [this](ImgMarkerPublisher &imp, auto &data, const auto &token) {
            const auto color_bad_inner_pt = imp.getColor(0, 100, 255);
            for (const auto &t: debug_all_targets) imp.draw(token, data, t.apt.inner_pt, color_bad_inner_pt);
        });


        RCLCPP_INFO(this->get_logger(), "ArmorFinder successfully started!");
    }

}// namespace rm_armor_finder


// Register node as a component
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_armor_finder::ArmorFinder)