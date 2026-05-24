#ifndef IFR_ROS2_CV__PACKAGE_RM_BUFF_TRACKER__CALCULATOR__H
#define IFR_ROS2_CV__PACKAGE_RM_BUFF_TRACKER__CALCULATOR__H
#include "rclcpp/rclcpp.hpp"
#include "rm_interface/msg/detail/buff_data__struct.hpp"
#include "buff_calculator/Calculator.h"
#include <atomic>
#include <foxglove_msgs/msg/detail/image_annotations__struct.hpp>
#include <foxglove_msgs/msg/points_annotation.hpp>
#include <foxglove_msgs/msg/image_annotations.hpp>
#include <foxglove_msgs/msg/color.hpp>
#include <std_msgs/msg/detail/float32_multi_array__struct.hpp>
#include <std_msgs/msg/detail/string__struct.hpp>
#include <string>
#include <thread>
#include <visualization_msgs/msg/detail/marker__struct.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <chrono>
#include <mutex>

namespace buff_calculator {
    class TimeCnt{
        public:

        uint64_t time=0,cnt=0;

        std::chrono::high_resolution_clock::time_point t;
        inline void start(){
            t = std::chrono::high_resolution_clock::now();
        }
        inline void end(){
            auto tend = std::chrono::high_resolution_clock::now();
            time += std::chrono::duration_cast<std::chrono::milliseconds    >(tend-t).count();
            cnt+=1;
        }
        std::string info()const{
            return "time: "+std::to_string(time)+", cnt: "+std::to_string(cnt);
        }
        void clear(){
            time=cnt=0;
        }
    };

    class BuffCalculator : public rclcpp::Node {
    private:
        // 获得大符预测结果的最小结构体
        struct CalculatorData{
            std::array<double, 5> m_params;                     // 拟合参数
            std::chrono::system_clock::time_point m_startTime;  //第一帧时间
            Direction m_direction = Direction::UNKNOWN;         // 旋转方向
            double bigSpeed = 0.0;
            double anglerel = 0.0;
            double fitAngle = 0.0;
        }calculatorData,calculatorData_pass;


    protected:
        // 字段
        std::unique_ptr<Calculator> calculator; ///< 预测器

    protected:
        // 线程
        std::mutex calculatorData_lock;
        std::mutex buffData_lock;
        std::mutex mode_lock;
        std::mutex calculator_lock;
        std::atomic<bool>clearFlag = false;
        std::condition_variable ModeJustice;

    protected:
        // 消息
        rm_interface::msg::BuffData buffdata,buffdata_pass;   ///< 能量机关信息
        rclcpp::Publisher<decltype(buffdata)>::SharedPtr pub_data;      ///< 能量机关消息发送
        rclcpp::Subscription<decltype(buffdata)>::SharedPtr sub_data;   ///< 能量机关消息接收

        std_msgs::msg::String direction;
        rclcpp::Publisher<decltype(direction)>::SharedPtr pub_direction;

        std_msgs::msg::Float32 bigspeed,anglerel,fitAngle;
        rclcpp::Publisher<decltype(bigspeed)>::SharedPtr pub_bigspeed;
        rclcpp::Publisher<decltype(anglerel)>::SharedPtr pub_anglerel;
        rclcpp::Publisher<decltype(fitAngle)>::SharedPtr pub_fitAngle;

        std_msgs::msg::Float32MultiArray params;
        rclcpp::Publisher<decltype(params)>::SharedPtr pub_params;

        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_tracker_srv_;

        rclcpp::Publisher<foxglove_msgs::msg::ImageAnnotations>::SharedPtr pub_Annotation;

    protected:
        // 执行步骤
        void step1_calculate();

        void step2_publish();

        void bigPower_predict_thread();

    protected:
        // 数据
        bool isBigPower = false;
        bool bigPowerDataUpdate = false;

        //std::pair<double, double> calculateXY;      // 每次预测完的数据
        double calculateAngle = 0.0;

    protected:
        // 其他

        /**
        * @brief 得到大符角度，注意这里是利用参数计算出来的，相对于第一次识别的角度
        * @param[in] time          时间
        * @param[in] params        参数
        * @return double
        */
        inline double getAngleBig(double time,
                                const std::array<double, 5> &params) noexcept {
        return -params[0] * std::cos(params[1] * (time + params[2])) +
                params[3] * time + params[4];
        }

        /**
        * @brief 图像输入
        * @param img_msg 图像数据
        */
        void data_input(const rm_interface::msg::BuffData::SharedPtr msg);

        /**
        * @brief 不依赖Calculator计算大符角度
        * @param data CalculatorData数据
        */
        double m_calculate(CalculatorData& data,rm_interface::msg::BuffData buff_data);

        /**
        * @brief foxglove点集构成的ImageMarker箭头标-->
        * @param frame_header 时间戳
        * @param pt1 箭头起始点
        * @param pt2 箭头结束点
        * @param thickness 线粗
        * @param color 颜色
        */
        foxglove_msgs::msg::PointsAnnotation ArrowMarker(std_msgs::msg::Header& frame_header,
                const foxglove_msgs::msg::Point2& pt1,
                const foxglove_msgs::msg::Point2& pt2,
                float thickness, 
                const foxglove_msgs::msg::Color& color);
        /**
        * @brief ROS2格式时间转chrono格式时间
        * @param ros_time ROS2时间戳
        */
        std::chrono::system_clock::time_point rosTime2timePoint(const builtin_interfaces::msg::Time &ros_time) {
            auto rosTP =  std::chrono::seconds(ros_time.sec) + 
                                std::chrono::nanoseconds(ros_time.nanosec);
            return std::chrono::system_clock::time_point(rosTP);
        }

        /**
        * @brief 把长度为5的STD格式double数组转换为ROS2多维数组
        * @param data 长度为5的STD格式double数组
        * @return ROS2的多维数组
        */
        std_msgs::msg::Float32MultiArray toFloat32MultiArray(const std::array<double, 5> &data);

        /**
        * @brief 初始化foxglove的Point2
        * @param x x坐标
        * @param y y坐标
        * @return 初始化完成的foxglove_msgs::msg::Point2
        */
        foxglove_msgs::msg::Point2 setPoint2(float x,float y);

        /**
        * @brief 初始化foxglove的Color
        * @param r R通道百分比0.0～1.0
        * @param g G通道百分比0.0～1.0
        * @param b B通道百分比0.0～1.0
        * @param a Alpha通道百分比0.0～1.0
        * @return 初始化完成的foxglove_msgs::msg::Color
        */
        foxglove_msgs::msg::Color setColor(float r,float g,float b,float a);

    public:
        explicit BuffCalculator(const rclcpp::NodeOptions & options);
    };

}// namespace buff_calculator

#endif// IFR_ROS2_CV__PACKAGE_RM_BUFF_TRACKER__CALCULATOR__H