#include "buff_calculator/Calculator_node.h"
#include "buff_calculator/Calculator.h"
#include <foxglove_msgs/msg/detail/color__struct.hpp>
#include <foxglove_msgs/msg/detail/image_annotations__struct.hpp>
#include <foxglove_msgs/msg/detail/point2__struct.hpp>
#include <builtin_interfaces/msg/duration.hpp>
#include <mutex>
#include <rclcpp/logging.hpp>
#include <rm_interface/msg/detail/buff_data__struct.hpp>
#include <shared_mutex>
#include <std_msgs/msg/detail/string__struct.hpp>
#include <thread>

namespace buff_calculator {

    BuffCalculator::BuffCalculator(const rclcpp::NodeOptions & options)
    :Node("BuffCalculator", options){
        
        // 预测器初始化
        RCLCPP_INFO(this->get_logger(), "Init: Calculator...");
        calculator = std::make_unique<Calculator>();

        // 大符预测线程初始化
        RCLCPP_INFO(this->get_logger(), "Init: Calculator Thread Init...");
        std::thread BigPowerCalculator_thread(&BuffCalculator::bigPower_predict_thread,this);
        BigPowerCalculator_thread.detach();

        // 订阅buff_tracker的BuffData
        sub_data = this->create_subscription<rm_interface::msg::BuffData>("/rm/buff/buffData",10,
                                                                    std::bind(&BuffCalculator::data_input, this, std::placeholders::_1));
        // 发布BuffData
        pub_data = this->create_publisher<rm_interface::msg::BuffData>("/rm/buff/predictData",10);
        // 发布调试用bigspeed
        pub_bigspeed = this->create_publisher<std_msgs::msg::Float32>("/rm/buff/calculator/bigspeed",10);
        // 发布调试用旋转方向
        pub_direction = this->create_publisher<std_msgs::msg::String>("/rm/buff/calculator/direction",10);
        // 发布调试用拟合角度
        pub_fitAngle = this->create_publisher<std_msgs::msg::Float32>("/rm/buff/calculator/fitAngle",10);
        // 发布调试用anglerel
        pub_anglerel = this->create_publisher<std_msgs::msg::Float32>("/rm/buff/calculator/anglerel",10);
        // 发布调试用标记
        pub_Annotation = this->create_publisher<foxglove_msgs::msg::ImageAnnotations>("/rm/buff/calculator/ImgMarker",10);
        // 发布调试用参数
        pub_params = this->create_publisher<std_msgs::msg::Float32MultiArray>("/rm/buff/calculator/params",10);

        // Reset tracker service
        using std::placeholders::_1;
        using std::placeholders::_2;
        using std::placeholders::_3;
        reset_tracker_srv_ = this->create_service<std_srvs::srv::Trigger>(
                "/rm/buff/reset", [this](
                                             const std_srvs::srv::Trigger::Request::SharedPtr,
                                             std_srvs::srv::Trigger::Response::SharedPtr response) {
                    clearFlag = true;
                    response->success = true;
                    response->message = "Clear Sucess";
                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "Calculator reset by service call!");
                    return;
                });

        RCLCPP_INFO(this->get_logger(), "Start Successfully");
    }

    void BuffCalculator::data_input(const rm_interface::msg::BuffData::SharedPtr msg){
        this->buffdata = *msg;
        step1_calculate();
        step2_publish();

    }

    void BuffCalculator::step1_calculate(){
        if (buffdata.has_target == false)return;

        auto step_start = this->now();
        if (clearFlag == true) {
            std::lock_guard<std::mutex>lock(calculator_lock);
            calculator->reset();
            clearFlag = false;
        }
        
        if (buffdata.mode == 1){
            // 新获得的数据写入buffdata_pass
            {
                std::lock_guard<std::mutex> lock(buffData_lock);
                buffdata_pass = buffdata;
                bigPowerDataUpdate = true;
            }
            // 根据能量机关模式设定条件变量并唤醒大符线程
            {
                std::lock_guard<std::mutex>lock(mode_lock);
                if(isBigPower == false){
                    isBigPower = true;
                    ModeJustice.notify_one();
                }
            }
            // 读取calculatorData获得大符角度
            {
                std::lock_guard<std::mutex> lock(calculatorData_lock);
                calculatorData = calculatorData_pass;

            }
            // 大符角度运算
            calculateAngle = m_calculate(calculatorData,buffdata);
        }else{
            // 根据能量机关模式设定条件变量
            {
                std::lock_guard<std::mutex>lock(mode_lock);
                if(isBigPower == true)isBigPower = false;
            }
            // 小符预测
            std::lock_guard<std::mutex>lock(calculator_lock);
            calculateAngle = calculator->calculate(buffdata.dvx, buffdata.dvy,
                                    rosTime2timePoint(buffdata.header.stamp), buffdata.delay, buffdata.mode);
        }

        // 输出处理结果
        //RCLCPP_INFO_STREAM(this->get_logger(), "输入: x=" << buffdata.dvx << ", y=" << buffdata.dvy
        //      << ", delay=" << buffdata.delay << " | "
        //      << "输出: (" << calculateAngle << ")");

        // 如果是跳变点，可以单独处理
        if (buffdata.update == 1)RCLCPP_INFO_STREAM(this->get_logger(), "检测到跳变点，时间戳: " << buffdata.header.stamp.sec << '.' << buffdata.header.stamp.nanosec);
        
        this->buffdata.angle = calculateAngle;

        // 输出运行时间
        //auto step_time = (this->now() - step_start).seconds() * 1000.0;
        //RCLCPP_INFO_STREAM(this->get_logger(), "run time = "<< step_time);
    }

    void BuffCalculator::step2_publish(){
            pub_data->publish(buffdata);
        
            if(pub_direction->get_subscription_count()){
                switch (calculatorData.m_direction) {
                case(Direction::UNKNOWN):
                    this->direction.data = "UNKNOWN";
                    break;
                case(Direction::STABLE):
                    this->direction.data = "STABLE";
                    break;
                case(Direction::CLOCKWISE):
                    this->direction.data = "CLOCKWISE";
                    break;
                case(Direction::ANTI_CLOCKWISE):
                    this->direction.data = "ANTI_CLOCKWISE";
                    break;
                }
                pub_direction->publish(direction);
            }
            if(pub_params->get_subscription_count())pub_params->publish(toFloat32MultiArray(calculatorData.m_params));

            if(pub_fitAngle->get_subscription_count()){
                this->fitAngle.data = calculatorData.fitAngle;
                pub_fitAngle->publish(fitAngle);
            }

            if(pub_Annotation->get_subscription_count()){
                // 调试用预测方向
                double theta{std::atan2(this->buffdata.dvy, this->buffdata.dvx)};
                theta += calculateAngle;
                this->buffdata.dvx = std::cos(theta);
                this->buffdata.dvy = std::sin(theta);
                foxglove_msgs::msg::ImageAnnotations annotation;
                annotation.points.emplace_back(ArrowMarker(buffdata.header,setPoint2(buffdata.rx*2,buffdata.ry*2),
                                                setPoint2(buffdata.rx*2 + buffdata.dvx*2 * buffdata.rad,buffdata.ry*2 + buffdata.dvy*2 * buffdata.rad),
                                                5,setColor(0.0,1.0,0.0,1.0)));
                pub_Annotation->publish(annotation);
            }
            if(pub_bigspeed->get_subscription_count()){
                this->bigspeed.data = calculatorData.bigSpeed;
                pub_bigspeed->publish(bigspeed);
            }
            if(pub_anglerel->get_subscription_count()){
                this->anglerel.data = calculatorData.anglerel;
                pub_anglerel->publish(anglerel);
            }
    }

    void BuffCalculator::bigPower_predict_thread(){
        rm_interface::msg::BuffData m_buffData;
        CalculatorData m_calculatorData;

        RCLCPP_INFO_STREAM(this->get_logger(),"Calculator Thread Start Successful,Thread ID:"<< std::this_thread::get_id());

        while(true){
            
            auto step_start = this->now();
            // 是否休眠
            {
                std::unique_lock<std::mutex> lock(mode_lock);
                ModeJustice.wait(lock, [&](){
                    if (isBigPower == false)RCLCPP_WARN(this->get_logger(),"Incorrect Mode ,Calculator Thread will Sleep");
                    return isBigPower;});
            }
            // 获得当前数据
            {
                std::unique_lock<std::mutex>lock(buffData_lock);
                m_buffData = buffdata_pass;
                if(bigPowerDataUpdate == false){
                    //RCLCPP_DEBUG(this->get_logger(),"NaN Data, Skip Calculator");
                    lock.unlock();
                    //std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }else{
                    bigPowerDataUpdate = false;
                }
            }
            // 进行预测
            {
                // 调用Calculator的calculate方法处理每个数据点
                std::lock_guard<std::mutex>lock(calculator_lock);
                calculator->calculate(m_buffData.dvx, m_buffData.dvy,
                                rosTime2timePoint(m_buffData.header.stamp), m_buffData.delay, m_buffData.mode);
                // 获取计算参数
                m_calculatorData.m_params = calculator->big.get_m_params();
                m_calculatorData.m_direction = calculator->get_direction();
                m_calculatorData.m_startTime = calculator->get_start_time();
                m_calculatorData.bigSpeed = calculator->get_bigspeed();
                m_calculatorData.anglerel = calculator->get_anglerel();
                try{
                    m_calculatorData.fitAngle = calculator->big.get_fitdata().second;
                }catch(...){
                    RCLCPP_INFO(this->get_logger(),"FitData:Empty List");
                }
            }
            // 更新预测参数
            {
                std::lock_guard<std::mutex>lock(calculatorData_lock);
                calculatorData_pass = m_calculatorData;
            }
            auto step_time = (this->now() - step_start).seconds() * 1000.0;
            RCLCPP_INFO_STREAM(this->get_logger(), "Calculator Success, Run Time = "<< step_time << "ms");
        }
        return;
    }

    double BuffCalculator::m_calculate(CalculatorData& data,rm_interface::msg::BuffData buff_data){
        double m_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
                      rosTime2timePoint(buffdata.header.stamp) - data.m_startTime)
                      .count() *
                  1e-9;
        double angle = getAngleBig(buff_data.delay + m_time, data.m_params) - getAngleBig(m_time, data.m_params);
        if (data.m_direction == Direction::ANTI_CLOCKWISE) { // 逆时针
            angle = -angle;
        }
        return angle;
    }

    foxglove_msgs::msg::Point2 BuffCalculator::setPoint2(float x,float y){
        foxglove_msgs::msg::Point2 temp;
        temp.set__x(x).set__y(y);
        return temp;
    }

    foxglove_msgs::msg::Color BuffCalculator::setColor(float r,float g,float b,float a){
        foxglove_msgs::msg::Color temp;
        temp.set__r(r).set__g(g).set__b(b).set__a(a);
        return temp;
    }

    foxglove_msgs::msg::PointsAnnotation BuffCalculator::ArrowMarker(std_msgs::msg::Header& frame_header,
                const foxglove_msgs::msg::Point2& pt1,
                const foxglove_msgs::msg::Point2& pt2,
                float thickness, 
                const foxglove_msgs::msg::Color& color){
        foxglove_msgs::msg::PointsAnnotation marker;
        marker.timestamp = frame_header.stamp;
        marker.thickness = thickness;
        marker.type = 4;

        marker.points.emplace_back(pt1);
        marker.points.emplace_back(pt2);

        // 计算箭头角度和箭头两侧点的位置
        double angle = atan2(pt1.y - pt2.y, pt1.x - pt2.x);
        double arrowLength = 10.0 * thickness; // 箭头长度与线宽成正比

        foxglove_msgs::msg::Point2 arrowPt1, arrowPt2;
        
        // 计算箭头两侧点
        arrowPt1.x = pt2.x + arrowLength * cosf(angle + M_PI/6.0);
        arrowPt1.y = pt2.y + arrowLength * sinf(angle + M_PI/6.0);
        
        arrowPt2.x = pt2.x + arrowLength * cosf(angle - M_PI/6.0);
        arrowPt2.y = pt2.y + arrowLength * sinf(angle - M_PI/6.0);

        marker.points.emplace_back(pt2);
        marker.points.emplace_back(arrowPt1);

        marker.points.emplace_back(pt2);
        marker.points.emplace_back(arrowPt2);

        marker.outline_colors.emplace_back(color);
        marker.outline_colors.emplace_back(color);
        marker.outline_colors.emplace_back(color);
        
        return marker;
    }

    // 转换为 Float32MultiArray
    std_msgs::msg::Float32MultiArray BuffCalculator::toFloat32MultiArray(const std::array<double, 5> &data) {
        std_msgs::msg::Float32MultiArray array;

        // 设置维度信息（1 维数组，长度 5）
        array.layout.dim.emplace_back(std_msgs::msg::MultiArrayDimension());
        array.layout.dim[0].label = "array_data";
        array.layout.dim[0].size = data.size();  // 5
        array.layout.dim[0].stride = 1;          // 连续存储

        // 填充数据（double -> float 转换）
        for (const auto &val : data) {
            array.data.emplace_back(static_cast<float>(val));
        }

        return array;
    }

}// namespace buff_calculator

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(buff_calculator::BuffCalculator)