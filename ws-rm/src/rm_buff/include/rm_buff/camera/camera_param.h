/**
 * @file camera_param.h
 * @brief 相机参数头文件 (stub for ROS2 compatibility)
 * @date 2025-04-19
 */

#pragma once

#include <opencv2/core.hpp>

/**
 * @brief 相机参数结构体
 * @note 这是一个stub实现，实际相机参数应通过ROS2 topic /camera/camera_info获取
 */
struct CameraParam
{
    // 相机内参矩阵 (3x3)
    cv::Mat cameraMatrix;

    // 畸变系数
    cv::Mat distCoeff;

    // 相机到关节的旋转矩阵
    cv::Mat cam2joint_rmat;

    // 相机到关节的平移向量
    cv::Mat cam2joint_tvec;

    // 图像尺寸
    int image_width = 1280;
    int image_height = 1024;
};

// 全局相机参数实例
extern CameraParam camera_param;
