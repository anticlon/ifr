// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

#ifndef IFR_ROS2_CV__PACKAGE_RM_ARMOR_FINDER_NUMBER_CLASSIFIER_HPP
#define IFR_ROS2_CV__PACKAGE_RM_ARMOR_FINDER_NUMBER_CLASSIFIER_HPP

// OpenCV
#include <opencv2/opencv.hpp>

// STL
#include <cstddef>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "Armor.h"

namespace rm_armor_finder {
    class NumberClassifier {
    public:
        NumberClassifier(
                const std::string &model_path, const std::string &label_path, const double threshold,
                const std::vector<std::string> &ignore_classes = {});

        void extractNumbers(const cv::Mat &src, std::vector<Armor> &armors);

        void classify(std::vector<Armor> &armors);

        double threshold;

    private:
        cv::dnn::Net net_;
        std::vector<std::string> class_names_;
        std::vector<std::string> ignore_classes_;
    };
}// namespace rm_armor_finder

#endif// ARMOR_DETECTOR__NUMBER_CLASSIFIER_HPP_