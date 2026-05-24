#pragma once

#include <vector>
#include <memory>

#include "rm_buff/feature/feature_node.h"

/**
 * @brief 神符原始检测结果结构体
 * @note 存储每帧的所有原始检测结果，包括筛选前和筛选后的特征
 */
struct RuneRawDetection
{
    // 原始检测结果（筛选前）
    std::vector<FeatureNode_ptr> raw_centers;           //!< 原始检测到的所有中心R
    std::vector<FeatureNode_ptr> raw_targets_inactive;  //!< 原始检测到的所有未激活靶心
    std::vector<FeatureNode_ptr> raw_targets_active;    //!< 原始检测到的所有激活靶心
    std::vector<FeatureNode_ptr> raw_fans_inactive;     //!< 原始检测到的所有未激活扇叶
    std::vector<FeatureNode_ptr> raw_fans_active;       //!< 原始检测到的所有激活扇叶

    // 筛选后的结果
    std::vector<FeatureNode_ptr> filtered_centers;          //!< 筛选后的中心R
    std::vector<FeatureNode_ptr> filtered_targets_inactive; //!< 筛选后的未激活靶心
    std::vector<FeatureNode_ptr> filtered_targets_active;   //!< 筛选后的激活靶心
    std::vector<FeatureNode_ptr> filtered_fans_inactive;    //!< 筛选后的未激活扇叶
    std::vector<FeatureNode_ptr> filtered_fans_active;      //!< 筛选后的激活扇叶

    // 最终配对结果
    using RuneFeatureCombo = std::tuple<FeatureNode_ptr, FeatureNode_ptr, FeatureNode_ptr>;
    std::vector<RuneFeatureCombo> matched_features;  //!< 配对好的特征（靶心、中心、扇叶）

    // 有效性标志
    bool valid = false;  //!< 检测结果是否有效

    /**
     * @brief 清空所有检测结果
     */
    void clear()
    {
        raw_centers.clear();
        raw_targets_inactive.clear();
        raw_targets_active.clear();
        raw_fans_inactive.clear();
        raw_fans_active.clear();

        filtered_centers.clear();
        filtered_targets_inactive.clear();
        filtered_targets_active.clear();
        filtered_fans_inactive.clear();
        filtered_fans_active.clear();

        matched_features.clear();
        valid = false;
    }
};
