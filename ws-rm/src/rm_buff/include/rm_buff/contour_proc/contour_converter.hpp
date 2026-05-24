/**
 * @file contour_converter.hpp
 * @author 张峰玮 (3480409161@qq.com)
 * @brief 轮廓转化模块
 * @date 2025-4-12
 */

#pragma once

#include "rm_buff/contour_proc/contour_wrapper.hpp"

// 类型检验

/**
 * @brief 能用于 ContourWrapper 转化的类型判断
 */
template <typename T>
struct is_contour_wrapper_convertable : is_contour_wrapper_ptr<T>
{
};

/**
 * @brief 轮廓转化模块
 *
 * @note 该模块用于将传入的各种格式的轮廓数据转换为 std::shared_ptr<ContourWrapper<int>> 对象
 */
class ContourConverter
{
private:
    /**
     * @brief 将传入的 ContourWrapperPtrType 类型转化为 std::shared_ptr<ContourWrapper<int>> 对象
     */
    template <typename InputType,
              typename = std::enable_if_t<is_contour_wrapper_ptr<InputType>::value>>
    static Contour_ptr cvtContourWrapperImpl(const InputType &contour)
    {
        auto contour_int = convert<int>(contour);
        return contour_int;
    }

public:
    /**
     * @brief 将传入类型转化为 std::shared_ptr<ContourWrapper<int>> 对象
     *
     * @param contours 输入的轮廓数据
     * @return std::shared_ptr<ContourWrapper<int>> 转换后的轮廓数据
     */
    template <typename InputType,
              typename = std::enable_if_t<is_contour_wrapper_convertable<InputType>::value>>
    static Contour_ptr cvtContourWrapper(const InputType &contours)
    {
        // 如果是 ContourWrapperPtrType 类型，则直接转化
        if (is_contour_wrapper_ptr<InputType>::value)
        {
            return cvtContourWrapperImpl(contours);
        }
        // 否则，抛出异常
        else
        {
            throw std::runtime_error("Unsupported contour type");
        }
    }
};
