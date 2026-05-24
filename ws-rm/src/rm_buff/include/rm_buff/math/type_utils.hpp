/**
 * @file type_utils.hpp
 * @author 张峰玮 (3480409161@qq.com)
 * @brief 几何向量类型概念及通用操作工具头文件
 * @date 2025-7-15
 */

#pragma once

#include <type_traits>
#include <opencv2/core.hpp>

namespace geom_utils_concepts
{

    /**
     * @brief 去除类型的 const 和引用限定
     */
    template <typename T>
    using base_type = std::remove_cv_t<std::remove_reference_t<T>>;

    /**
     * @brief 常用算术类型判断
     *
     * @note 支持 int, float, double 类型
     */
    template <typename T>
    struct vector_arithmetic : std::bool_constant<
        std::is_arithmetic_v<base_type<T>> &&
        (std::is_same_v<base_type<T>, int> ||
         std::is_same_v<base_type<T>, float> ||
         std::is_same_v<base_type<T>, double>)>
    {
    };

    // ---------------------------【二维向量】---------------------------

    /**
     * @brief 二维向量类型判断_1
     *
     * @note 拥有 x, y 成员，且为算术类型，不含 z 成员
     */
    template <typename T>
    struct vector_2_type_sub_1_impl
    {
        template <typename U>
        static auto test(int) -> decltype(
            std::declval<U>().x,
            std::declval<U>().y,
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>().x)>::value, int>(),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>().y)>::value, int>(),
            std::true_type());

        template <typename>
        static std::false_type test(...);

        // Check for absence of z member
        template <typename U>
        static auto has_z(int) -> decltype(std::declval<U>().z, std::true_type());
        template <typename>
        static std::false_type has_z(...);

        using type = decltype(test<T>(0));
        static constexpr bool value = type::value && !decltype(has_z<T>(0))::value;
    };

    template <typename T>
    struct vector_2_type_sub_1 : std::bool_constant<vector_2_type_sub_1_impl<T>::value> {};

    /**
     * @brief 二维向量类型判断_2
     *
     * @note 可通过 () 运算符访问元素，行为类似 1x2 矩阵
     */
    template <typename T>
    struct vector_2_type_sub_2_impl
    {
        template <typename U>
        static auto test(int) -> decltype(
            std::declval<U>()(0, 0),
            std::declval<U>()(0, 1),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>()(0, 0))>::value, int>(),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>()(0, 1))>::value, int>(),
            std::enable_if_t<U::rows == 1 && U::cols == 2, int>(),
            std::true_type());

        template <typename>
        static std::false_type test(...);

        using type = decltype(test<T>(0));
    };

    template <typename T>
    struct vector_2_type_sub_2 : std::bool_constant<vector_2_type_sub_2_impl<T>::type::value> {};

    /**
     * @brief 二维向量类型判断_3
     *
     * @note 可通过 () 运算符访问元素，行为类似 2x1 矩阵
     */
    template <typename T>
    struct vector_2_type_sub_3_impl
    {
        template <typename U>
        static auto test(int) -> decltype(
            std::declval<U>()(0, 0),
            std::declval<U>()(1, 0),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>()(0, 0))>::value, int>(),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>()(1, 0))>::value, int>(),
            std::enable_if_t<U::rows == 2 && U::cols == 1, int>(),
            std::true_type());

        template <typename>
        static std::false_type test(...);

        using type = decltype(test<T>(0));
    };

    template <typename T>
    struct vector_2_type_sub_3 : std::bool_constant<vector_2_type_sub_3_impl<T>::type::value> {};

    /**
     * @brief 二维向量类型判断_4
     *
     * @note cv::Vec<U,2> 类型，U 为基本算术类型
     */
    template <typename T, typename = void>
    struct vector_2_type_sub_4 : std::false_type {};

    template <typename T>
    struct vector_2_type_sub_4<T, std::enable_if_t<
        std::is_same_v<T, cv::Vec<typename T::value_type, 2>> &&
        vector_arithmetic<typename T::value_type>::value>> : std::true_type
    {
    };

    /**
     * @brief 二维向量类型判断（综合）
     */
    template <typename T>
    struct vector_2_type : std::bool_constant<
        vector_2_type_sub_1<T>::value ||
        vector_2_type_sub_2<T>::value ||
        vector_2_type_sub_3<T>::value ||
        vector_2_type_sub_4<T>::value>
    {
    };

    // ---------------------------【三维向量】---------------------------

    /**
     * @brief 三维向量类型判断_1
     *
     * @note 拥有 x, y, z 成员，且为算术类型
     */
    template <typename T>
    struct vector_3_type_sub_1_impl
    {
        template <typename U>
        static auto test(int) -> decltype(
            std::declval<U>().x,
            std::declval<U>().y,
            std::declval<U>().z,
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>().x)>::value, int>(),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>().y)>::value, int>(),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>().z)>::value, int>(),
            std::true_type());

        template <typename>
        static std::false_type test(...);

        using type = decltype(test<T>(0));
    };

    template <typename T>
    struct vector_3_type_sub_1 : std::bool_constant<vector_3_type_sub_1_impl<T>::type::value> {};

    /**
     * @brief 三维向量类型判断_2
     *
     * @note 行向量 1x3，可通过 () 运算符访问元素
     */
    template <typename T>
    struct vector_3_type_sub_2_impl
    {
        template <typename U>
        static auto test(int) -> decltype(
            std::declval<U>()(0, 0),
            std::declval<U>()(0, 1),
            std::declval<U>()(0, 2),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>()(0, 0))>::value, int>(),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>()(0, 1))>::value, int>(),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>()(0, 2))>::value, int>(),
            std::enable_if_t<U::rows == 1 && U::cols == 3, int>(),
            std::true_type());

        template <typename>
        static std::false_type test(...);

        using type = decltype(test<T>(0));
    };

    template <typename T>
    struct vector_3_type_sub_2 : std::bool_constant<vector_3_type_sub_2_impl<T>::type::value> {};

    /**
     * @brief 三维向量类型判断_3
     *
     * @note 列向量 3x1，可通过 () 运算符访问元素
     */
    template <typename T>
    struct vector_3_type_sub_3_impl
    {
        template <typename U>
        static auto test(int) -> decltype(
            std::declval<U>()(0, 0),
            std::declval<U>()(1, 0),
            std::declval<U>()(2, 0),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>()(0, 0))>::value, int>(),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>()(1, 0))>::value, int>(),
            std::enable_if_t<vector_arithmetic<decltype(std::declval<U>()(2, 0))>::value, int>(),
            std::enable_if_t<U::rows == 3 && U::cols == 1, int>(),
            std::true_type());

        template <typename>
        static std::false_type test(...);

        using type = decltype(test<T>(0));
    };

    template <typename T>
    struct vector_3_type_sub_3 : std::bool_constant<vector_3_type_sub_3_impl<T>::type::value> {};

    /**
     * @brief 三维向量类型判断_4
     *
     * @note cv::Vec<U,3> 类型，U 为基本算术类型
     */
    template <typename T, typename = void>
    struct vector_3_type_sub_4 : std::false_type {};

    template <typename T>
    struct vector_3_type_sub_4<T, std::enable_if_t<
        std::is_same_v<T, cv::Vec<typename T::value_type, 3>> &&
        vector_arithmetic<typename T::value_type>::value>> : std::true_type
    {
    };

    /**
     * @brief 三维向量类型判断（综合）
     */
    template <typename T>
    struct vector_3_type : std::bool_constant<
        vector_3_type_sub_1<T>::value ||
        vector_3_type_sub_2<T>::value ||
        vector_3_type_sub_3<T>::value ||
        vector_3_type_sub_4<T>::value>
    {
    };

    // ---------------------------【辅助模板】---------------------------
    namespace details
    {
        template <typename>
        constexpr bool always_false = false; //!< 用于静态断言

        // Tag dispatching types for vector access
        struct xy_member_tag {};
        struct mat_1x2_tag {};
        struct mat_2x1_tag {};
        struct mat_1x3_tag {};
        struct mat_3x1_tag {};
        struct vec_array_tag {};

        // Get tag for x accessor
        template <typename T>
        using get_x_tag = std::conditional_t<
            vector_2_type_sub_1<T>::value || vector_3_type_sub_1<T>::value,
            xy_member_tag,
            std::conditional_t<
                vector_2_type_sub_2<T>::value,
                mat_1x2_tag,
                std::conditional_t<
                    vector_2_type_sub_3<T>::value || vector_3_type_sub_3<T>::value,
                    mat_3x1_tag,  // Both 2x1 and 3x1 use (0,0) for x
                    std::conditional_t<
                        vector_2_type_sub_4<T>::value || vector_3_type_sub_4<T>::value,
                        vec_array_tag,
                        std::conditional_t<
                            vector_3_type_sub_2<T>::value,
                            mat_1x3_tag,
                            void
                        >
                    >
                >
            >
        >;

        // Get tag for y accessor
        template <typename T>
        using get_y_tag = std::conditional_t<
            vector_2_type_sub_1<T>::value || vector_3_type_sub_1<T>::value,
            xy_member_tag,
            std::conditional_t<
                vector_2_type_sub_2<T>::value,
                mat_1x2_tag,
                std::conditional_t<
                    vector_2_type_sub_3<T>::value,
                    mat_2x1_tag,
                    std::conditional_t<
                        vector_3_type_sub_3<T>::value,
                        mat_3x1_tag,
                        std::conditional_t<
                            vector_2_type_sub_4<T>::value || vector_3_type_sub_4<T>::value,
                            vec_array_tag,
                            std::conditional_t<
                                vector_3_type_sub_2<T>::value,
                                mat_1x3_tag,
                                void
                            >
                        >
                    >
                >
            >
        >;

        // Get tag for z accessor
        template <typename T>
        using get_z_tag = std::conditional_t<
            vector_3_type_sub_1<T>::value,
            xy_member_tag,
            std::conditional_t<
                vector_3_type_sub_2<T>::value,
                mat_1x3_tag,
                std::conditional_t<
                    vector_3_type_sub_3<T>::value,
                    mat_3x1_tag,
                    std::conditional_t<
                        vector_3_type_sub_4<T>::value,
                        vec_array_tag,
                        void
                    >
                >
            >
        >;
    }

    /**
     * @brief 提取向量 x 分量（支持 2D/3D 向量）- x/y 成员访问
     */
    template <typename T>
    constexpr auto get_x_impl(const T &v, details::xy_member_tag) noexcept
    {
        return v.x;
    }

    /**
     * @brief 提取向量 x 分量 - 1x2 行矩阵访问
     */
    template <typename T>
    constexpr auto get_x_impl(const T &v, details::mat_1x2_tag) noexcept
    {
        return v(0, 0);
    }

    /**
     * @brief 提取向量 x 分量 - 2x1/3x1 列矩阵访问
     */
    template <typename T>
    constexpr auto get_x_impl(const T &v, details::mat_3x1_tag) noexcept
    {
        return v(0, 0);
    }

    /**
     * @brief 提取向量 x 分量 - cv::Vec 数组访问
     */
    template <typename T>
    constexpr auto get_x_impl(const T &v, details::vec_array_tag) noexcept
    {
        return v[0];
    }

    /**
     * @brief 提取向量 x 分量 - 1x3 行矩阵访问
     */
    template <typename T>
    constexpr auto get_x_impl(const T &v, details::mat_1x3_tag) noexcept
    {
        return v(0, 0);
    }

    /**
     * @brief 提取向量 x 分量（支持 2D/3D 向量）
     * @tparam T 向量类型（需满足 vector_2_type 或 vector_3_type）
     * @param v 向量实例
     * @return x 分量值
     */
    template <typename T,
              typename = std::enable_if_t<vector_2_type<T>::value || vector_3_type<T>::value>>
    constexpr auto get_x(const T &v) noexcept
    {
        return get_x_impl(v, details::get_x_tag<T>{});
    }

    /**
     * @brief 提取向量 y 分量（支持 2D/3D 向量）- x/y 成员访问
     */
    template <typename T>
    constexpr auto get_y_impl(const T &v, details::xy_member_tag) noexcept
    {
        return v.y;
    }

    /**
     * @brief 提取向量 y 分量 - 1x2 行矩阵访问
     */
    template <typename T>
    constexpr auto get_y_impl(const T &v, details::mat_1x2_tag) noexcept
    {
        return v(0, 1);
    }

    /**
     * @brief 提取向量 y 分量 - 2x1 列矩阵访问
     */
    template <typename T>
    constexpr auto get_y_impl(const T &v, details::mat_2x1_tag) noexcept
    {
        return v(1, 0);
    }

    /**
     * @brief 提取向量 y 分量 - 3x1 列矩阵访问
     */
    template <typename T>
    constexpr auto get_y_impl(const T &v, details::mat_3x1_tag) noexcept
    {
        return v(1, 0);
    }

    /**
     * @brief 提取向量 y 分量 - cv::Vec 数组访问
     */
    template <typename T>
    constexpr auto get_y_impl(const T &v, details::vec_array_tag) noexcept
    {
        return v[1];
    }

    /**
     * @brief 提取向量 y 分量 - 1x3 行矩阵访问
     */
    template <typename T>
    constexpr auto get_y_impl(const T &v, details::mat_1x3_tag) noexcept
    {
        return v(0, 1);
    }

    /**
     * @brief 提取向量 y 分量（支持 2D/3D 向量）
     * @tparam T 向量类型（需满足 vector_2_type 或 vector_3_type）
     * @param v 向量实例
     * @return y 分量值
     */
    template <typename T,
              typename = std::enable_if_t<vector_2_type<T>::value || vector_3_type<T>::value>>
    constexpr auto get_y(const T &v) noexcept
    {
        return get_y_impl(v, details::get_y_tag<T>{});
    }

    /**
     * @brief 提取向量 z 分量（仅支持 3D 向量）- z 成员访问
     */
    template <typename T>
    constexpr auto get_z_impl(const T &v, details::xy_member_tag) noexcept
    {
        return v.z;
    }

    /**
     * @brief 提取向量 z 分量 - 1x3 行矩阵访问
     */
    template <typename T>
    constexpr auto get_z_impl(const T &v, details::mat_1x3_tag) noexcept
    {
        return v(0, 2);
    }

    /**
     * @brief 提取向量 z 分量 - 3x1 列矩阵访问
     */
    template <typename T>
    constexpr auto get_z_impl(const T &v, details::mat_3x1_tag) noexcept
    {
        return v(2, 0);
    }

    /**
     * @brief 提取向量 z 分量 - cv::Vec 数组访问
     */
    template <typename T>
    constexpr auto get_z_impl(const T &v, details::vec_array_tag) noexcept
    {
        return v[2];
    }

    /**
     * @brief 提取向量 z 分量（仅支持 3D 向量）
     * @tparam T 向量类型（需满足 vector_3_type）
     * @param v 3D 向量实例
     * @return z 分量值
     */
    template <typename T,
              typename = std::enable_if_t<vector_3_type<T>::value>>
    constexpr auto get_z(const T &v) noexcept
    {
        return get_z_impl(v, details::get_z_tag<T>{});
    }

    /**
     * @brief 将任意 3D 向量转换为 cv::Matx<Tp,3,1> 类型
     * @tparam Tp 目标数据类型
     * @tparam T 输入向量类型（需满足 vector_3_type）
     * @param v 输入向量实例
     * @return 转换后的 cv::Matx<Tp,3,1>
     */
    template <typename Tp, typename T,
              typename = std::enable_if_t<vector_3_type<T>::value>>
    constexpr auto cvtMatx31(const T &v) noexcept
    {
        return cv::Matx<Tp, 3, 1>(get_x(v), get_y(v), get_z(v));
    }

    /**
     * @brief 将任意 3D 向量转换为 cv::Vec<Tp,3> 类型
     * @tparam Tp 目标数据类型
     * @tparam T 输入向量类型（需满足 vector_3_type）
     * @param v 输入向量实例
     * @return 转换后的 cv::Vec<Tp,3>
     */
    template <typename Tp, typename T,
              typename = std::enable_if_t<vector_3_type<T>::value>>
    constexpr auto cvtVec3(const T &v) noexcept
    {
        return cv::Vec<Tp, 3>(get_x(v), get_y(v), get_z(v));
    }

    // Helper for convert3d - check if Target is cv::Vec
    template <typename Target>
    struct is_cv_vec_3 : std::false_type {};

    template <typename Tp>
    struct is_cv_vec_3<cv::Vec<Tp, 3>> : std::true_type {};

    // Helper for convert3d - check if Target is cv::Matx<*,3,1>
    template <typename Target>
    struct is_cv_matx_31 : std::false_type {};

    template <typename Tp>
    struct is_cv_matx_31<cv::Matx<Tp, 3, 1>> : std::true_type {};

    /**
     * @brief 通用 3D 向量类型转换为 cv::Vec<Tp,3>
     * @tparam Target 目标向量类型（cv::Vec<Tp,3>）
     * @tparam Source 源向量类型（需满足 vector_3_type）
     * @param v 待转换向量
     * @return 转换后的 Target 类型向量
     */
    template <typename Target, typename Source,
              std::enable_if_t<is_cv_vec_3<std::remove_cv_t<std::remove_reference_t<Target>>>::value &&
                               vector_3_type<Source>::value, int> = 0>
    constexpr Target convert3d(const Source &v) noexcept
    {
        using Tp = typename Target::value_type;
        Tp x = get_x(v), y = get_y(v), z = get_z(v);
        return Target{x, y, z};
    }

    /**
     * @brief 通用 3D 向量类型转换为 cv::Matx<Tp,3,1>
     * @tparam Target 目标向量类型（cv::Matx<Tp,3,1>）
     * @tparam Source 源向量类型（需满足 vector_3_type）
     * @param v 待转换向量
     * @return 转换后的 Target 类型向量
     */
    template <typename Target, typename Source,
              std::enable_if_t<is_cv_matx_31<std::remove_cv_t<std::remove_reference_t<Target>>>::value &&
                               vector_3_type<Source>::value, int> = 0>
    constexpr Target convert3d(const Source &v) noexcept
    {
        using Tp = typename Target::value_type;
        Tp x = get_x(v), y = get_y(v), z = get_z(v);
        return Target{x, y, z};
    }

} // namespace geom_utils_concepts
