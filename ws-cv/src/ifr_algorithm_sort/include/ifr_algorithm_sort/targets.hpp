#ifndef IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__TARGETS__HPP
#define IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__TARGETS__HPP

#include <cmath>
#include <initializer_list>
#include <limits>
#include <opencv2/core/base.hpp>
#include <opencv2/core/mat.hpp>
namespace ifr_algorithm_sort {


    /// 左上角位置 + 各边长表示
    template<typename T, size_t dim>
    struct BoundingBox;
    /// 中心点 + 体积 + 各边比例表示
    template<typename T, size_t dim>
    struct CenterBox;

    template<typename T, size_t dim>
    struct BoundingBox {
        static constexpr const size_t ElementSize = dim + dim;
        std::array<T, dim> position{};// 左上角坐标
        std::array<T, dim> lengths{}; // 各边长

        /// @brief 空构造
        BoundingBox() = default;
        /// @brief 参数构造
        BoundingBox(std::array<T, dim> p, std::array<T, dim> l) : position(std::move(p)), lengths(std::move(l)) {}
        /// @brief 参数构造
        BoundingBox(const std::initializer_list<T> &ele) {
            CV_Assert(ele.size() == ElementSize);
            auto it = ele.begin();
            for (size_t i = 0; i < dim; ++i) position[i] = *it++;
            for (size_t i = 0; i < dim; ++i) lengths[i] = *it++;
        }
        template<size_t D = dim, typename std::enable_if<D == 2, int>::type = 0>
        BoundingBox(T x, T y, T w, T h) : position({x, y}), lengths({w, h}) {
        }
        template<size_t D = dim, typename std::enable_if<D == 3, int>::type = 0>
        BoundingBox(T x, T y, T z, T w, T h, T l) : position({x, y, z}), lengths({w, h, l}) {
        }
        template<size_t D = dim, typename std::enable_if<D == 2, int>::type = 0>
        void set(T x, T y, T w, T h) {
            position[0] = x;
            position[1] = y;
            lengths[0] = w;
            lengths[1] = h;
        }
        template<size_t D = dim, typename std::enable_if<D == 3, int>::type = 0>
        void set(T x, T y, T z, T w, T h, T l) {
            position[0] = x;
            position[1] = y;
            position[2] = z;
            lengths[0] = w;
            lengths[1] = h;
            lengths[2] = l;
        }
        /// @brief 从CenterBox转换
        BoundingBox(const CenterBox<T, dim> &cbox) {
            // 计算各边长
            T productRatios = 1;
            for (int i = 0; i < dim - 1; ++i) {
                productRatios *= cbox.ratios[i];
            }
            this->lengths[dim - 1] = std::pow(cbox.volume / productRatios, 1.0 / dim);

            for (int i = dim - 2; i >= 0; --i) {
                this->lengths[i] = this->lengths[i + 1] * cbox.ratios[i];
            }

            // 计算左上角坐标
            for (int i = 0; i < dim; ++i) {
                this->position[i] = cbox.center[i] - this->lengths[i] / 2;
            }
        }

        constexpr inline T area() const {
            T volume = 1;
            for (int i = 0; i < dim; ++i) {
                volume *= lengths[i];
            }
            return volume;
        }

        /// @brief 获取中心点坐标
        constexpr inline std::array<T, dim> center() const {
            std::array<T, dim> center{};
            for (size_t i = 0; i < dim; ++i) center[i] = position[i] + lengths[i] / 2;
            return center;
        }

        /// @brief 获取到中心点欧氏距离的平方(从(0,0,...)开始)
        constexpr inline T centerLengthSquare() const {
            T l2 = 0;
            for (size_t i = 0; i < dim; ++i) {
                T v = position[i] + lengths[i] / 2;
                l2 += v * v;
            }
            return l2;
        }
        /// @brief 获取到中心点欧氏距离(从(0,0,...)开始)
        constexpr inline T centerLength() const { return std::sqrt(centerLengthSquare()); }

        // 计算两个BoundingBox的IOU
        constexpr T calculateIOU(const BoundingBox<T, dim> &box2) const {
            T intersectionVolume = 1;
            T unionVolume = 1;

            for (int i = 0; i < dim; ++i) {
                T intersectionStart = std::max(position[i], box2.position[i]);
                T intersectionEnd = std::min(position[i] + lengths[i], box2.position[i] + box2.lengths[i]);
                T intersectionLength = intersectionEnd - intersectionStart;

                if (intersectionLength < 0) {
                    intersectionVolume = 0;
                    break;
                }

                intersectionVolume *= intersectionLength;
            }

            if (intersectionVolume < std::numeric_limits<T>::epsilon()) return 0;
            unionVolume = area() + box2.area() - intersectionVolume;
            if (unionVolume < std::numeric_limits<T>::epsilon()) return 0;

            return intersectionVolume / unionVolume;
        }

        [[nodiscard]] inline bool operator==(const BoundingBox<T, dim> &other) const {
            return position == other.position && lengths == other.lengths;
        }
    };

    /// 中心点 + 体积 + 各边比例表示
    template<typename T, size_t dim>
    struct CenterBox {
        static constexpr const size_t ElementSize = dim + 1 + (dim - 1);
        std::array<T, dim> center{};    // 中心点坐标
        T volume{};                     // 体积
        std::array<T, dim - 1> ratios{};// 各边比例


        /// @brief 空构造
        CenterBox() = default;
        /// @brief 参数构造
        CenterBox(std::array<T, dim> c, T v, std::array<T, dim - 1> r)
            : center(std::move(c)), volume(std::move(v)), ratios(std::move(r)) {}
        /// @brief 参数构造
        CenterBox(const std::initializer_list<T> &ele) {
            CV_Assert(ele.size() == ElementSize);
            auto it = ele.begin();
            for (size_t i = 0; i < dim; ++i) center[i] = *it++;
            volume = *it++;
            for (size_t i = 0; i < dim - 1; ++i) ratios[i] = *it++;
        }
        /// @brief 从BoundingBox转换
        CenterBox(const BoundingBox<T, dim> &bbox) {
            // 计算中心点坐标
            this->center = bbox.center();
            // 计算体积
            this->volume = bbox.area();

            // 计算各边比例
            for (int i = 0; i < dim - 1; ++i) {
                this->ratios[i] = bbox.lengths[i] / bbox.lengths[i + 1];
            }
        }
        /// @brief 从cv::Mat构造
        CenterBox(const cv::Mat &m) {
            fromMat(m);
        }

        void toMat(cv::Mat &m) const {
            CV_DbgAssert((m.rows == 1 && m.cols >= ElementSize) || (m.cols == 1 && m.rows >= ElementSize));
            for (size_t i = 0; i < dim; ++i) m.at<T>(i) = center[i];
            m.at<T>(dim) = volume;
            for (size_t i = 0; i < dim - 1; ++i) m.at<T>(dim + 1 + i) = ratios[i];
        }

        void fromMat(const cv::Mat &m) {
            CV_DbgAssert((m.rows == 1 && m.cols >= ElementSize) || (m.cols == 1 && m.rows >= ElementSize));
            for (size_t i = 0; i < dim; ++i) center[i] = m.at<T>(i);
            volume = m.at<T>(dim);
            for (size_t i = 0; i < dim - 1; ++i) ratios[i] = m.at<T>(dim + 1 + i);
        }

        [[nodiscard]] inline bool operator==(const CenterBox<T, dim> &other) const {
            return center == other.center && volume == other.volume && ratios == other.ratios;
        }
    };

}// namespace ifr_algorithm_sort
#endif// IFR_ROS2_CV__PACKAGE_IFR_ALGORITHM_SORT__TARGETS__HPP
