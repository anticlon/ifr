#ifndef IFR_ROS2_CV__PACKAGE_IFR_COMMON__MACROS__HPP
#define IFR_ROS2_CV__PACKAGE_IFR_COMMON__MACROS__HPP

#include "./ext_types.h"

// #define IFR_ROS2_PKG_ROOT "/xxx/xxx/ifr-ros2/ws-cv/src/ifr_common"

/// @brief 获取相对于根目录的路径, 如果不是项目路径, 则会返回完整路径
inline constexpr static const char *__ifr_common_find_ros2_filename(const char *tgt) {
#ifdef IFR_ROS2_PKG_ROOT
    constexpr const char *DIR_STR = IFR_ROS2_PKG_ROOT;

    for (int i = 0; DIR_STR[i] != '\0'; ++i) {
        const auto &c1 = tgt[i];
        const auto &c2 = DIR_STR[i];
        if (c1 != c2 && !((c1 == '/' || c1 == '\\') && (c2 == '/' || c2 == '\\'))) return tgt;
    }

    int lastSlashPos = 0;
    for (int i = 0; DIR_STR[i] != '\0'; ++i) {
        if (DIR_STR[i] == '/') {
            lastSlashPos = i;
        }
    }
    return tgt + lastSlashPos + 1;
#else
    return tgt;
#endif
}

/// 文件名, 如果设置了宏IFR_ROS2_PKG_ROOT, 则会获取相对路径, 否则返回绝对路径
#define IFR_ROS2_FILENAME __ifr_common_find_ros2_filename(__FILE__)


/// 编译期间宏转字符串
#define IFR_STRINGIFY(x) #x
#define IFR_TOSTRING(x) IFR_STRINGIFY(x)


static constexpr const auto fname = IFR_ROS2_FILENAME;
/// 直接抛出逻辑错误
#define IFR_ASSERT_ERROR(msg) \
    throw std::logic_error(std::string("Assertion failed: ") + msg + ", at " + IFR_ROS2_FILENAME + ":" IFR_TOSTRING(__LINE__))


/// 断言非null, 多次执行!!
#if __COMPILER__ == __COMPILER_GCC__ || __COMPILER__ == __COMPILER_CLANG__
#define IFR_NOTNULL(expr) \
    (__builtin_expect(!!(expr), 1) ? (expr) : IFR_ASSERT_ERROR(#expr " must not be null"))
#else
#define IFR_NOTNULL(expr) \
    ((expr) ? (expr) : IFR_ASSERT_ERROR(#expr " must not be null"))
#endif

/// 断言
#define IFR_ASSERT(expr, msg)               \
    do {                                    \
        if (!(expr)) IFR_ASSERT_ERROR(msg); \
    } while (0)

#define IFR_ASSERT_D(expr) IFR_ASSERT(expr, #expr)


// 禁用复制构造函数和复制赋值运算符
#define IFR_CLS_NO_COPY_C(cls) \
private:                       \
    cls(const cls &) = delete; \
    cls &operator=(const cls &) = delete;

// 禁用移动构造函数和移动赋值运算符
#define IFR_CLS_NO_MOVE_C(cls) \
private:                       \
    cls(cls &&) = delete;      \
    cls &operator=(cls &&) = delete;

// 类指针
#define IFR_CLS_PTR(cls)                    \
public:                                     \
    using SharedPtr = std::shared_ptr<cls>; \
    using UniquePtr = std::unique_ptr<cls>; \
    using RawPtr = cls *;

// 无复制、无移动、定义指针
#define IFR_CLS_NMNC_P(cls) \
    IFR_CLS_PTR(cls)        \
    IFR_CLS_NO_COPY_C(cls)  \
    IFR_CLS_NO_MOVE_C(cls)


#endif// IFR_ROS2_CV__PACKAGE_IFR_COMMON__MACROS__HPP
