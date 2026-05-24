/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__COMMON__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__COMMON__HPP

#include <memory>


// 禁用复制构造函数和复制赋值运算符
#ifndef IFR_CLS_NO_COPY_C
#define IFR_CLS_NO_COPY_C(cls) \
private:                       \
    cls(const cls &) = delete; \
    cls &operator=(const cls &) = delete;
#endif

// 禁用移动构造函数和移动赋值运算符
#ifndef IFR_CLS_NO_MOVE_C
#define IFR_CLS_NO_MOVE_C(cls) \
private:                       \
    cls(cls &&) = delete;      \
    cls &operator=(cls &&) = delete;
#endif

// 类指针
#ifndef IFR_CLS_PTR
#define IFR_CLS_PTR(cls)                    \
public:                                     \
    using SharedPtr = std::shared_ptr<cls>; \
    using UniquePtr = std::unique_ptr<cls>; \
    using RawPtr = cls *;
#endif

// 无复制、无移动、定义指针
#ifndef IFR_CLS_NCMC_P
#define IFR_CLS_NCMC_P(cls) \
    IFR_CLS_PTR(cls)        \
    IFR_CLS_NO_COPY_C(cls)  \
    IFR_CLS_NO_MOVE_C(cls)
#endif

#define IFR_FILENAME __FILE__
#define IFR_STRINGIFY(x) #x
#define IFR_TOSTRING(x) IFR_STRINGIFY(x)
#define IFR_ASSERT_ERROR(msg) throw std::logic_error(std::string("Assertion failed: ") + msg + ", at " + IFR_FILENAME + ":" IFR_TOSTRING(__LINE__))
#if __COMPILER__ == __COMPILER_GCC__ || __COMPILER__ == __COMPILER_CLANG__
#define IFR_NOTNULL(expr) \
    (__builtin_expect(!!(expr), 1) ? (expr) : IFR_ASSERT_ERROR(#expr " must not be null"))
#else
#define IFR_NOTNULL(expr) \
    ((expr) ? (expr) : IFR_ASSERT_ERROR(#expr " must not be null"))
#endif

#define IFR_ASSERT(expr, msg)               \
    do {                                    \
        if (!(expr)) IFR_ASSERT_ERROR(msg); \
    } while (0)


#endif// IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__COMMON__HPP
