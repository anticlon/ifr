/**
 * @file logging.h
 * @author 张峰玮 (3480409161@qq.com)
 * @brief 终端信息打印与异常抛出宏定义
 * @date 2025-7-15
 */

#pragma once

#include <cstdio>
#include <stdexcept>
#include <string>
#include <rclcpp/logging.hpp>
#include <rclcpp/clock.hpp>

// 全局 logger 与 clock（由 rm_buff_node.cpp 在节点构造时设置）
extern rclcpp::Logger g_rm_buff_logger;
extern rclcpp::Clock::SharedPtr g_rm_buff_clock;

/**
 * @brief 高亮信息打印宏（紫色）
 *
 * @param msg 格式化信息，类似 printf
 */
#define VC_HIGHLIGHT_INFO(msg...)            \
    do                                       \
    {                                        \
        printf("\033[35m[   INFO   ] " msg); \
        printf("\033[0m\n");                 \
    } while (false)

/**
 * @brief 警告信息打印宏（黄色）
 *
 * @param msg 格式化信息，类似 printf
 */
#define VC_WARNING_INFO(msg...)              \
    do                                       \
    {                                        \
        printf("\033[33m[   WARN   ] " msg); \
        printf("\033[0m\n");                 \
    } while (false)

/**
 * @brief 成功信息打印宏（绿色）
 *
 * @param msg 格式化信息，类似 printf
 */
#define VC_PASS_INFO(msg...)                 \
    do                                       \
    {                                        \
        printf("\033[32m[   PASS   ] " msg); \
        printf("\033[0m\n");                 \
    } while (false)

/**
 * @brief 错误信息打印宏（红色）
 *
 * @param msg 格式化信息，类似 printf
 */
#define VC_ERROR_INFO(msg...)                \
    do                                       \
    {                                        \
        printf("\033[31m[   ERR    ] " msg); \
        printf("\033[0m\n");                 \
    } while (false)

/**
 * @brief 普通信息打印宏（默认颜色）
 *
 * @param msg 格式化信息，类似 printf
 */
#define VC_NORMAL_INFO(msg...)       \
    do                               \
    {                                \
        printf("[   INFO   ] " msg); \
        printf("\n");                \
    } while (false)

/**
 * @brief 带详细信息的异常抛出宏
 *
 * @param ... printf 格式的错误信息
 *
 * @note 宏会打印完整文件名、行号、函数名，并以红色/黄色高亮显示信息，
 *       然后抛出 std::runtime_error 异常。
 *
 * 使用示例：
 * @code
 * VC_THROW_ERROR("Invalid value: %d", 42);
 * @endcode
 *
 * 输出效果：
 * ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
 * [  ERROR  ] main.cpp:42 (functionName)
 * Invalid value: 42
 * ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
 */
#define VC_THROW_ERROR(msg...)                                                      \
    do                                                                              \
    {                                                                               \
        constexpr const char *_file_ = __FILE__;                                    \
        constexpr int _line_ = __LINE__;                                            \
        constexpr const char *_func_ = __func__;                                    \
                                                                                    \
        fprintf(stderr, "\033[31m");                                                \
        fprintf(stderr, "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");        \
        fprintf(stderr, "[  ERROR  ] %s:%d (%s)\n", _file_, _line_, _func_);        \
        fprintf(stderr, "\033[33m"); /* 转为黄色显示用户信息 */                     \
        fprintf(stderr, msg);                                                       \
        fprintf(stderr, "\033[0m\n"); /* 结束颜色 */                                \
        fprintf(stderr, "\033[31m");  /* 恢复红色 */                                \
        fprintf(stderr, "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\033[0m\n"); \
                                                                                    \
        char _msg_[1024];                                                           \
        snprintf(_msg_, sizeof(_msg_), "%s:%d (%s) | ", _file_, _line_, _func_);    \
        snprintf(_msg_ + strlen(_msg_), sizeof(_msg_) - strlen(_msg_), msg);        \
        throw std::runtime_error(_msg_);                                            \
    } while (false)

// ------------------------------------------------------------------
// rclcpp 版日志宏（自动使用全局 logger 与 clock，支持 1s THROTTLE）
// ------------------------------------------------------------------

#define RCLCPP_RM_INFO(msg, ...)  \
    RCLCPP_INFO(g_rm_buff_logger, msg, ##__VA_ARGS__)

#define RCLCPP_RM_WARN(msg, ...)  \
    RCLCPP_WARN(g_rm_buff_logger, msg, ##__VA_ARGS__)

#define RCLCPP_RM_ERROR(msg, ...) \
    RCLCPP_ERROR(g_rm_buff_logger, msg, ##__VA_ARGS__)

#define RCLCPP_RM_INFO_THROTTLE(msg, ...) \
    RCLCPP_INFO_THROTTLE(g_rm_buff_logger, *g_rm_buff_clock, 1000, msg, ##__VA_ARGS__)

#define RCLCPP_RM_WARN_THROTTLE(msg, ...) \
    RCLCPP_WARN_THROTTLE(g_rm_buff_logger, *g_rm_buff_clock, 1000, msg, ##__VA_ARGS__)

#define RCLCPP_RM_ERROR_THROTTLE(msg, ...) \
    RCLCPP_ERROR_THROTTLE(g_rm_buff_logger, *g_rm_buff_clock, 1000, msg, ##__VA_ARGS__)
