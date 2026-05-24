/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): ifr-nx-1 <ifr-nx-1@ncut.edu.cn>
#ifndef IFR_ROS2_CV__PACKAGE_IFR_COMMON__CUDA_MEM_MAPPER__HPP
#define IFR_ROS2_CV__PACKAGE_IFR_COMMON__CUDA_MEM_MAPPER__HPP
#include <cstddef>
#include <cuda_runtime.h>
#include <ifr_common/ext_funcs.h>
#include <opencv2/core/base.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace ifr_common {
    /// @brief 内存映射池
    /// @details 提供内存与显存的映射
    class MemMapPool {
#define RAF_MMP_LOG(type, ...) RCLCPP_##type##_STREAM(logger_, "[MemMapPool] " << __VA_ARGS__)
#define RAF_MMP_LOG_CUDA(expr, err)                                                                          \
    do {                                                                                                     \
        auto result = expr;                                                                                  \
        static_assert(std::is_same_v<decltype(result), decltype(cudaError::cudaSuccess)>, "Need Cuda expr"); \
        if (result == cudaError::cudaSuccess) {                                                              \
            if constexpr (DEBUG) RAF_MMP_LOG(DEBUG, (#expr " = ") << result);                                \
        } else                                                                                               \
            RAF_MMP_LOG(ERROR, (#expr " = ") << result                                                       \
                                             << ", " << err                                                  \
                                             << " (" << cudaGetErrorName(result) << ")"                      \
                                             << "->" << cudaGetErrorString(result));                         \
    } while (0)
    private:
        std::vector<void *> cpu_ptrs;            ///< CPU指针保存
        std::unordered_map<intptr_t, void *> mem;///< CPU内存到GPU内存的映射
        rclcpp::Logger logger_;                  ///< 所属节点

        static inline intptr_t toKey(const void *const ptr) { return reinterpret_cast<intptr_t>(ptr); }

    public:
        MemMapPool(rclcpp::Logger logger) : logger_(logger) {}
        ~MemMapPool() {
            for (const auto &x: mem) {
                RAF_MMP_LOG(DEBUG, "Unregister host memory " << x.second);
                cudaHostUnregister(x.second);
            }
        }

        ///@brief 通过主机地址得到设备地址
        void *getDevicePointer(void *host_ptr, size_t size, bool readonly = false) {
            auto &dev_ptr = mem[toKey(host_ptr)];
            if (dev_ptr != nullptr) {
                return dev_ptr;
            } else {
                uint flag = cudaHostRegisterMapped | cudaHostRegisterPortable;
                if (readonly) flag |= cudaHostRegisterReadOnly;
                //else flag |= cudaHostRegisterIoMemory;
                RAF_MMP_LOG_CUDA(cudaHostRegister(host_ptr, size, flag), "Can NOT Reg Host Memory.");
                RAF_MMP_LOG_CUDA(cudaHostGetDevicePointer(&dev_ptr, host_ptr, 0), "Can NOT Map Host Memory.");
                if constexpr (DEBUG) RAF_MMP_LOG(DEBUG, "Get device memory" << dev_ptr);
                return dev_ptr;
            }
        }

        void malloc(void **cpu, void **gpu, size_t size) {
            *cpu = ::malloc(size);
            CV_Assert(*cpu != nullptr);
            cpu_ptrs.emplace_back(*cpu);
            *gpu = getDevicePointer(*cpu, size);
        }

        ///@brief 分配CPU与GPU共享的内存
        void malloc(cv::Mat &cpu, cv::cuda::GpuMat &gpu, cv::Size size, int type) {
            if (cpu.empty()) {
                cpu.create(size, type);
                gpu = cv::cuda::GpuMat(size, type, getDevicePointer(cpu.data, cpu.dataend - cpu.datastart));
            }
            CV_DbgAssert(cpu.size() == size && cpu.type() == type);
            CV_DbgAssert(gpu.size() == size && gpu.type() == type);
        }

        /// @brief 将已分配的CPU矩阵共享到GPU
        /// @param cpu 连续存储的CPU矩阵
        cv::cuda::GpuMat shareToGPU(const cv::Mat &cpu) {
            CV_Assert(cpu.isContinuous());
            return cv::cuda::GpuMat(cpu.rows, cpu.cols, cpu.type(), getDevicePointer(cpu.data, cpu.dataend - cpu.datastart));
        }
#undef RAF_MMP_LOG
#undef RAF_MMP_LOG_CUDA
    };
}// namespace ifr_common

#endif// IFR_ROS2_CV__PACKAGE_IFR_COMMON__CUDA_MEM_MAPPER__HPP
