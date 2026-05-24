#ifndef IFR_ROS2_CV__PACKAGE_HAIKANG_CAMERA__MEM_MANAGER__H
#define IFR_ROS2_CV__PACKAGE_HAIKANG_CAMERA__MEM_MANAGER__H

#include <functional>
#include <memory>
#include <mutex>
#include <vector>

namespace haikang_camera {
    template<class Ptr>
    class MemManager {
        static_assert(std::is_pointer_v<Ptr>, "Ptr must be a pointer type");

        using ReleaseFunc = std::function<void(Ptr)>;///< 释放对象方法
        using PtrAndCnt = std::pair<Ptr, int>;       ///< 指针及其计数

    public:
        /// @brief 构造
        /// @param rf 清理回调
        /// @param max_size 最大容量
        MemManager(ReleaseFunc rf, int max_size = 30) : rf(rf), capacity(max_size) {
            mem.resize(capacity);
            for (size_t i = 0; i < capacity; i++) mem[i].first = nullptr;
        }

        /// @brief 添加管理内容, 如果容量满则会自动释放最老的
        /// @param ptr 内容
        /// @param count 使用计数
        void addMem(Ptr ptr, int count) {
            if (count <= 0) return;
            {
                std::lock_guard lock(mtx);
                PtrAndCnt &it = mem[index];
                std::swap(it.first, ptr);
                it.second = count;
                index = (index + 1) % capacity;
            }
            if (ptr) rf(ptr);
        }

        /// @brief 归还一次内容, 计数归零后自动释放
        /// @param ptr 内容
        void returnMem(Ptr ptr) {
            if (!ptr) return;
            bool free = false;
            {
                std::lock_guard lock(mtx);
                for (size_t i = 0; i < capacity; i++) {
                    PtrAndCnt &it = mem[(index + i) % capacity];
                    if (it.first != ptr) continue;
                    if (--it.second > 0) break;
                    it.first = nullptr;
                    free = true;
                }
            }
            if (free) rf(ptr);
        }


    private:
        std::mutex mtx;///< 操作锁
        ReleaseFunc rf;///< 归还调用

        std::vector<PtrAndCnt> mem;
        const size_t capacity;
        size_t index = 0;
    };
}// namespace haikang_camera

#endif// IFR_ROS2_CV__PACKAGE_HAIKANG_CAMERA__MEM_MANAGER__H
