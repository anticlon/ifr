/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组
/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group
/// 网站(Website): https://github.com/ifr-cv
/// 创建者(Creator): yuanlu <2573580691@qq.com>
#ifndef IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__WORKER__HPP
#define IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__WORKER__HPP
#include "rc24_ball_detect/common.hpp"
#include <atomic>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <string>
#include <thread>
#include <utility>

namespace rc24_ball_detect::util {


    /// @brief 一个顺序处理器, 允许多线程乱序输入数据, 并按顺序单线程调用
    template<typename It>
    class SeqConsumer {
        IFR_CLS_NCMC_P(SeqConsumer)
    public:
        using Item = It;
        using ItemIdx = size_t;
        using FuncOut = std::function<void(const Item &, const ItemIdx &)>;

        /// @brief 构造顺序处理器
        /// @param func 处理函数
        /// @param max_wait 最大等待时间, 超过则跳跃
        /// @param logger 日志器
        /// @param max_size 数据最大队列
        SeqConsumer(FuncOut func,
                    std::chrono::steady_clock::duration max_wait,
                    rclcpp::Logger logger,
                    size_t max_size = 64,
                    ItemIdx idx_start = 0);

        ~SeqConsumer();

        /// @brief 添加一个数据
        /// @param item 数据
        /// @param idx 数据id, id应递增
        void addData(const Item &item, const ItemIdx &idx);

        /// @brief 添加一个数据
        /// @param item 数据
        /// @param idx 数据id, id应递增
        void addData(Item &&item, const ItemIdx &idx);

        /// @brief 等待当前所有任务处理完成
        bool wait();

    private:
        rclcpp::Logger logger_;
        FuncOut func_;
        std::chrono::steady_clock::duration max_wait_;
        std::map<ItemIdx, Item> buffer_;
        ItemIdx next_expected_;//下一个等待的ID
        std::mutex handle_mutex_;
        std::condition_variable handle_cv_;
        std::thread worker_thread_;
        bool ok;
        size_t max_size_;

        std::atomic_intmax_t running_task_cnt_ = 0;
        std::condition_variable wait_cv_;

        /// @brief 确保buffer不超限
        void prune_buffer();

        /// @brief 顺序处理器
        void handler();
    };


    /// @brief 多线程工作器
    template<class In, class Out>
    class Worker final {
        IFR_CLS_NCMC_P(Worker)
    private:
        class WorkerClear {
        public:
            WorkerClear(const std::function<void()> &func) : func(func) {}
            ~WorkerClear() { func(); }

        private:
            const std::function<void()> &func;
        };

    public:
        using Input = In;
        using Output = Out;
        using ThreadIdx = size_t;///< idx范围: [0, n)
        using TaskIdx = size_t;
        using FuncWorker = std::function<Output(const Input &, const ThreadIdx &, const TaskIdx &)>;
        using FuncConsumer = std::function<void(const Output &, const TaskIdx &)>;

        using SeqC = SeqConsumer<Output>;
        using SeqCPtr = typename SeqC::SharedPtr;

    private:
        using InputAndID = std::pair<Input, TaskIdx>;

    public:
        /// @brief 创建一个多线程工作器
        /// @param worker 处理函数 输出(输入, 线程id, 任务id)
        /// @param consumer 处理函数 void(输出, 任务id)
        /// @param logger 日志器
        /// @param max_size 任务队列最大大小, 会先丢弃最老还没有被处理的数据
        /// @param n 线程数
        /// @details 此版本的处理将不会按顺序输出, 而会在处理完成时异步调用consumer
        Worker(FuncWorker worker, FuncConsumer consumer,
               rclcpp::Logger logger,
               size_t max_size = 64, size_t n = 7);

        /// @brief 创建一个多线程工作器
        /// @param worker 处理函数 输出(输入, 线程id, 任务id)
        /// @param consumer 顺序处理器 void(输出, 任务id)
        /// @param logger 日志器
        /// @param max_size 任务队列最大大小, 会先丢弃最老还没有被处理的数据
        /// @param n 线程数
        /// @details 此版本所有处理结果都将传递个SeqConsumer, 由其代理处理结果
        Worker(FuncWorker worker, SeqCPtr consumer,
               rclcpp::Logger logger,
               size_t max_size = 64, size_t n = 7);

        ~Worker();

        /// @brief 添加任务
        /// @param input 任务数据
        TaskIdx addTask(const Input &input);

        /// @brief 添加任务
        /// @param input 任务数据
        TaskIdx addTask(Input &&input);

        /// @brief 等待当前所有任务处理完成
        bool wait();

    private:
        std::vector<std::thread> workers_;//工作线程
        const FuncWorker worker_;         //工作方法
        const FuncConsumer consumer_;     //消费方法
        const SeqCPtr seq_c_;             //顺序器
        const rclcpp::Logger logger_;     // 日志器
        size_t max_size_;                 //最大数据量

        bool ok = true;
        std::queue<InputAndID> tasks_;//任务队列
        std::mutex tasks_mtx_;
        std::condition_variable tasks_cv_;
        size_t seq_num_ = 0;


        std::atomic_intmax_t running_task_cnt_ = 0;
        std::condition_variable wait_cv_;//等待结束

        /// @brief 处理线程执行
        void work_thread(const size_t &idx);

        /// @brief 确保tasks不超限
        void prune_task();
    };
}// namespace rc24_ball_detect::util

namespace rc24_ball_detect::util {
    template<typename It>
    SeqConsumer<It>::SeqConsumer(FuncOut func,
                                 std::chrono::steady_clock::duration max_wait,
                                 rclcpp::Logger logger,
                                 size_t max_size,
                                 ItemIdx idx_start)
        : logger_(logger),
          func_(std::move(func)),
          max_wait_(max_wait),
          max_size_(max_size),
          next_expected_(idx_start),
          ok(true) {
        assert(max_size > 0);
        worker_thread_ = std::thread(&SeqConsumer::handler, this);
    }

    template<typename It>
    SeqConsumer<It>::~SeqConsumer() {
        ok = false;
        handle_cv_.notify_all();
        if (worker_thread_.joinable()) worker_thread_.join();
        {
            std::lock_guard<std::mutex> lock(handle_mutex_);
            if (buffer_.size() > 0)
                RCLCPP_WARN_STREAM(logger_, "Unprocessed item before free: " << buffer_.size() << " it");
        }
    }

    template<typename It>
    void SeqConsumer<It>::addData(const Item &item, const ItemIdx &idx) {
        std::lock_guard<std::mutex> lock(handle_mutex_);
        buffer_[idx] = item;
        prune_buffer();
        handle_cv_.notify_all();
    }

    template<typename It>
    void SeqConsumer<It>::addData(Item &&item, const ItemIdx &idx) {
        std::lock_guard<std::mutex> lock(handle_mutex_);
        buffer_[idx] = std::move(item);
        prune_buffer();
        handle_cv_.notify_all();
    }

    template<typename It>
    bool SeqConsumer<It>::wait() {
        std::unique_lock<std::mutex> lock(handle_mutex_);
        wait_cv_.wait(lock, [this] { return buffer_.empty() || !ok; });
        return ok;
    }


    template<typename It>
    void SeqConsumer<It>::prune_buffer() {
        if (max_size_ > 0 && buffer_.size() > max_size_) {
            RCLCPP_WARN_STREAM(logger_, "Buffer size \"" << buffer_.size() << "\" exceeds the max_size \"" << max_size_ << "\", skipping old data");
        } else {
            return;
        }
        while (buffer_.size() > max_size_) {
            auto it = buffer_.begin();
            if (it->first < next_expected_) {
                // 如果最早的item早于预期，则跳过递增next_expected_
                buffer_.erase(it);
            } else {
                // 如果最早的item是预期或更老的，则递增next_expected_
                next_expected_ = it->first + 1;
                buffer_.erase(it);
            }
        }
    }

    template<typename It>
    void SeqConsumer<It>::handler() {
        while (ok) {
            std::optional<Item> item;
            ItemIdx idx_to_process;

            {
                std::unique_lock<std::mutex> lock(handle_mutex_);
                if (max_wait_.count() > 0) {
                    handle_cv_.wait_for(lock, max_wait_, [this] { return buffer_.count(next_expected_) > 0 || !ok; });
                } else {
                    handle_cv_.wait(lock, [this] { return buffer_.count(next_expected_) > 0 || !ok; });
                }

                if (!ok) return;

                if (buffer_.count(next_expected_) > 0) {
                    item = std::move(buffer_[next_expected_]);
                    ++running_task_cnt_;
                    idx_to_process = next_expected_;
                    buffer_.erase(next_expected_++);
                } else if (!buffer_.empty()) {
                    RCLCPP_WARN_STREAM(logger_, "Failed wait data \"" << next_expected_ << "\", after " << std::chrono::duration_cast<std::chrono::milliseconds>(max_wait_).count() << " ms");
                    auto it = buffer_.rbegin();
                    item = std::move(it->second);
                    ++running_task_cnt_;
                    idx_to_process = it->first;
                    next_expected_ = it->first + 1;
                    buffer_.clear();
                }
            }

            if (item) {
                try {
                    func_(*item, idx_to_process);
                } catch (std::exception &ex) {
                    RCLCPP_ERROR_STREAM(logger_, "Failed exec handler: \"" << idx_to_process << "\", " << typeid(ex).name() << ": " << ex.what());
                } catch (...) {
                    RCLCPP_ERROR_STREAM(logger_, "Failed exec handler: \"" << idx_to_process);
                }
                --running_task_cnt_;
                wait_cv_.notify_all();
            }
        }
    }
}// namespace rc24_ball_detect::util
namespace rc24_ball_detect::util {
    template<class In, class Out>
    void Worker<In, Out>::work_thread(const size_t &idx) {
        size_t seq_num;
        while (ok) {
            InputAndID task;
            {
                std::unique_lock<std::mutex> lock(tasks_mtx_);
                tasks_cv_.wait(lock, [this] { return !tasks_.empty() || !ok; });
                if (!ok) return;
                task = std::move(tasks_.front());
                tasks_.pop();
                ++running_task_cnt_;
            }
            seq_num = task.second;
            std::optional<Output> output;
            try {
                output = worker_(std::move(task.first), idx, seq_num);
            } catch (std::exception &ex) {
                RCLCPP_ERROR_STREAM(logger_, "Failed exec worker: \"" << idx << '|' << seq_num << "\", " << typeid(ex).name() << ": " << ex.what());
            } catch (...) {
                RCLCPP_ERROR_STREAM(logger_, "Failed exec worker: \"" << idx << '|' << seq_num);
            }
            if (output)
                try {
                    if (seq_c_) {
                        seq_c_->addData(std::move(*output), seq_num);
                    } else {
                        consumer_(std::move(*output), seq_num);
                    }
                } catch (std::exception &ex) {
                    RCLCPP_ERROR_STREAM(logger_, "Failed exec consumer: \"" << idx << '|' << seq_num << "\", " << typeid(ex).name() << ": " << ex.what());
                } catch (...) {
                    RCLCPP_ERROR_STREAM(logger_, "Failed exec consumer: \"" << idx << '|' << seq_num);
                }
            --running_task_cnt_;
            wait_cv_.notify_all();
        }
    }
    template<class In, class Out>
    void Worker<In, Out>::prune_task() {
        if (max_size_ > 0 && tasks_.size() > max_size_) {
            RCLCPP_WARN_STREAM(logger_, "Tasks size \"" << tasks_.size() << "\" exceeds the max_size \"" << max_size_ << "\", skipping old task");
            while (tasks_.size() > max_size_) tasks_.pop();
        }
    }
    template<class In, class Out>
    Worker<In, Out>::Worker(FuncWorker worker, FuncConsumer consumer,
                            rclcpp::Logger logger,
                            size_t max_size, size_t n)
        : worker_(worker),
          consumer_(consumer),
          seq_c_(nullptr),
          logger_(logger),
          max_size_(max_size) {
        assert(max_size > 0);
        assert(n > 0);
        for (size_t i = 0; i < n; ++i) {
            workers_.emplace_back(&Worker::work_thread, this, size_t(i));
        }
    }
    template<class In, class Out>
    Worker<In, Out>::Worker(FuncWorker worker, SeqCPtr consumer,
                            rclcpp::Logger logger,
                            size_t max_size, size_t n)
        : worker_(worker),
          seq_c_(consumer),
          logger_(logger),
          max_size_(max_size) {
        assert(max_size > 0);
        assert(n > 0);
        for (size_t i = 0; i < n; ++i) {
            workers_.emplace_back(&Worker::work_thread, this, size_t(i));
        }
    }

    template<class In, class Out>
    Worker<In, Out>::~Worker() {
        ok = false;
        tasks_cv_.notify_all();
        wait_cv_.notify_all();
        for (auto &worker: workers_) worker.join();
        {
            std::lock_guard<std::mutex> lock(tasks_mtx_);
            if (tasks_.size() > 0)
                RCLCPP_WARN_STREAM(logger_, "Unprocessed item before free: " << tasks_.size() << " it");
        }
    }

    template<class In, class Out>
    typename Worker<In, Out>::TaskIdx Worker<In, Out>::addTask(const Input &input) {
        TaskIdx idx;
        {
            std::lock_guard<std::mutex> lock(tasks_mtx_);
            idx = seq_num_++;
            tasks_.push(InputAndID(input, idx));
            prune_task();
        }
        tasks_cv_.notify_one();
        return idx;
    }

    template<class In, class Out>
    typename Worker<In, Out>::TaskIdx Worker<In, Out>::addTask(Input &&input) {
        TaskIdx idx;
        {
            std::lock_guard<std::mutex> lock(tasks_mtx_);
            idx = seq_num_++;
            tasks_.push(InputAndID(std::move(input), idx));
            prune_task();
        }
        tasks_cv_.notify_one();
        return idx;
    }
    template<class In, class Out>
    bool Worker<In, Out>::wait() {
        std::unique_lock<std::mutex> lock(tasks_mtx_);
        wait_cv_.wait(lock, [this] { return (tasks_.empty() && running_task_cnt_ <= 0) || !ok; });
        return ok;
    }
}// namespace rc24_ball_detect::util
#endif// IFR_ROS2_RC24__PACKAGE_RC24_BALL_DETECT__WORKER__HPP
