# ifr_watcher

> 系统性能监控节点

## 用途

本功能包提供 ROS2 节点的性能监控功能，目前包含 CPU 使用率监控模块。可实时跟踪各节点的 CPU 占用情况，帮助识别性能瓶颈和优化系统资源分配。

## 节点

### Watcher (CPU 监控)

CPU 使用率监控节点，发布各节点各线程的 CPU 占用信息。

```bash
ros2 run ifr_watcher ifr_watcher_cpu
```

### TestNode (测试节点)

测试用的示例节点。

```bash
ros2 run ifr_watcher ifr_watcher_test_node
```

## 接口

### 发布的话题

| 话题名                   | 消息类型                                | 描述                | 频率              |
| ------------------------ | --------------------------------------- | ------------------- | ----------------- |
| `/ifr/watcher/cpu/infos` | `ifr_interface/msg/CpuWatcherInfoArray` | 各线程 CPU 占用信息 | 可配置 (默认 1Hz) |

### 服务

| 服务名                      | 服务类型                       | 描述             |
| --------------------------- | ------------------------------ | ---------------- |
| `/ifr/watcher/cpu/register` | `ifr_interface/srv/ThreadInfo` | 线程信息注册服务 |

### 参数

| 参数名   | 类型  | 默认值 | 范围     | 描述                |
| -------- | ----- | ------ | -------- | ------------------- |
| `period` | `int` | `1000` | 10~60000 | 更新和发布周期 (ms) |

## 核心原则

### 1. /proc 文件系统读取

在 Linux 系统上，通过读取 `/proc/[pid]/stat` 和 `/proc/[pid]/task/[tid]/stat` 获取 CPU 时间统计：

```cpp
// 读取进程/线程的 CPU 时间
Info::Info(const std::string &name, pid_t pid, pid_t tid)
    : path(root / "proc" / std::to_string(pid) / "task" / std::to_string(tid) / "stat") {}
```

### 2. CPU 使用率计算

```cpp
// CPU 时间差 / 系统时间差
const double jiffies = (stat.utime - info.utime) + (stat.stime - info.stime);
const auto use = jiffies / sysconf(_SC_CLK_TCK) / time_delta;
```

### 3. 自动注册机制

节点可通过 `RegisterClient` 自动向 Watcher 注册：

```cpp
#include "ifr_watcher/cpu_watcher.hpp"

// 方式1: 创建客户端对象
ifr_watcher::cpu::RegisterClient cpu_watcher{"MyThread", this};
cpu_watcher.update();  // 发送注册信息

// 方式2: 使用便捷宏
rclcpp::TimerBase::SharedPtr cpu_watcher =
    ifr_watcher::cpu::makeRegisterClient("ArmorFinder", this);
```

### 4. 多归属支持

一个线程可被多个模块注册，CPU 使用率会显示所有归属名称：

```cpp
// 线程 A 被 "Vision" 和 "Armor" 同时注册
// 输出: name: ["Vision", "Armor"], usage: 0.15
```

## 消息格式

### CpuWatcherInfo

```yaml
name: ["Vision", "ArmorFinder"] # 线程归属名称列表
pid: 12345 # 进程 ID
tid: 12346 # 线程 ID
usage: 0.15 # CPU 使用率 (0.0~1.0)
```

### CpuWatcherInfoArray

```yaml
infos:
  - name: ["Vision/Main"]
    pid: 12345
    tid: 12345
    usage: 0.05
  - name: ["Vision/Capture"]
    pid: 12345
    tid: 12346
    usage: 0.12
  - name: ["Vision/Process"]
    pid: 12345
    tid: 12347
    usage: 0.35
```

## 使用示例

### 启动监控

```bash
# 启动 CPU 监控
ros2 run ifr_watcher ifr_watcher_cpu

# 指定更新频率 (100ms = 10Hz)
ros2 run ifr_watcher ifr_watcher_cpu --ros-args -p period:=100
```

### 在节点中注册

```cpp
#include "ifr_watcher/cpu_watcher.hpp"
#include <rclcpp/rclcpp.hpp>

class MyNode : public rclcpp::Node {
    // 方式1: 成员变量
    ifr_watcher::cpu::RegisterClient cpu_watcher_{"MainThread", this};

public:
    MyNode() : Node("my_node") {
        // 方式2: 使用 Timer 定期更新
        cpu_watcher_.update<true>();  // true = 仅首次发送
    }
};
```

### 查看监控结果

```bash
# 查看话题
ros2 topic echo /ifr/watcher/cpu/infos

# 使用 rqt_topic
ros2 run rqt_topic rqt_topic
```

### 示例输出

```bash
$ ros2 topic echo /ifr/watcher/cpu/infos
infos:
- name:
  - "DahengCamera"
  pid: 12345
  tid: 12345
  usage: 0.025
- name:
  - "ArmorFinder"
  - "ArmorDetector"
  pid: 12346
  tid: 12346
  usage: 0.312
```

## 依赖项

- Linux 系统（依赖 `/proc` 文件系统）
- `ifr_interface`, `ifr_common`
- OpenCV（仅用于错误处理）

## 平台限制

⚠️ **仅支持 Linux 系统**

Windows 和其他平台不支持，因为在构造函数中有静态断言：

```cpp
static_assert(__OS__ == __OS_Linux__,
    "[ifr_watcher::cpu] Can only work under Linux");
```

## 性能影响

| 参数       | 影响                                |
| ---------- | ----------------------------------- |
| `period`   | 频率越高，Watcher 自身 CPU 占用越高 |
| 注册线程数 | 监控线程越多，数据采集开销越大      |

建议生产环境使用 `period=1000` (1Hz)，开发调试时可提高频率。

## 故障排除

| 问题         | 原因          | 解决方案                     |
| ------------ | ------------- | ---------------------------- |
| 无法编译     | 非 Linux 系统 | 仅在 Linux 上使用此包        |
| 线程未显示   | 未成功注册    | 检查 `RegisterClient` 初始化 |
| PID 显示错误 | 进程已退出    | 正常，Watcher 会自动清理     |
| 使用率略低   | 采样间隔限制  | 短时间的峰值可能未被捕捉     |
