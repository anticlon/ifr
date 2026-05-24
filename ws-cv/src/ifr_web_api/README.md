# ifr_web_api

> Web API 接口节点（开发中）

## 用途

本功能包计划提供 Web API 接口功能，用于外部系统与 ROS2 节点通信。基于 Mongoose 嵌入式 Web 服务器实现。

## 状态

🚧 **开发中** - 当前仅包含基础框架，功能尚未完善。

## 核心组件

### WebAPI 类

```cpp
namespace ifr_web_api {
    class WebAPI {
        /**
         * @brief 初始化服务器
         * @param async 是否异步, false=直接在当前线程循环
         */
        void init(const std::string &url = "0.0.0.0:8001", bool async = false);
    };
}
```

## 依赖项

- `ifr_interface`, `ifr_common`
- Mongoose Web Server (已包含在 3rd 目录)

## 计划功能

- [ ] HTTP REST API 接口
- [ ] WebSocket 实时通信
- [ ] 参数远程配置
- [ ] 日志查看
- [ ] 图像流传输

## 注意事项

当前该功能包处于早期开发阶段，不建议在生产环境使用。
