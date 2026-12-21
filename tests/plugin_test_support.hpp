#pragma once

/// @file
/// @brief 原生测试模块与宿主测试共享的探针接口。
/// @details plugin_test_module.cpp 编译成共享库，plugin_runtime_test.cpp 动态加载它；两边
///          必须包含同一份定义，因为服务标识取自 typeid(T).name()，头文件或工具链不同会表现
///          为服务匹配失败，而不是编译错误。

#include <string>

namespace robot_mcap_test {

    /// @brief 宿主提供的探针。
    /// @details 原生模块只通过它记录事件，不直接观察测试进程内部状态。测试在 runtime 停止后
    ///          才销毁它，模块卸载前必须停止使用。
    class IProbe {
       public:
        virtual ~IProbe() = default;
        /// @brief 记录一条事件。
        /// @param event 事件名。
        virtual void record(const std::string& event) = 0;
    };

    /// @brief 原生模块提供的服务，由宿主侧插件消费。
    /// @details 实现对象由模块创建，删除代码也必须在模块内执行；测试用析构记录确认它先于模块
    ///          卸载、晚于消费者销毁。
    class IModuleService {
       public:
        virtual ~IModuleService() = default;
        /// @brief 探测调用。
        virtual void ping() const = 0;
    };

}  // namespace robot_mcap_test
