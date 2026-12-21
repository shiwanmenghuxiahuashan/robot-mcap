#include <atomic>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "robot_mcap/plugin_runtime.hpp"

/// @file
/// @brief RegistrationHandle 与 Scope 的实现。
/// @details 句柄保证撤销最多执行一次；Scope 把插件在 apply() 注册的回调分成
///          stop/wait/finalize/cleanup 四个阶段，每阶段只运行一次且逆序执行。这些回调决定
///          插件线程、写入器和服务的关闭顺序。

namespace robot_mcap {

    /// @brief RegistrationHandle 的共享状态。
    /// @details 句柄可能被移动或提前 reset()，共享状态保证撤销动作最多执行一次。active
    ///          的 CAS 是唯一判据；mutex 只保护 revoke 的移出。
    struct RegistrationHandle::State {
        std::mutex            mutex;         ///< 保护回调的移出。
        std::function<void()> revoke;        ///< 撤销回调。
        std::atomic<bool>     active{true};  ///< 是否仍可撤销。
    };

    /// @brief 用撤销回调构造句柄。
    RegistrationHandle::RegistrationHandle(std::function<void()> revoke)
        : state_(std::make_shared<State>()) {
        state_->revoke = std::move(revoke);
    }

    /// @brief 析构时撤销。
    RegistrationHandle::~RegistrationHandle() {
        reset();
    }

    /// @brief 移动构造。
    /// @details 移动后源对象 state_ 为空，析构不再撤销；目标对象接管唯一的所有权。
    RegistrationHandle::RegistrationHandle(RegistrationHandle&& other) noexcept
        : state_(std::move(other.state_)) {
    }

    /// @brief 移动赋值。
    /// @details 先撤销当前持有的注册，再接管新句柄；自赋值直接返回。
    RegistrationHandle& RegistrationHandle::operator=(RegistrationHandle&& other) noexcept {
        if (this != &other) {
            reset();
            state_ = std::move(other.state_);
        }
        return *this;
    }

    /// @brief 撤销最多一次。
    /// @details CAS 成功者才取出并执行回调。调用可能来自析构，因此吞掉撤销过程中的所有
    ///          异常；服务注册表会在运行时关闭时整体清理。
    void RegistrationHandle::reset() noexcept {
        if (!state_) {
            return;
        }
        /// @note CAS 失败说明先前的 reset() 已经撤销过，直接返回。
        bool expected = true;
        if (!state_->active.compare_exchange_strong(expected, false)) {
            return;
        }
        std::function<void()> revoke;
        {
            std::lock_guard lock(state_->mutex);
            revoke = std::move(state_->revoke);
        }
        if (revoke) {
            try {
                revoke();
            } catch (...) {
                /// @note 撤销注册是尽力而为，析构路径不能抛出异常。
            }
        }
    }

    /// @brief 句柄仍持有未撤销的注册时返回 true；reset() 或移动之后返回 false。
    RegistrationHandle::operator bool() const noexcept {
        return state_ && state_->active.load();
    }

    /// @brief Scope 的实现体。
    /// @details 四个回调列表按注册顺序保存，运行和撤销时都逆序。released 标志防止显式
    ///          release 之后析构重复清理。
    struct Scope::Impl {
        std::vector<std::function<void()>> stop_actions;          ///< stop 阶段回调。
        std::vector<std::function<void()>> wait_actions;          ///< wait 阶段回调。
        std::vector<std::function<void()>> finalize_actions;      ///< finalize 阶段回调。
        std::vector<std::function<void()>> cleanup_actions;       ///< cleanup 阶段回调。
        std::vector<RegistrationHandle>    handles;               ///< 接管的注册句柄。
        bool                               stop_ran     = false;  ///< stop 阶段是否已运行。
        bool                               wait_ran     = false;  ///< wait 阶段是否已运行。
        bool                               finalize_ran = false;  ///< finalize 阶段是否已运行。
        bool                               released     = false;  ///< release 阶段是否已运行。
    };

    namespace {

        /// @brief 逆序运行一组关闭回调并收集错误。
        std::vector<Status> run_actions(
            std::vector<std::function<void()>>& actions,
            const char*                         operation,
            const std::string&                  plugin_id
        ) {
            std::vector<Status> errors;
            /// @note 逆序执行，让后注册的清理先发生：后注册的动作通常依赖先注册的资源。
            ///       单个动作失败不阻止其余动作，关闭必须尽力完成。
            for (auto action = actions.rbegin(); action != actions.rend(); ++action) {
                try {
                    if (*action) {
                        (*action)();
                    }
                } catch (const std::exception& exception) {
                    errors.push_back(
                        {operation, {}, "plugin " + plugin_id + ": " + exception.what()}
                    );
                } catch (...) {
                    errors.push_back({operation, {}, "plugin " + plugin_id + ": unknown error"});
                }
            }
            return errors;
        }

        /// @brief 运行一个关闭阶段（只运行一次）。
        std::vector<Status> scope_phase(
            std::vector<std::function<void()>>& actions,
            bool&                               ran,
            const char*                         operation,
            const std::string&                  plugin_id
        ) {
            /// @note 每个阶段只运行一次；重复调用返回空结果。显式关闭和 Scope 析构因此不会
            ///       重复执行回调。
            if (ran) {
                return {};
            }
            ran = true;
            return run_actions(actions, operation, plugin_id);
        }

    }  // namespace

    /// @brief 构造空作用域。
    Scope::Scope() : impl_(std::make_unique<Impl>()) {
    }

    /// @brief 兜底释放。
    /// @details 正常路径由 PluginRuntime 显式调用过 release()；这里覆盖插件自行创建 Scope
    ///          或运行时中途放弃的情况，异常被吞掉。
    Scope::~Scope() {
        if (impl_ && !impl_->released) {
            try {
                release({});
            } catch (...) {
            }
        }
    }

    /// @brief 注册关闭阶段回调。
    /// @details 插件线程必须在 stop 中停止、在 wait 中 join；finalize 用于完成写入，并假设
    ///          生产者已经停止。apply 中创建的资源也要能在 activate 之前被回滚，因此
    ///          stop/wait 回调必须能处理“从未 activate”的状态。
    void Scope::on_stop(std::function<void()> action) {
        impl_->stop_actions.push_back(std::move(action));
    }

    /// @brief 注册等待动作。
    void Scope::on_wait(std::function<void()> action) {
        impl_->wait_actions.push_back(std::move(action));
    }

    /// @brief 注册 finalize 动作。
    void Scope::on_finalize(std::function<void()> action) {
        impl_->finalize_actions.push_back(std::move(action));
    }

    /// @brief 接管注册句柄，release 阶段最后逆序撤销：cleanup 回调仍能使用这些服务。
    void Scope::own(RegistrationHandle handle) {
        impl_->handles.push_back(std::move(handle));
    }

    /// @brief 注册清理动作。
    void Scope::on_cleanup(std::function<void()> action) {
        impl_->cleanup_actions.push_back(std::move(action));
    }

    /// @brief 运行 stop 阶段。
    std::vector<Status> Scope::run_stop(const std::string& plugin_id) {
        return scope_phase(impl_->stop_actions, impl_->stop_ran, "plugin_stop", plugin_id);
    }

    /// @brief 运行 wait 阶段。
    std::vector<Status> Scope::run_wait(const std::string& plugin_id) {
        return scope_phase(impl_->wait_actions, impl_->wait_ran, "plugin_wait", plugin_id);
    }

    /// @brief 运行 finalize 阶段。
    std::vector<Status> Scope::run_finalize(const std::string& plugin_id) {
        return scope_phase(
            impl_->finalize_actions,
            impl_->finalize_ran,
            "plugin_finalize",
            plugin_id
        );
    }

    /// @brief 第四阶段：先运行 cleanup 回调，再逆序撤销注册句柄。
    /// @details 句柄最后撤销，保证 cleanup 期间服务表仍然完整；release 可重复调用，Scope
    ///          析构会兜底。
    std::vector<Status> Scope::release(const std::string& plugin_id) {
        if (impl_->released) {
            return {};
        }
        impl_->released = true;
        std::vector<Status> errors =
            run_actions(impl_->cleanup_actions, "plugin_cleanup", plugin_id);
        /// @note 最后逆序撤销注册句柄，确保清理动作仍能使用已注册的服务；后注册的句柄先撤销，
        ///       与资源释放的 LIFO 顺序一致。
        for (auto handle = impl_->handles.rbegin(); handle != impl_->handles.rend(); ++handle) {
            handle->reset();
        }
        /// @note 句柄已 reset，析构这些对象不会再次撤销。
        impl_->handles.clear();
        return errors;
    }

}  // namespace robot_mcap
