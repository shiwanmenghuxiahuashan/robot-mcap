#pragma once

#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "robot_mcap/recording_flow.hpp"

/// @file
/// @brief 预检注册表与内置检查。
/// @details 调用顺序：RecordingFlow 构造时注册内置检查，插件在 apply() 阶段追加检查，
///          activate() 阶段由 run_all() 运行全部检查并关闭注册表。关键不变量：注册表
///          一旦关闭就不再接受新增；运行期间检查对象由快照保活。本文件只依赖公共
///          recording_flow 接口，不包含插件 SDK 类型。
namespace robot_mcap::detail {

    /// @brief 实例级预检注册表。
    /// @details 插件在 apply() 阶段注册检查，RecordingFlow 在 activate 阶段运行并关闭
    ///          注册表；关闭后的新增会抛异常，而不是被静默忽略。所有方法线程安全；
    ///          run_all() 在锁外执行检查，因此检查可以回调 flow 的状态查询。
    class PrecheckRegistry final : public IPrecheckRegistry,
                                   public std::enable_shared_from_this<PrecheckRegistry> {
       public:
        /// @brief 注册一项检查。
        /// @param name 用于诊断和去重。
        /// @param precheck 检查对象，必须非空。
        /// @return 按内部 id 撤销本次注册的句柄；reset()/析构最多生效一次。
        /// @throws std::invalid_argument name 为空或 precheck 为空。
        /// @throws std::runtime_error 注册表已关闭或 name 重复。
        RegistrationHandle add(std::string name, std::shared_ptr<IPrecheck> precheck) override {
            if (name.empty() || !precheck) {
                throw std::invalid_argument("precheck name and object are required");
            }
            std::lock_guard lock(mutex_);
            if (closed_) {
                throw std::runtime_error("precheck registry is closed");
            }
            for (const auto& entry : entries_) {
                if (entry.name == name) {
                    throw std::runtime_error("duplicate precheck name: " + name);
                }
            }
            const auto id = next_id_++;
            entries_.push_back({id, std::move(name), std::move(precheck)});
            auto self = shared_from_this();
            return RegistrationHandle([self, id] { self->remove(id); });
        }

        /// @brief 关闭注册表并丢弃所有条目，可重复调用。
        /// @details RecordingFlow::stop() 在原生模块卸载前调用它来释放插件提供的检查对象；
        ///          此后 add() 失败，run_all() 返回空。
        void clear() {
            std::lock_guard lock(mutex_);
            closed_ = true;
            entries_.clear();
        }

        /// @brief 运行所有检查并关闭注册表。
        /// @details 先在锁内取快照，再在锁外执行：检查是插件代码，可能回调
        ///          IRecordingStatus 并获取 flow 的锁；若同时持有注册表锁，就会与 stop() 的
        ///          flow -> registry 加锁顺序相反，形成死锁。单项抛异常只记一条失败结果并
        ///          继续，调用方一次就能看到全部问题；快照持有 shared_ptr，即使运行期间句柄
        ///          被撤销，正在执行的检查对象也不会销毁。run_all 本身不禁止重复调用，也不
        ///          清空条目；只有 RecordingFlow 保证调用一次。
        /// @param context 预检所需的启动上下文。
        /// @return 按注册顺序排列的检查结果。
        std::vector<PrecheckResult> run_all(const StartContext& context) override {
            std::vector<Entry> entries;
            {
                std::lock_guard lock(mutex_);
                closed_ = true;
                entries = entries_;
            }
            std::vector<PrecheckResult> results;
            results.reserve(entries.size());
            for (auto& entry : entries) {
                try {
                    PrecheckResult result = entry.precheck->run(context);
                    result.name           = entry.name;
                    results.push_back(std::move(result));
                } catch (const std::exception& exception) {
                    results.push_back({entry.name, false, exception.what()});
                } catch (...) {
                    results.push_back({entry.name, false, "unknown precheck error"});
                }
            }
            return results;
        }

       private:
        /// @brief 注册表条目。
        /// @details id 是注册身份，注销按它精确匹配；name 是诊断名和重名判据。
        struct Entry {
            std::uint64_t              id = 0;    ///< 自增注册 id。
            std::string                name;      ///< 诊断名和去重名。
            std::shared_ptr<IPrecheck> precheck;  ///< 检查对象。
        };

        /// @brief 句柄的撤销回调。
        /// @details 在句柄析构或 reset() 时调用。注册表已 clear() 时找不到 id，静默返回；
        ///          撤销发生在析构路径上，不向调用方报告失败。
        /// @param id 要撤销的注册 id。
        void remove(std::uint64_t id) {
            std::lock_guard lock(mutex_);
            for (auto entry = entries_.begin(); entry != entries_.end(); ++entry) {
                if (entry->id == id) {
                    entries_.erase(entry);
                    return;
                }
            }
        }

        std::mutex         mutex_;            ///< 保护 entries_、next_id_ 和 closed_。
        std::vector<Entry> entries_;          ///< 保存顺序即 run_all 的执行顺序。
        std::uint64_t      next_id_ = 1;      ///< 自增注册 id，0 从不分配。
        bool               closed_  = false;  ///< 置位后不再复位，add() 据此拒绝迟到注册。
    };

    /// @brief 注册内置的输出可写和剩余空间检查。
    /// @details 返回的句柄必须由 RecordingFlow 持有，否则检查会在句柄析构时被撤销。注册
    ///          顺序就是 run_all 的执行顺序：free_space 依赖 output_writable 先创建输出
    ///          目录；调换顺序后 space() 可能在目录不存在时失败。
    /// @param registry 要注册检查的注册表。
    /// @return 两项内置检查的注册句柄。
    std::vector<RegistrationHandle> add_base_prechecks(PrecheckRegistry& registry);

}  // namespace robot_mcap::detail
