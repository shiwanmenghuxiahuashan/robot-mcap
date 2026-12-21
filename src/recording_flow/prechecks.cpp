#include "recording_flow/prechecks.hpp"

/// @file
/// @brief 内置预检实现。
/// @details 检查在录制核心 start() 之前运行，通过返回值报告失败而不抛异常；目录创建和
///          探测文件是真实副作用，不只验证权限位。两项检查只依赖 StartContext，不接触
///          Recorder 或插件类型。

#include <atomic>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

namespace robot_mcap::detail {
    namespace {

        /// @note 检查输出目录是否存在、可创建且实际可写。探测文件写入后立即删除。
        ///       只查权限位不够：磁盘满、只读挂载或安全软件拦截只有真正写入才暴露。
        class OutputWritablePrecheck final : public IPrecheck {
           public:
            PrecheckResult run(const StartContext& context) override {
                /// @note 空路径无法创建、探测或定位会话目录，直接判失败。
                if (context.output_directory.empty()) {
                    return {"", false, "output directory is empty"};
                }
                /// @note Recorder 会在这个目录下创建以 session_id 命名的独立会话目录；预检先
                ///       建好父目录，顺带发现路径被同名文件占用或无权限的情况。
                std::error_code error;
                std::filesystem::create_directories(context.output_directory, error);
                if (error) {
                    return {"", false, "cannot create output directory: " + error.message()};
                }
                /// @note 进程内原子计数器让并发运行的多个 flow 使用不同的探测文件名。
                static std::atomic<std::uint64_t> probe_counter{0};
                const auto                        probe =
                    context.output_directory /
                    (".robot_mcap_write_probe_" + std::to_string(probe_counter.fetch_add(1) + 1));
                /// @note trunc：跨进程残留的同名探测文件被清空重写，不会把旧内容当成本次写入。
                std::ofstream file(probe, std::ios::binary | std::ios::trunc);
                if (!file) {
                    return {"", false, "output directory is not writable"};
                }
                /// @note 真正写入一个字节并 flush；只打开文件成功不能证明介质可写。
                file.put('x');
                file.flush();
                /// @note 以 flush 后的流状态为准；close 的错误不再单独判断。
                const bool wrote = static_cast<bool>(file);
                /// @note 先 close 再删除：Windows 不允许删除被打开的文件。
                file.close();
                /// @note 删除失败被忽略：探测文件名仅在本进程内唯一，残留的同名文件会被下次
                ///       以 trunc 覆盖，不影响后续会话，也不应判预检失败。
                std::filesystem::remove(probe, error);
                if (!wrote) {
                    return {"", false, "writing the output probe failed"};
                }
                return {"", true, {}};
            }
        };

        /// @note 检查输出所在卷是否至少有调用方要求的剩余空间。这只是启动前估算，
        ///       录制过程中磁盘仍可能被其他进程占满。
        class FreeSpacePrecheck final : public IPrecheck {
           public:
            PrecheckResult run(const StartContext& context) override {
                /// @note 0 表示调用方没有提出空间要求（StartContext 的默认值），跳过系统调用；
                ///       它不是“要求 0 字节可用”的意思。
                if (context.required_free_bytes == 0) {
                    return {"", true, {}};
                }
                /// @note available 是当前进程实际可用的字节数，比 free 更接近可写余量。
                ///       目录此时应已由 output_writable 创建；路径不存在时这里返回错误。
                std::error_code error;
                const auto      space = std::filesystem::space(context.output_directory, error);
                if (error) {
                    return {"", false, "cannot determine free space: " + error.message()};
                }
                if (space.available < context.required_free_bytes) {
                    return {
                        "",
                        false,
                        "insufficient free space: need " +
                            std::to_string(context.required_free_bytes) + " bytes, have " +
                            std::to_string(space.available)
                    };
                }
                return {"", true, {}};
            }
        };

    }  // namespace

    std::vector<RegistrationHandle> add_base_prechecks(PrecheckRegistry& registry) {
        std::vector<RegistrationHandle> handles;
        handles.push_back(
            registry.add("output_writable", std::make_shared<OutputWritablePrecheck>())
        );
        handles.push_back(registry.add("free_space", std::make_shared<FreeSpacePrecheck>()));
        return handles;
    }

}  // namespace robot_mcap::detail
