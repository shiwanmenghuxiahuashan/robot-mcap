#include <mcap/reader.hpp>
#include <nlohmann/json.hpp>
#include <rosbag2_storage/bag_metadata.hpp>
#include <rosbag2_storage/metadata_io.hpp>
#include <rosbag2_storage/topic_metadata.hpp>

#include "ros2_adapter.hpp"
#ifdef ROBOT_MCAP_ROS2_HUMBLE
#include <rosbag2_transport/qos.hpp>
#endif

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <fcntl.h>
#include <unistd.h>
#endif

/// @file
/// @brief Ros2MetadataWriter 的实现：用 MCAP Reader 统计已完成的会话，调用 Jazzy
///        MetadataIo 写 metadata.yaml，再原子改写清单。
/// @details 由宿主在 PluginRuntime::stop() 之后显式调用，核心不链接 ROS。关键不变量：
///          写入 metadata 的 topic 名称与类型、计数和时间范围必须来自 MCAP 本身而不是清单，
///          保证 ros2 bag info/play 看到的内容与数据文件一致；清单只用于确认终态、同步模式和
///          取数据卷路径。

namespace robot_mcap::ros2 {
    namespace {

        /// @brief JSON 类型别名。
        using Json = nlohmann::json;
        /// @brief 与 Jazzy rosbag2_storage::BagMetadata 的时间点类型一致，数值是 Unix epoch
        ///        起的纳秒。
        using TimePoint = std::chrono::time_point<std::chrono::high_resolution_clock>;

        /// @brief 统一 operation 名称，宿主据此区分收尾阶段和核心录制阶段的失败。
        /// @param detail 错误说明。
        /// @return 错误 Status。
        Status error(std::string detail) {
            return {"ros2_metadata", {}, std::move(detail)};
        }

        /// @brief 读取整个文本文件。
        /// @details 以下两个文本 I/O 辅助函数用异常报告失败，由 write() 转换成 Status；它们
        ///          不参与核心的 OutputSink 抽象，只服务适配层收尾。
        /// @param path 文件路径。
        /// @return 文件内容。
        std::string read_text_file(const std::filesystem::path& path) {
            std::ifstream file(path, std::ios::binary);
            if (!file) {
                throw std::runtime_error("cannot open " + path.string());
            }
            std::string contents(
                (std::istreambuf_iterator<char>(file)),
                std::istreambuf_iterator<char>()
            );
            if (file.bad()) {
                throw std::runtime_error("cannot read " + path.string());
            }
            return contents;
        }

        /// @brief 覆盖写整个文本文件。
        /// @param path 文件路径。
        /// @param contents 要写入的内容。
        void write_text_file(const std::filesystem::path& path, const std::string& contents) {
            std::ofstream file(path, std::ios::binary | std::ios::trunc);
            if (!file) {
                throw std::runtime_error("cannot create " + path.string());
            }
            file.write(contents.data(), static_cast<std::streamsize>(contents.size()));
            file.close();
            if (!file) {
                throw std::runtime_error("cannot write " + path.string());
            }
        }

        /// @brief 同步一个文件到稳定存储。
        /// @details 以下两个 sync 函数只在 POSIX 生效：open + fsync。目录项也要单独同步，崩溃后
        ///          才能保证 rename 结果持久；Windows 没有等价语义，退化为空操作，因此
        ///          durability=Sync 在 Windows 上得不到同等保证。
        /// @param path 文件路径。
        void sync_file(const std::filesystem::path& path) {
#ifndef _WIN32
            const int descriptor = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
            if (descriptor < 0) {
                throw std::system_error(errno, std::generic_category(), "open for sync");
            }
            const int result = ::fsync(descriptor);
            const int saved  = errno;
            ::close(descriptor);
            if (result != 0) {
                throw std::system_error(saved, std::generic_category(), "sync file");
            }
#else
            (void)path;
#endif
        }

        /// @brief 同步目录项到稳定存储。
        /// @param path 目录路径。
        void sync_directory(const std::filesystem::path& path) {
#ifndef _WIN32
            const int descriptor = ::open(path.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
            if (descriptor < 0) {
                throw std::system_error(errno, std::generic_category(), "open directory for sync");
            }
            const int result = ::fsync(descriptor);
            const int saved  = errno;
            ::close(descriptor);
            if (result != 0) {
                throw std::system_error(saved, std::generic_category(), "sync directory");
            }
#else
            (void)path;
#endif
        }

        /// @brief 把诊断转成清单 JSON 对象。
        /// @details 诊断对象按清单契约固定输出全部键：缺失的 topic/log_time_ns 写 null，
        ///          log_time_ns 用十进制字符串，避免 JSON 数字精度问题。
        Json diagnostic_json(const Ros2Diagnostic& diagnostic) {
            Json item;
            item["code"]        = diagnostic.code;
            item["severity"]    = diagnostic.severity;
            item["topic"]       = diagnostic.topic ? Json(*diagnostic.topic) : Json(nullptr);
            item["log_time_ns"] = diagnostic.log_time_ns
                                      ? Json(std::to_string(*diagnostic.log_time_ns))
                                      : Json(nullptr);
            item["detail"]      = diagnostic.detail;
            item["action"]      = diagnostic.action;
            return item;
        }

        /// @brief 原子改写 manifest.json。
        /// @details 以临时文件 + fsync + rename 覆盖 manifest.json，失败时删除临时文件并返回
        ///          Status；sync 为 true 时同步临时文件和会话目录。整个清单由 nlohmann::json
        ///          重新序列化（2 空格缩进、对象键按字典序），与核心写入器的字节布局不同，读取方
        ///          只能依赖 JSON 语义。rename 覆盖已有文件在 POSIX 上原子，Windows 分支未验证。
        Status rewrite_manifest(
            const std::filesystem::path& session_directory,
            Json&                        manifest,
            bool                         sync
        ) {
            if (!manifest.contains("diagnostics") || !manifest["diagnostics"].is_array()) {
                manifest["diagnostics"] = Json::array();
            }
            const auto manifest_path = session_directory / "manifest.json";
            const auto temp_path     = session_directory / "manifest.json.tmp";
            try {
                write_text_file(temp_path, manifest.dump(2) + "\n");
                if (sync) {
                    sync_file(temp_path);
                }
                std::filesystem::rename(temp_path, manifest_path);
                if (sync) {
                    sync_directory(session_directory);
                }
                return {};
            } catch (const std::exception& exception) {
                std::error_code ignored;
                /// @note 失败时删除临时文件。
                std::filesystem::remove(temp_path, ignored);
                return error(std::string("manifest rewrite failed: ") + exception.what());
            }
        }

    }  // namespace

    /// @brief 构造收尾写入器。
    /// @param options 写入选项。
    Ros2MetadataWriter::Ros2MetadataWriter(Ros2MetadataOptions options)
        : options_(std::move(options)) {
    }

    /// @brief 写 metadata.yaml 并改写 manifest.json。
    /// @details 只处理 v1 的单数据卷 files[0]。失败路径统一走 fail()，已写好的 MCAP 保持不动；
    ///          成功时先落 metadata.yaml，再让清单可见；清单改写失败会返回错误，此时磁盘上可能
    ///          已有 metadata.yaml 而清单未更新，读取方应以清单为准。
    Status Ros2MetadataWriter::write(
        const std::filesystem::path& session_directory,
        const Ros2SourceOptions&     source_options,
        const IRos2Diagnostics&      diagnostics
    ) const {
        /// @note 解析失败时清单结构不可信，无法标记 failed，只能直接返回错误。
        const auto manifest_path = session_directory / "manifest.json";
        Json       manifest;
        try {
            manifest = Json::parse(read_text_file(manifest_path));
        } catch (const std::exception& exception) {
            return error(std::string("cannot read manifest: ") + exception.what());
        }

        /// @note durability 缺失按 close 处理。后续所有 value() 都假定字段类型正确；遇到类型
        ///       不符会抛 type_error，本函数没有捕获，违反返回 Status 的约定（已知问题 F-07）。
        const bool sync = manifest.contains("durability") &&
                          manifest["durability"].value("requested_mode", "close") == "sync";

        /// @note 失败路径：写入 failed 状态和诊断后重写清单。重写也失败时只返回重写错误，
        ///       原始失败原因不会留下记录。
        auto fail = [&](const Status& cause) -> Status {
            manifest["ros2_replay"] = {{"state", "failed"}, {"metadata_path", nullptr}};
            Json root_diagnostics   = Json::array();
            if (manifest.contains("diagnostics") && manifest["diagnostics"].is_array()) {
                root_diagnostics = manifest["diagnostics"];
            }
            root_diagnostics.push_back(diagnostic_json(
                {"ros2_metadata_error",
                 "error",
                 std::nullopt,
                 std::nullopt,
                 cause.detail,
                 "retain_mcap_and_report_failed_metadata"}
            ));
            for (const auto& diagnostic : diagnostics.snapshot()) {
                root_diagnostics.push_back(diagnostic_json(diagnostic));
            }
            manifest["diagnostics"] = std::move(root_diagnostics);
            const Status rewritten  = rewrite_manifest(session_directory, manifest, sync);
            return rewritten.ok() ? cause : rewritten;
        };

        if (options_.fail_for_test) {
            return fail(error("injected metadata failure"));
        }
        /// @note 终态清单检查：必须 state=finalized、files 非空且首卷 finalized。
        if (manifest.value("state", "failed") != "finalized" || !manifest.contains("files") ||
            !manifest["files"].is_array() || manifest["files"].empty()) {
            return fail(error("session is not finalized"));
        }
        const auto&       file          = manifest["files"][0];
        const std::string relative_path = file.value("path", "");
        if (relative_path.empty() || file.value("state", "partial") != "finalized") {
            return fail(error("data file is not finalized"));
        }
        /// @note relative_path 直接与会话目录拼接，未按 session-v1 契约拒绝绝对路径、盘符和
        ///       '..'；当前信任清单由本进程核心写出。
        const auto data_path = session_directory / relative_path;
        if (!std::filesystem::exists(data_path)) {
            return fail(error("data file is missing: " + data_path.string()));
        }

        rosbag2_storage::BagMetadata metadata;
        try {
            /// @note 只读 summary 且不回退扫描：核心写出的 MCAP 必带 Summary 和 Statistics，
            ///       缺其中任何一项都无法生成一致的 metadata。
            mcap::McapReader reader;
            const auto       opened = reader.open(data_path.string());
            if (!opened.ok()) {
                return fail(error("cannot open MCAP: " + opened.message));
            }
            const auto summary = reader.readSummary(mcap::ReadSummaryMethod::NoFallbackScan);
            if (!summary.ok()) {
                return fail(error("cannot read MCAP summary: " + summary.message));
            }
            const auto statistics = reader.statistics();
            if (!statistics) {
                return fail(error("MCAP statistics are unavailable"));
            }

            /// @note 时间范围取 Statistics 中的最小/最大 log_time，与清单 files[] 的口径一致；
            ///       没有任何消息时 duration 显式归零，避免无符号下溢。
            const std::uint64_t start_ns    = statistics->messageStartTime;
            const std::uint64_t end_ns      = statistics->messageEndTime;
            const std::uint64_t duration_ns = statistics->messageCount == 0 ? 0 : end_ns - start_ns;
            const TimePoint     starting_time{
                std::chrono::nanoseconds(static_cast<std::int64_t>(start_ns))
            };
            const std::chrono::nanoseconds duration{static_cast<std::int64_t>(duration_ns)};

            /// @note 以下字段是 rosbag2 的外部契约：version 9 对应 Jazzy 的
            ///       rosbag2_bagfile_information（Humble 用头文件默认的 version 5）；
            ///       storage_identifier 必须为 "mcap"；relative_file_paths/files 指向会话目录内
            ///       的真实文件；starting_time 为 Unix epoch 纳秒，duration 为纳秒；
            ///       compression_* 空串表示未压缩；ros_distro 固定 jazzy（仅非 Humble 分支）。
            ///       bag_size 按 Jazzy 头文件说明不会序列化。
#ifndef ROBOT_MCAP_ROS2_HUMBLE
            metadata.version = 9;
#endif
            metadata.bag_size            = std::filesystem::file_size(data_path);
            metadata.storage_identifier  = "mcap";
            metadata.relative_file_paths = {relative_path};
            metadata.files.push_back(
                {relative_path,
                 starting_time,
                 duration,
                 static_cast<std::size_t>(statistics->messageCount)}
            );
            metadata.duration           = duration;
            metadata.starting_time      = starting_time;
            metadata.message_count      = statistics->messageCount;
            metadata.compression_format = "";
            metadata.compression_mode   = "";
#ifndef ROBOT_MCAP_ROS2_HUMBLE
            metadata.custom_data = {};
            metadata.ros_distro  = "jazzy";
#endif

            /// @note offered_qos_profiles 写的是配置中的订阅 QoS，不是发布端实际 QoS；channel
            ///       对应的 topic 不在配置里时回退默认 Ros2Qos。重复配置同名 topic 时后一项
            ///       覆盖前一项。
            std::map<std::string, Ros2Qos> qos_by_topic;
            for (const auto& topic : source_options.topics) {
                qos_by_topic[topic.topic] = topic.qos;
            }

            /// @note 按 MCAP channel id 升序，保证 metadata.yaml 的 topic 顺序稳定。
            auto                                                    channels = reader.channels();
            auto                                                    schemas  = reader.schemas();
            std::vector<std::pair<std::uint16_t, mcap::ChannelPtr>> ordered_channels(
                channels.begin(),
                channels.end()
            );
            std::sort(
                ordered_channels.begin(),
                ordered_channels.end(),
                [](const auto& left, const auto& right) { return left.first < right.first; }
            );
            for (const auto& [channel_id, channel] : ordered_channels) {
                rosbag2_storage::TopicMetadata topic;
#ifndef ROBOT_MCAP_ROS2_HUMBLE
                topic.id = channel_id;
#endif
                topic.name                 = channel->topic;
                topic.serialization_format = channel->messageEncoding;
                /// @note type 取 MCAP Schema 的 name（ROS 全名）。无 Schema 的 channel 会留下空
                ///       type，ros2 bag play 无法解析；本适配层注册的 channel 始终带 Schema。
                const auto schema = schemas.find(channel->schemaId);
                if (schema != schemas.end() && schema->second) {
                    topic.type = schema->second->name;
                }
                /// @note Jazzy 的 TopicMetadata::offered_qos_profiles 是 vector<rclcpp::QoS>，
                ///       序列化后包含完整策略列表和默认值；Humble 分支手工序列化成 YAML。
                ///       type_description_hash 保持空：核心不写 REP-2011 类型哈希，rosbag2 自录
                ///       文件这里通常是 RIHS01_...。
                const auto qos = qos_by_topic.find(channel->topic);
#ifndef ROBOT_MCAP_ROS2_HUMBLE
                topic.offered_qos_profiles.push_back(
                    qos == qos_by_topic.end() ? Ros2Qos{}.to_rclcpp() : qos->second.to_rclcpp()
                );
#else
                YAML::Node profiles(YAML::NodeType::Sequence);
                profiles.push_back(
                    rosbag2_transport::Rosbag2QoS(
                        qos == qos_by_topic.end() ? Ros2Qos{}.to_rclcpp() : qos->second.to_rclcpp()
                    )
                );
                topic.offered_qos_profiles = YAML::Dump(profiles);
#endif
                /// @note 计数来自 MCAP Statistics 的 channelMessageCounts，缺失条目按 0 处理。
                std::size_t count       = 0;
                const auto  count_entry = statistics->channelMessageCounts.find(channel_id);
                if (count_entry != statistics->channelMessageCounts.end()) {
                    count = static_cast<std::size_t>(count_entry->second);
                }
                metadata.topics_with_message_count.push_back({std::move(topic), count});
            }
            reader.close();
        } catch (const std::exception& exception) {
            return fail(error(std::string("metadata generation failed: ") + exception.what()));
        }

        try {
            /// @note MetadataIo::write_metadata 返回 void，Jazzy 实现直接用 ofstream 写
            ///       metadata.yaml，不检查打开/写入失败：Close 模式下普通 I/O 错误不会抛异常也
            ///       不会被这里发现；Sync 模式下随后的 fsync 会失败并进入 catch。metadata.yaml
            ///       本身不是原子发布。
            rosbag2_storage::MetadataIo io;
            io.write_metadata(session_directory.string(), metadata);
            if (sync) {
                sync_file(session_directory / "metadata.yaml");
            }
        } catch (const std::exception& exception) {
            return fail(error(std::string("metadata write failed: ") + exception.what()));
        }

        /// @note 先写 metadata.yaml，成功后才把清单标成 ready；清单改写失败会返回错误，此时
        ///       磁盘上可能已有 metadata.yaml 而清单未更新，读取方应以清单为准。
        manifest["ros2_replay"] = {{"state", "ready"}, {"metadata_path", "metadata.yaml"}};
        if (!manifest.contains("diagnostics") || !manifest["diagnostics"].is_array()) {
            manifest["diagnostics"] = Json::array();
        }
        for (const auto& diagnostic : diagnostics.snapshot()) {
            manifest["diagnostics"].push_back(diagnostic_json(diagnostic));
        }
        return rewrite_manifest(session_directory, manifest, sync);
    }

}  // namespace robot_mcap::ros2
