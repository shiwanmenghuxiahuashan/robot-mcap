#include "robot_mcap/mcap_file.hpp"

/// @file
/// @brief McapFile 的实现：把公共 McapFile 接口适配到上游 mcap::McapWriter。
/// @details 封装边界：本文件负责字符串/通道校验、重复注册复用、发布时间策略和 Status
///          映射；MCAP 记录布局、分块、索引和 summary 由上游生成。写入顺序：open 立即写出
///          magic 和 Header；register_channel 只登记，数据段里的 Schema/Channel 记录在首条
///          消息写入时才落盘，summary 在 finish 时重复全部已登记项；write 缓冲到 chunk；
///          finish 写 DataEnd、summary 和 footer。

#include <algorithm>
#include <limits>
#include <mcap/writer.hpp>
#include <memory>
#include <string_view>
#include <utility>
#include <vector>

#include "common/text.hpp"
#include "robot_mcap/io.hpp"

namespace robot_mcap {
    namespace {

        /// @brief 把项目内的 OutputSink 适配成上游 mcap::IWritable。
        /// @details 所有权：本对象持有 sink；上游 writer 只保存指针，所以 writer 必须先于本
        ///          对象销毁。上游正常收尾时调用 end()，由它关闭 sink；abandon() 只在未 end()
        ///          时兜底。
        class SinkWritable final : public mcap::IWritable {
           public:
            explicit SinkWritable(std::unique_ptr<OutputSink> sink) : sink_(std::move(sink)) {
            }
            ~SinkWritable() override {
                abandon();
            }

            SinkWritable(const SinkWritable&)            = delete;
            SinkWritable& operator=(const SinkWritable&) = delete;

            void flush() override {
                sink_->flush();
            }
            void end() override {
                sink_->close();
                closed_ = true;
            }
            std::uint64_t size() const override {
                return sink_->size();
            }

            void abandon() noexcept {
                if (!closed_ && sink_) {
                    sink_->abandon();
                }
            }

           protected:
            void handleWrite(const std::byte* data, std::uint64_t size) override {
                /// @note 上游用 uint64_t 传长度；按 size_t 上限分片，避免 32 位平台上的截断。
                while (size > 0) {
                    const auto chunk = static_cast<std::size_t>(
                        std::min<std::uint64_t>(size, std::numeric_limits<std::size_t>::max())
                    );
                    sink_->write(data, chunk);
                    data += chunk;
                    size -= chunk;
                }
            }

           private:
            std::unique_ptr<OutputSink> sink_;
            bool                        closed_ = false;
        };

        /// @brief 判断两次注册的 Schema 描述是否相同。
        /// @details 完全相同才允许复用通道；两者都无 Schema 也算相同（对应 schema_id = 0）。
        /// @param first 已注册的 Schema。
        /// @param second 新提交的 Schema。
        /// @return 相同时为 true。
        bool same_schema(
            const std::optional<SchemaSpec>& first,
            const std::optional<SchemaSpec>& second
        ) {
            if (!first || !second) {
                return first.has_value() == second.has_value();
            }
            return first->name == second->name && first->encoding == second->encoding &&
                   first->data == second->data;
        }

        /// @brief 校验 ChannelSpec::metadata 能否写入 MCAP Channel 记录。
        /// @details MCAP 字符串必须是合法 UTF-8；空 key 虽能编码但按约定不接受，这些情况在
        ///          注册入口就拒绝。
        /// @param metadata 待校验的键值对。
        /// @return 合法时为 true。
        bool valid_channel_metadata(const std::map<std::string, std::string>& metadata) {
            for (const auto& [key, value] : metadata) {
                if (key.empty() || !detail::valid_utf8(key) || !detail::valid_utf8(value)) {
                    return false;
                }
            }
            return true;
        }

        /// @brief 校验一个 MCAP 字符串字段。
        /// @details MCAP 字符串字段带 uint32 长度前缀且必须是 UTF-8，因此非空、长度可表示、
        ///          且通过 UTF-8 校验才能写入。topic、message_encoding 和 Schema 的
        ///          name/encoding 共用这条规则。
        /// @param value 待校验文本。
        /// @return 合法时为 true。
        bool valid_mcap_text(std::string_view value) {
            return !value.empty() && value.size() <= std::numeric_limits<std::uint32_t>::max() &&
                   detail::valid_utf8(value);
        }

    }  // namespace

    /// @brief McapFile 的实现体。
    /// @details 成员顺序是语义的一部分：writer 在 output 之后声明，因此先于 output 析构。
    ///          McapWriter 析构会调用 close() 写 footer，那时 output 必须仍然有效。
    struct McapFile::Impl {
        std::filesystem::path         path;    ///< 数据文件路径，用于构造 Status。
        std::unique_ptr<SinkWritable> output;  ///< 输出流适配；writer 只保存它的裸指针。
        mcap::McapWriter              writer;  ///< 上游 MCAP 写入器。
        /// @brief 按本地注册顺序保存完整 ChannelSpec，索引 i 对应 ChannelId i+1。
        std::vector<ChannelSpec> channels;
        /// @brief 独占创建是否已经发生过（McapFile 单次使用）。
        bool used = false;
        /// @brief writer 是否仍可写入。
        bool open = false;

        /// @brief 构造一条带路径的失败状态。
        /// @param operation 操作名。
        /// @param detail 失败原因。
        /// @return Status 值。
        Status error(const char* operation, std::string detail) const {
            return {operation, path, std::move(detail)};
        }

        /// @brief 放弃写入器：不写 MCAP 收尾记录，只终止 writer 并关闭 sink。
        /// @details 磁盘上留下不完整文件，由会话层按 failed 会话保留并发布。
        void abandon() noexcept {
            writer.terminate();
            if (output) {
                output->abandon();
            }
            open = false;
        }

        /// @brief 先中止 writer 再构造 Status。
        /// @details 凡是调用 fail() 的失败路径，之后 is_open() 都为 false。
        /// @param operation 操作名。
        /// @param detail 失败原因。
        /// @return Status 值。
        Status fail(const char* operation, std::string detail) {
            abandon();
            return error(operation, std::move(detail));
        }
    };

    /// @brief 构造空的 McapFile 实现体。
    McapFile::McapFile() : impl_(std::make_unique<Impl>()) {
    }
    /// @brief 析构未 finish() 的写入器时主动中止。
    /// @details 上游 McapWriter 析构本身会调用 close() 补写 footer，那会把半截文件伪装成
    ///          完整 MCAP。
    McapFile::~McapFile() {
        if (impl_->open) {
            impl_->abandon();
        }
    }

    /// @brief 独占创建 path 并打开 MCAP 写入器。
    /// @details 单次使用：第一次成功独占创建后，即使后续失败也不再允许重新 open，避免同一个
    ///          对象先后管理两个文件而让调用方混淆。
    Status McapFile::open(const std::filesystem::path& path, const FileOptions& options) {
        if (impl_->used) {
            return {"open", path, "writer already used"};
        }
        impl_->path = path;
        /// @note 路径和 chunk 大小先做纯本地校验，失败时还没有创建任何文件。
        if (path.empty() || options.chunk_size_bytes == 0) {
            return impl_->error("open", "output path and positive chunk size are required");
        }
        /// @note C 文件 API 遇内嵌 NUL 会静默截断路径，提前拒绝而不是写到意外位置。
        if (path.native().find(std::filesystem::path::value_type{}) !=
            std::filesystem::path::string_type::npos) {
            return impl_->error("open", "output path contains an embedded NUL");
        }
        try {
            /// @note 未注入 FileSystem 时使用进程内的原生实现；测试通过 FileOptions::file_system
            /// 替换。
            const auto file_system =
                options.file_system ? options.file_system : native_file_system();
            /// @note 独占创建由 sink 完成，这里是“旧会话不被覆盖”的唯一关口。
            impl_->output = std::make_unique<SinkWritable>(file_system->create_exclusive(path));
            impl_->used   = true;
            /// @note 通用会话的 profile 固定为空串；首版只用分块和索引，不启用压缩。
            mcap::McapWriterOptions writer_options("");
            writer_options.chunkSize   = options.chunk_size_bytes;
            writer_options.compression = mcap::Compression::None;
            impl_->writer.open(*impl_->output, writer_options);
            impl_->open = true;
            return {};
        } catch (const std::exception& error) {
            /// @note 已创建的空文件不在这里删除：是否清理由调用方决定。Recorder 启动失败时会
            ///       调用 SessionArtifacts::cleanup_after_failed_start()。
            return impl_->fail("open", error.what());
        }
    }

    /// @brief 注册通道并返回从 1 开始的 id。
    /// @details 相同 topic 和完全相同的描述会复用已有 id；描述冲突只拒绝本次注册，写入器保持
    ///          打开。底层异常会放弃文件，之后 is_open() 为 false。
    Status McapFile::register_channel(const ChannelSpec& spec, ChannelId& id) {
        if (!impl_->open) {
            return impl_->error("register_channel", "writer is not open");
        }
        constexpr auto max_field_size = std::numeric_limits<std::uint32_t>::max();
        /// @note topic、encoding 和 Schema 文本字段都按 MCAP 的 uint32 长度前缀与 UTF-8 规则
        ///       校验；Schema 的原始字节只受长度上限约束。
        if (!valid_mcap_text(spec.topic) || !valid_mcap_text(spec.message_encoding) ||
            (spec.schema &&
             (!valid_mcap_text(spec.schema->name) || !valid_mcap_text(spec.schema->encoding) ||
              spec.schema->data.size() > max_field_size)) ||
            !valid_channel_metadata(spec.metadata)) {
            return impl_->error("register_channel", "invalid topic, encoding, schema or metadata");
        }
        const auto existing =
            std::find_if(impl_->channels.begin(), impl_->channels.end(), [&](const auto& entry) {
                return entry.topic == spec.topic;
            });
        if (existing != impl_->channels.end()) {
            /// @note 同一 topic 重复注册：描述完全一致就复用已有通道，返回同一个 ID；任一字段
            ///       不同都拒绝，避免同一 topic 在同一文件里混用两种含义。
            if (existing->message_encoding != spec.message_encoding ||
                existing->publish_time_policy != spec.publish_time_policy ||
                !same_schema(existing->schema, spec.schema) ||
                existing->metadata != spec.metadata) {
                return impl_->error(
                    "register_channel",
                    "topic already has a different description"
                );
            }
            /// @note 复用路径用本地索引 + 1 重建 ID，必须与首次注册时上游分配的 channel.id
            ///       一致；上游 addChannel 从 1 开始按调用顺序递增，这是适配层依赖的约定。
            id = static_cast<ChannelId>(existing - impl_->channels.begin() + 1);
            return {};
        }
        /// @note 本地 ID 从 1 开始，最多 65535 个通道；再加一个会让 uint16 回绕。
        if (impl_->channels.size() == std::numeric_limits<ChannelId>::max()) {
            return impl_->error("register_channel", "file has reached the channel ID limit");
        }
        try {
            /// @note 先登记 Schema 再登记 Channel；上游把数据段里的 Schema/Channel 记录推迟到
            ///       首条消息写入时，summary 在 finish 时重复全部已登记项。
            mcap::SchemaId schema_id = 0;
            if (spec.schema) {
                mcap::Schema schema(spec.schema->name, spec.schema->encoding, spec.schema->data);
                impl_->writer.addSchema(schema);
                schema_id = schema.id;
            }
            mcap::Channel channel(
                spec.topic,
                spec.message_encoding,
                schema_id,
                mcap::KeyValueMap(spec.metadata.begin(), spec.metadata.end())
            );
            impl_->writer.addChannel(channel);
            impl_->channels.push_back(spec);
            id = channel.id;
            return {};
        } catch (const std::exception& error) {
            /// @note 注册失败按致命处理：上游可能已经改动了内部状态，继续写会产出不一致的文件。
            return impl_->fail("register_channel", error.what());
        }
    }

    /// @brief 写入一条消息。
    /// @details 消息先进入 chunk 缓冲，只有 chunk 满或 finish() 时才真正写出。前置校验失败
    ///          只拒绝本次调用且不写消息；底层写入失败或异常才作废整个 writer。
    Status McapFile::write(ChannelId channel, MessageView message) {
        /// @note 只接受 register_channel 发放过的通道；channel == 0 是无效值。
        if (!impl_->open || channel == 0 || channel > impl_->channels.size()) {
            return impl_->error("write", "writer is closed or channel is unregistered");
        }
        /// @note 非空消息必须有数据指针，否则上游会按 size 读取空指针。
        if (!message.data && message.size != 0) {
            return impl_->error("write", "payload pointer is required for nonempty messages");
        }
        /// @note 按注册时声明的策略校验发布时间：SourceRequired 必须带，LogTimeOnly 必须不带，
        ///       PerMessage 两者都允许。放在这里是为了让清单里的通道策略和实际写入保持一致。
        const auto policy = impl_->channels[channel - 1].publish_time_policy;
        if ((policy == PublishTimePolicy::SourceRequired && !message.publish_time_ns) ||
            (policy == PublishTimePolicy::LogTimeOnly && message.publish_time_ns)) {
            return impl_->error("write", "publish time does not match the channel policy");
        }
        /// @note 空载荷仍传有效指针，避免上游在 size == 0 时对空指针做指针运算或 memcpy。
        static constexpr std::byte empty_payload{};
        try {
            /// @details MCAP 规范：没有 publish_time 时用 log_time 回填；PerMessage 策略允许这种
            ///          混合。消息先进入 chunk 缓冲，只有 chunk 满或 finish() 时才真正写出。
            const auto result = impl_->writer.write({
                channel,
                message.sequence,
                message.log_time_ns,
                message.publish_time_ns.value_or(message.log_time_ns),
                message.size,
                message.size == 0 ? &empty_payload : message.data,
            });
            /// @note 非 ok 表示上游拒绝写入；整个 writer 作废，不再接受后续消息。底层 I/O 失败
            ///       会抛异常，走下面的 catch。
            return result.ok() ? Status{} : impl_->fail("write", result.message);
        } catch (const std::exception& error) {
            return impl_->fail("write", error.what());
        }
    }

    /// @brief 完成并关闭文件，写出索引和 Summary。
    /// @details 上游 close() 依次写完最后一个 chunk、DataEnd、summary 和 footer，最后调用
    ///          sink 的 end() 关闭文件。只有无异常返回，磁盘上的产物才是完整 MCAP；失败时
    ///          fail() 中止 writer，文件保留为不完整产物。
    Status McapFile::finish() {
        if (!impl_->open) {
            return impl_->error("finish", "writer is not open");
        }
        try {
            impl_->writer.close();
            impl_->open = false;
            return {};
        } catch (const std::exception& error) {
            return impl_->fail("finish", error.what());
        }
    }

    /// @brief 返回 writer 是否仍打开。
    /// @return open() 成功前、致命失败后或 finish() 之后为 false。
    bool McapFile::is_open() const noexcept {
        return impl_->open;
    }

}  // namespace robot_mcap
