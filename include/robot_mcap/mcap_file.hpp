#pragma once

/// @file
/// @brief MCAP 容器适配：把公共 ChannelSpec/MessageView 映射到上游 mcap::McapWriter。
/// @details 只负责一个数据文件的写入，不知道会话目录、清单或时间旁路，这些由 recorder
///          和 session 模块负责。实现位于 src/mcap/。写出的文件带 Chunk、消息索引和
///          Summary，不压缩；失败通过 Status 返回，不抛异常。

#include <memory>

#include "robot_mcap/types.hpp"

namespace robot_mcap {

    /// @brief 单次使用的写入器。
    /// @details 调用方必须串行化所有调用；录制器在内部串行化，因此生产者线程可以注册通道，
    ///          同时写线程写入消息。完成一个完整 MCAP 需调用 finish()；会话级发布和时间旁路
    ///          不在此类职责内。
    class McapFile {
       public:
        /// @brief 构造空的 McapFile。
        McapFile();
        /// @brief 析构；文件仍打开时直接放弃，不会隐式 finish()。
        ~McapFile();

        /// @brief McapFile 不可拷贝。
        McapFile(const McapFile&) = delete;
        /// @brief McapFile 不可拷贝赋值。
        McapFile& operator=(const McapFile&) = delete;

        /// @brief 独占创建 path 并打开 MCAP。
        /// @details path 为空、含内嵌 NUL 或 chunk_size_bytes 为 0 时返回错误；路径已存在时
        ///          也失败，不覆盖旧文件。同一对象只绑定一个文件，首次独占创建成功后即使
        ///          后续失败也不可再次 open()。
        /// @param path 数据文件路径。
        /// @param options 打开选项。
        /// @return 成功时为空 Status。
        Status open(const std::filesystem::path& path, const FileOptions& options = {});
        /// @brief 注册通道并返回从 1 开始的 id。
        /// @details 相同 topic 和完全相同的描述会复用已有 id；描述冲突只拒绝本次注册，写入器
        ///          保持打开。底层异常会放弃文件，之后 is_open() 为 false，register_channel、
        ///          write 和 finish 都返回错误。
        /// @param spec 通道描述。
        /// @param id 成功时写入从 1 开始的通道 ID。
        /// @return 成功时为空 Status。
        Status register_channel(const ChannelSpec& spec, ChannelId& id);
        /// @brief 写入一条消息。
        /// @details channel 必须是已注册的 id；data 只在本次调用期间借用，不保留。
        ///          publish_time_ns 必须符合通道策略，否则返回错误且不写消息。
        /// @param channel 已注册的通道 ID。
        /// @param message 只读消息视图。
        /// @return 成功时为空 Status。
        Status write(ChannelId channel, MessageView message);
        /// @brief 完成并关闭文件，写出索引和 Summary。
        /// @details 成功后 is_open() 为 false；失败会放弃文件，不能再次 finish()。
        /// @return 成功时为空 Status。
        Status finish();

        /// @brief 返回写入器是否仍打开。
        /// @return open() 成功前、致命失败后或 finish() 之后为 false。
        bool is_open() const noexcept;

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;  ///< 实现体。
    };

}  // namespace robot_mcap
