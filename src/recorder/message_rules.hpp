#pragma once

#include <string_view>

#include "robot_mcap/types.hpp"

namespace robot_mcap::detail {

    // 录制控制路径和写入路径共用的纯校验规则。
    // 这里只检查越过公开 API 边界的值形状；生命周期、队列预算、计数器等有状态
    // 检查留在 Recorder 内部。因此这些谓词无需构造 Recorder 即可单测，也没有
    // 共享状态，可在任意线程调用。
    //
    // 调用方：Impl::start()（会话 ID）、register_channel() 与 submit 路径（通道、
    // 时钟），以及写线程的 process()（是否需要旁路行）。

    // 会话 ID 同时是磁盘目录名，契约见 session-v1 §1：1-64 个 ASCII 字母、数字、
    // '_' 或 '-'，首字符必须是字母或数字。不合法时 start() 在建目录前失败。
    bool valid_session_id(std::string_view value);

    // 通道描述的形状校验：topic、message_encoding 以及可选的 schema 字段必须
    // 非空、是合法 UTF-8，且长度放得进 MCAP 的 uint32 长度字段。
    // 不去重、不比较已有通道，这两件事由 McapFile 在 writer 锁内完成。
    bool valid_channel_spec(const ChannelSpec& spec);

    // 旁路文件里源时钟描述的契约：clock_id、meaning、epoch 必须非空且是 UTF-8，
    // unit 限定为首版能无损表达的 ns/us/ms/tick（session-v1 §3）。
    // value 的数值范围不在这里检查，原样保留。
    bool valid_source_clock(const SourceClock& clock);

    // 逐消息旁路行规则：携带原始源时钟的消息必须写行（载荷里没有该原始值）；
    // PerMessage 通道本条回填 log_time 时也必须写行，用 publish_time_fallback
    // 标记回退。行内的物理 message_ordinal 由写线程分配，见 process()。
    bool
    requires_timing_row(PublishTimePolicy policy, bool has_publish_time, bool has_source_clock);

}  // namespace robot_mcap::detail
