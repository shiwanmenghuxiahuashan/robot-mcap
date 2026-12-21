#include "recorder/message_rules.hpp"

#include <limits>

#include "common/text.hpp"

namespace robot_mcap::detail {
    /// @file
    /// @brief message_rules.hpp 的纯实现。
    /// @details 没有静态状态、不分配、不抛异常，供控制路径和写线程直接调用。每条规则的
    ///          契约来源见头文件。
    namespace {

        /// @brief 只接受 ASCII 字母数字。
        /// @details 会话 ID 会成为目录名，不能用受 locale 影响的 std::isalnum，否则同一
        ///          输入在不同运行环境下可能判定不同。
        bool ascii_alphanumeric(char value) {
            return (value >= '0' && value <= '9') || (value >= 'A' && value <= 'Z') ||
                   (value >= 'a' && value <= 'z');
        }

    }  // namespace

    /// @brief 校验会话 ID。
    /// @details 先判空再读 front()；64 字节上限和“首字符必须是字母或数字”来自
    ///          session-v1 §1。循环额外允许后续字符出现 '_' 和 '-'。
    bool valid_session_id(std::string_view value) {
        if (value.empty() || value.size() > 64 || !ascii_alphanumeric(value.front())) {
            return false;
        }
        for (const char character : value) {
            if (!ascii_alphanumeric(character) && character != '_' && character != '-') {
                return false;
            }
        }
        return true;
    }

    /// @brief 校验通道描述的形状。
    /// @details 这些字段最终写入 MCAP 的 uint32 长度字段，超长时文件格式无法表达，所以
    ///          在注册入口就拒绝。schema 可选；有 schema 时 data 允许为空。
    bool valid_channel_spec(const ChannelSpec& spec) {
        constexpr auto max_field_size = std::numeric_limits<std::uint32_t>::max();
        if (spec.topic.empty() || spec.topic.size() > max_field_size ||
            spec.message_encoding.empty() || spec.message_encoding.size() > max_field_size ||
            !valid_utf8(spec.topic) || !valid_utf8(spec.message_encoding)) {
            return false;
        }
        if (spec.schema) {
            if (spec.schema->name.empty() || spec.schema->name.size() > max_field_size ||
                spec.schema->encoding.empty() || spec.schema->encoding.size() > max_field_size ||
                spec.schema->data.size() > max_field_size || !valid_utf8(spec.schema->name) ||
                !valid_utf8(spec.schema->encoding)) {
                return false;
            }
        }
        /// @note metadata 的 key 和 value 都进入 MCAP 的 uint32 长度字段；空 key 无法表达。
        for (const auto& [key, value] : spec.metadata) {
            if (key.empty() || key.size() > max_field_size || value.size() > max_field_size ||
                !valid_utf8(key) || !valid_utf8(value)) {
                return false;
            }
        }
        return true;
    }

    /// @brief 校验源时钟描述。
    /// @details unit 白名单对应契约里可无损保存的四种单位；其他写法（例如 "s"）会让
    ///          读取端无法还原原始值。epoch 是自由文本描述，不解析、不做格式校验。
    bool valid_source_clock(const SourceClock& clock) {
        return !clock.clock_id.empty() && !clock.meaning.empty() && !clock.epoch.empty() &&
               valid_utf8(clock.clock_id) && valid_utf8(clock.meaning) && valid_utf8(clock.epoch) &&
               (clock.unit == "ns" || clock.unit == "us" || clock.unit == "ms" ||
                clock.unit == "tick");
    }

    /// @brief 判断一条消息是否需要写时间旁路行。
    /// @details SourceRequired 的每条消息都有真实发布时间，LogTimeOnly 的每条都是回填，
    ///          两者都不需要逐条标记；只有 PerMessage 混合两种来源，回填消息必须留证据。
    ///          携带源时钟与策略无关：原始值不在载荷里，只能写进旁路文件。
    bool
    requires_timing_row(PublishTimePolicy policy, bool has_publish_time, bool has_source_clock) {
        return has_source_clock || (policy == PublishTimePolicy::PerMessage && !has_publish_time);
    }

}  // namespace robot_mcap::detail
