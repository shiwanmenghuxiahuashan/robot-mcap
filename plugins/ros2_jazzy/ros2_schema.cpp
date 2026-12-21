#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cctype>
#include <fstream>
#include <iterator>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "ros2_adapter.hpp"

/// @file
/// @brief 消息定义加载：按 ROS 类型名从 ament 安装目录取 .msg/.idl，递归拼接依赖，生成
///        写入 MCAP Schema 的 ros2msg 文本。
/// @details 由 Ros2SourcePlugin::apply() 在录制开始前对每个配置 topic 调用；返回的失败只让
///          该 topic 不可订阅，不阻止插件加载，文件系统 API 异常仍会上抛。输出是外部契约：
///          rosbag2、Foxglove 等按 ros2msg 解析 schema.data。

namespace robot_mcap::ros2 {
    namespace {

        /// @brief ros2msg 依赖段之间的分隔线：80 个 '=' 加换行。
        /// @details 与 ros2 interface show 和 rosbag2 的消息定义输出一致。注意 collect() 在
        ///          分隔线后直接拼接定义文本，缺少 ros2msg 要求的 `MSG: pkg/Type` 行，严格解析的
        ///          外部工具会关联失败。
        constexpr const char* kSeparator =
            "================================================================================\n";

        /// @brief 解析后的类型标识。
        /// @details collect() 按 <kind>/<name>.msg 查找，找不到时再查 <kind>/<name>.idl；
        ///          安装目录里 srv 常是 <Name>.srv 加 <Name>_Request.msg/_Response.msg，
        ///          action 常只有 <Name>.idl，parse_type 这里只做类型名形态校验。
        struct ParsedType {
            std::string package;  ///< 包名。
            std::string kind;     ///< msg、srv 或 action。
            std::string name;     ///< 类型名。
        };

        /// @brief 去掉首尾空白。
        /// @param value 输入字符串。
        /// @return 去掉空白后的字符串。
        std::string trim(std::string_view value) {
            std::size_t begin = 0;
            while (begin < value.size() &&
                   std::isspace(static_cast<unsigned char>(value[begin])) != 0) {
                ++begin;
            }
            std::size_t end = value.size();
            while (end > begin && std::isspace(static_cast<unsigned char>(value[end - 1])) != 0) {
                --end;
            }
            return std::string(value.substr(begin, end - begin));
        }

        /// @brief 按分隔符切分字符串。
        /// @param value 输入字符串。
        /// @param separator 分隔字符。
        /// @return 各段文本。
        std::vector<std::string> split(std::string_view value, char separator) {
            std::vector<std::string> parts;
            std::size_t              begin = 0;
            while (begin <= value.size()) {
                const auto end = value.find(separator, begin);
                if (end == std::string_view::npos) {
                    parts.emplace_back(value.substr(begin));
                    break;
                }
                parts.emplace_back(value.substr(begin, end - begin));
                begin = end + 1;
            }
            return parts;
        }

        /// @brief 解析 ROS 类型名。
        /// @details 接受 pkg/msg/Type（三段）和 pkg/Type（两段，按 msg 补全）；三段形式要求
        ///          kind 为 msg、srv 或 action。字段依赖的归一化也走这里。
        /// @param value 类型名。
        /// @param parsed 成功时写入解析结果。
        /// @param error 失败时写入错误说明。
        /// @return 合法时为 true。
        bool parse_type(const std::string& value, ParsedType& parsed, std::string& error) {
            const auto parts = split(value, '/');
            if (parts.size() == 3 && !parts[0].empty() && !parts[2].empty()) {
                parsed = {parts[0], parts[1], parts[2]};
                if (parsed.kind != "msg" && parsed.kind != "srv" && parsed.kind != "action") {
                    error = "unsupported ROS type kind: " + value;
                    return false;
                }
                return true;
            }
            if (parts.size() == 2 && !parts[0].empty() && !parts[1].empty()) {
                parsed = {parts[0], "msg", parts[1]};
                return true;
            }
            error = "invalid ROS type name: " + value;
            return false;
        }

        /// @brief 判断是否为 ROS 2 内置字段类型。
        /// @details byte/char 分别等价 uint8/int8。有界类型（string<=N、Type[<=N]）不在此列：
        ///          含 '=' 的行在 collect() 中整体跳过。
        /// @param type 字段类型名。
        /// @return 是内置类型时为 true。
        bool is_builtin(std::string_view type) {
            static const std::set<std::string> kBuiltins{
                "bool",
                "byte",
                "char",
                "float32",
                "float64",
                "int8",
                "uint8",
                "int16",
                "uint16",
                "int32",
                "uint32",
                "int64",
                "uint64",
                "string",
                "wstring",
                "time",
                "duration"
            };
            return kBuiltins.find(std::string(type)) != kBuiltins.end();
        }

        /// @brief 去掉字段类型末尾的 [N] 或 []，返回元素类型。
        /// @details 有界序列 Type[<=N] 在 collect() 的行过滤中已被跳过，到不了这里。
        /// @param type 字段类型名。
        /// @return 元素类型名。
        std::string strip_array(std::string type) {
            const auto bracket = type.find('[');
            if (bracket != std::string::npos) {
                type.erase(bracket);
            }
            return type;
        }

        /// @brief 二进制读入整个定义文件。
        /// @details 打开或读取失败填 error 并返回 false，不抛异常。
        /// @param path 文件路径。
        /// @param contents 成功时写入文件内容。
        /// @param error 失败时写入错误说明。
        /// @return 读取成功时为 true。
        bool
        read_file(const std::filesystem::path& path, std::string& contents, std::string& error) {
            std::ifstream file(path, std::ios::binary);
            if (!file) {
                error = "cannot read " + path.string();
                return false;
            }
            contents.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
            if (file.bad()) {
                error = "cannot read " + path.string();
                return false;
            }
            return true;
        }

        /// @brief 深度优先展开一个类型的依赖，把各段定义追加到 out。
        /// @details seen 以 package/kind/name 去重：同一类型只拼接一次，同时防止定义环导致
        ///          无限递归。只从已安装 share 目录读取，包或文件缺失即失败；.idl 回退不做依赖
        ///          展开。
        /// @param type 要展开的类型。
        /// @param seen 已拼接类型集合。
        /// @param out 输出文本。
        /// @param error 失败时写入错误说明。
        /// @return 成功时为 true。
        bool collect(
            const ParsedType&      type,
            std::set<std::string>& seen,
            std::string&           out,
            std::string&           error
        ) {
            const std::string key = type.package + "/" + type.kind + "/" + type.name;
            if (!seen.insert(key).second) {
                return true;
            }

            std::filesystem::path share;
            try {
                share = ament_index_cpp::get_package_share_directory(type.package);
            } catch (const std::exception& exception) {
                error = "package not installed: " + type.package + " (" + exception.what() + ")";
                return false;
            }

            auto        msg_path = share / type.kind / (type.name + ".msg");
            std::string text;
            bool        idl = false;
            if (!std::filesystem::exists(msg_path)) {
                auto idl_path = share / type.kind / (type.name + ".idl");
                if (!std::filesystem::exists(idl_path)) {
                    error = "message definition not installed: " + key;
                    return false;
                }
                msg_path = std::move(idl_path);
                idl      = true;
            }
            if (!read_file(msg_path, text, error)) {
                return false;
            }
            if (out.empty()) {
                out = text;
            } else {
                out += kSeparator;
                out += text;
            }
            if (!out.empty() && out.back() != '\n') {
                out.push_back('\n');
            }
            if (idl) {
                /// @note .idl 原样返回，不展开 #include 依赖：v1 只对 .msg 实现依赖展开。
                return true;
            }

            /// @note 每行取第一个 token 作为字段类型：去掉行内注释和数组后缀，内置类型无需
            ///       展开。字段依赖支持同包简写 Type 和 pkg/Type，三段形式交给 parse_type 校验。
            ///       注意行内含 '=' 就整行跳过：常量行因此被忽略，但 Type[<=N] 有界序列里的自定义
            ///       元素类型也会漏掉，依赖段会缺失。
            std::istringstream lines(text);
            std::string        line;
            while (std::getline(lines, line)) {
                const auto comment = line.find('#');
                if (comment != std::string::npos) {
                    line.erase(comment);
                }
                line = trim(line);
                if (line.empty() || line.find('=') != std::string::npos) {
                    continue;
                }
                std::istringstream fields(line);
                std::string        field_type;
                fields >> field_type;
                if (field_type.empty()) {
                    continue;
                }
                field_type = strip_array(field_type);
                if (is_builtin(field_type)) {
                    continue;
                }
                ParsedType  dependency;
                std::string dependency_value = field_type;
                if (dependency_value.find('/') == std::string::npos) {
                    dependency_value = type.package + "/msg/" + dependency_value;
                } else if (split(dependency_value, '/').size() == 2) {
                    dependency_value = dependency_value.substr(0, dependency_value.find('/')) +
                                       "/msg/" +
                                       dependency_value.substr(dependency_value.find('/') + 1);
                }
                if (!parse_type(dependency_value, dependency, error)) {
                    return false;
                }
                if (!collect(dependency, seen, out, error)) {
                    return false;
                }
            }
            return true;
        }

    }  // namespace

    /// @brief 加载消息定义。
    /// @details 成功时 schema.type 原样保留输入（期望已是 pkg/msg/Type），encoding 恒为
    ///          "ros2msg"（含 .idl 回退），data 为拼接结果；失败时 error 非空、data 为空。
    SchemaText load_message_schema(const std::string& type) {
        SchemaText schema;
        schema.type = type;
        ParsedType  parsed;
        std::string error;
        if (!parse_type(type, parsed, error)) {
            schema.error = std::move(error);
            return schema;
        }

        std::set<std::string> seen;
        std::string           data;
        if (!collect(parsed, seen, data, error)) {
            schema.error = std::move(error);
            return schema;
        }
        schema.encoding = "ros2msg";
        schema.data     = std::move(data);
        return schema;
    }

}  // namespace robot_mcap::ros2
