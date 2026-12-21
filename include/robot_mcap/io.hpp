#pragma once

/// @file
/// @brief 操作系统文件边界。
/// @details MCAP 写入器和会话产物只通过这里的接缝访问文件，测试用替身注入读写、同步和
///          重命名失败。实现位于 src/io/。约定：除 remove() 和 abandon() 外，失败一律抛
///          异常，调用方捕获后转成 Status 或诊断；接口本身不加锁，同一次录制的调用由录制器
///          串行化。

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>

namespace robot_mcap {

    /// @brief MCAP 写入器和会话产物使用的字节输出。
    /// @details write() 要么写完，要么抛 std::system_error（或其他 std::exception）；size()
    ///          返回已成功写入的字节数。close() 完成并释放文件，abandon() 不报错地释放。
    ///          两者之后都不应再写入。实例不提供同步，调用方必须串行访问。
    class OutputSink {
       public:
        OutputSink(const OutputSink&)            = delete;
        OutputSink& operator=(const OutputSink&) = delete;
        virtual ~OutputSink()                    = default;

        /// @brief 写入一段字节。
        /// @param data 数据指针。
        /// @param size 字节数。
        virtual void write(const std::byte* data, std::size_t size) = 0;
        /// @brief 把用户态缓冲交给操作系统。
        virtual void flush() = 0;
        /// @brief 完成并释放文件。
        virtual void close() = 0;
        /// @brief 不报错地释放文件。
        virtual void abandon() noexcept = 0;
        /// @brief 已成功写入的字节数。
        /// @return 字节数。
        virtual std::uint64_t size() const = 0;

       protected:
        OutputSink() = default;
    };

    /// @brief 录制器使用的文件操作。
    /// @details 测试替换这个接缝来注入失败。除 remove() 外，方法失败时抛
    ///          std::system_error（或其他 std::exception）。录制器先从启动线程、随后从写
    ///          线程调用它们，同一录制器内的调用已串行化，因此实现不必处理来自同一录制器
    ///          的并发；跨实例共享时的同步由持有方负责。
    class FileSystem {
       public:
        FileSystem(const FileSystem&)            = delete;
        FileSystem& operator=(const FileSystem&) = delete;
        virtual ~FileSystem()                    = default;

        /// @brief 新建文件；路径已存在时失败。
        /// @details 返回的 sink 拥有这次独占创建，确保只有一层真正执行创建，旧文件不会被覆盖。
        /// @param path 目标路径。
        /// @return 新文件的输出流。
        virtual std::unique_ptr<OutputSink> create_exclusive(const std::filesystem::path& path) = 0;
        /// @brief 把文件内容刷到稳定存储；失败表示持久化无法确认。
        /// @param path 文件路径。
        virtual void sync_file(const std::filesystem::path& path) = 0;
        /// @brief 同步目录项。
        /// @details POSIX 对目录调用 fsync。Windows 打开目录句柄后调用 FlushFileBuffers，
        ///          但当前句柄只请求 FILE_READ_ATTRIBUTES，实测返回 ERROR_ACCESS_DENIED(5)，
        ///          因此 Sync 模式在 Windows 上会失败；其他不支持该操作的文件系统也按失败
        ///          上报，不能当作已确认。
        /// @param path 目录路径。
        virtual void sync_directory(const std::filesystem::path& path) = 0;
        /// @brief 在同一文件系统内重命名；失败抛异常。
        /// @details 发布顺序依赖它替换临时文件。
        /// @param from 源路径。
        /// @param to 目标路径。
        virtual void rename(const std::filesystem::path& from, const std::filesystem::path& to) = 0;
        /// @brief 尽力删除，不报告失败；用于失败清理。
        /// @param path 要删除的路径。
        virtual void remove(const std::filesystem::path& path) noexcept = 0;
        /// @brief 返回文件大小。
        /// @param path 文件路径。
        /// @return 字节数。
        virtual std::uint64_t file_size(const std::filesystem::path& path) = 0;
        /// @brief 流式读取整个文件，返回 64 个小写十六进制字符。
        /// @param path 文件路径。
        /// @return 文件内容的 SHA-256。
        virtual std::string file_sha256(const std::filesystem::path& path) = 0;
        /// @brief 递归创建目录；目录已存在不算失败，其他错误抛异常。
        /// @param path 目录路径。
        virtual void create_directories(const std::filesystem::path& path) = 0;
        /// @brief 只创建一层目录，父目录必须已存在。
        /// @details 新建成功返回 true；目录已存在返回 false；同名文件等其他错误抛异常。
        /// @param path 目录路径。
        /// @return 新建成功时返回 true，目录已存在时返回 false。
        virtual bool create_directory_exclusive(const std::filesystem::path& path) = 0;

       protected:
        FileSystem() = default;
    };

    /// @brief 进程级共享的原生实现。
    /// @details 返回同一个无状态对象；不同录制器可同时持有和调用。
    /// @return 非空的 FileSystem。
    std::shared_ptr<FileSystem> native_file_system();

    /// @brief 独占创建文件、一次写入全部字节并关闭。
    /// @details 创建后的任何一步失败都会先放弃 sink、尽力删除文件，再把异常抛给调用方。
    /// @param file_system 文件操作接缝。
    /// @param path 目标路径。
    /// @param bytes 要写入的字节。
    /// @throws std::exception 创建、写入或关闭失败时抛出；写入或关闭失败会尽力删除半成品。
    void
    write_file(FileSystem& file_system, const std::filesystem::path& path, std::string_view bytes);

    /// @brief 对内存字节计算 SHA-256。
    /// @param data 待摘要的数据。
    /// @return 64 个小写十六进制字符。
    std::string sha256_hex(std::string_view data);

}  // namespace robot_mcap
