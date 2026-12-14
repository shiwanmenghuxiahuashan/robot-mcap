#pragma once

// 操作系统文件边界。MCAP 写入器和会话产物只通过这里的接缝访问文件，
// 测试用替身注入读写、同步和重命名失败。实现位于 src/io/。
// 约定：除 remove() 外，失败一律抛异常，调用方捕获后转成 Status 或诊断；
// 接口本身不加锁，同一次录制的调用由录制器串行化。

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>

namespace robot_mcap {

    // MCAP 写入器和会话产物使用的字节输出。
    // write() 要么写完，要么抛 std::system_error（或其他 std::exception）；
    // size() 返回已成功写入的字节数。close() 完成并释放文件，abandon() 不报错地
    // 释放。两者之后都不应再写入。实例不提供同步，调用方必须串行访问。
    class OutputSink {
       public:
        OutputSink(const OutputSink&)            = delete;
        OutputSink& operator=(const OutputSink&) = delete;
        virtual ~OutputSink()                    = default;

        virtual void          write(const std::byte* data, std::size_t size) = 0;
        virtual void          flush()                                        = 0;
        virtual void          close()                                        = 0;
        virtual void          abandon() noexcept                             = 0;
        virtual std::uint64_t size() const                                   = 0;

       protected:
        OutputSink() = default;
    };

    // 录制器使用的文件操作。测试替换这个接缝来注入失败。
    // 除 remove() 外，方法失败时抛 std::system_error（或其他 std::exception）。
    // 录制器先从启动线程、随后从写线程调用它们，同一录制器内的调用已串行化，
    // 因此实现不必处理来自同一录制器的并发；跨实例共享时的同步由持有方负责。
    class FileSystem {
       public:
        FileSystem(const FileSystem&)            = delete;
        FileSystem& operator=(const FileSystem&) = delete;
        virtual ~FileSystem()                    = default;

        // 新建文件；路径已存在时失败。返回的 sink 拥有这次独占创建，
        // 确保只有一层真正执行创建，旧文件不会被覆盖。
        virtual std::unique_ptr<OutputSink> create_exclusive(const std::filesystem::path& path) = 0;
        // 把文件内容刷到稳定存储；失败表示持久化无法确认。
        virtual void sync_file(const std::filesystem::path& path) = 0;
        // POSIX 对目录调用 fsync。Windows 尝试在 FILE_FLAG_BACKUP_SEMANTICS 句柄上
        // 调用 FlushFileBuffers；不支持的文件系统按失败上报，不能当作已确认。
        virtual void sync_directory(const std::filesystem::path& path) = 0;
        // 在同一文件系统内重命名；失败抛异常。发布顺序依赖它替换临时文件。
        virtual void rename(const std::filesystem::path& from, const std::filesystem::path& to) = 0;
        // 尽力删除，不报告失败；用于失败清理。
        virtual void          remove(const std::filesystem::path& path) noexcept = 0;
        virtual std::uint64_t file_size(const std::filesystem::path& path)       = 0;
        // 流式读取整个文件，返回 64 个小写十六进制字符。
        virtual std::string file_sha256(const std::filesystem::path& path) = 0;
        // 递归创建目录；已存在不算失败。
        virtual void create_directories(const std::filesystem::path& path) = 0;
        // 只创建一层目录，父目录必须已存在。目录已存在时返回 false。
        virtual bool create_directory_exclusive(const std::filesystem::path& path) = 0;

       protected:
        FileSystem() = default;
    };

    // 进程级共享的原生实现，返回同一个无状态对象；不同录制器可同时持有和调用。
    std::shared_ptr<FileSystem> native_file_system();

    // 独占创建文件、一次写入全部字节并关闭。创建后的任何一步失败都会先放弃 sink、
    // 删除文件，再把异常抛给调用方。
    void
    write_file(FileSystem& file_system, const std::filesystem::path& path, std::string_view bytes);

    // 对内存字节计算 SHA-256，返回 64 个小写十六进制字符。
    std::string sha256_hex(std::string_view data);

}  // namespace robot_mcap
