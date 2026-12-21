#include "robot_mcap/io.hpp"

/// @file
/// @brief 操作系统文件边界的唯一实现：OutputSink、FileSystem、write_file 和 sha256_hex。
/// @details recorder 与 session 通过 include/robot_mcap/io.hpp 使用文件能力；session 的清单
///          schema 摘要直接调用 common/sha256.hpp。本文件是核心代码里唯一直接调用 POSIX 或
///          Win32 文件 API 的地方。线程模型：调用方串行化调用（见 io.hpp），实现不加锁。

#include <cerrno>
#include <cstdio>
#include <limits>
#include <system_error>
#include <utility>
#include <vector>

#include "common/sha256.hpp"

#ifdef _WIN32
#define NOMINMAX
#include <fcntl.h>
#include <io.h>
#include <windows.h>
#else
#include <fcntl.h>
#include <unistd.h>
#endif

namespace robot_mcap {
    namespace {

        /// @brief 只读打开输入文件。
        /// @details Windows 用宽字符路径避免非 ASCII 路径失效；错误码来源不同：_wfopen_s
        ///          直接返回 errno_t，POSIX 用 errno。
        /// @param path 输入文件路径。
        /// @return 打开的文件，调用方负责关闭。
        std::FILE* open_read(const std::filesystem::path& path) {
#ifdef _WIN32
            std::FILE* file  = nullptr;
            const int  error = _wfopen_s(&file, path.c_str(), L"rb");
            if (!file) {
                throw std::system_error(error, std::generic_category(), "open input");
            }
            return file;
#else
            std::FILE* file = std::fopen(path.c_str(), "rb");
            if (!file) {
                throw std::system_error(errno, std::generic_category(), "open input");
            }
            return file;
#endif
        }

        /// @brief 基于 stdio 的 OutputSink。
        /// @details 写入先进 FILE* 缓冲，close() 时 fclose 并把缓冲交给操作系统；fsync 级别的
        ///          持久化由 NativeFileSystem::sync_file 另行完成。
        class NativeOutputSink final : public OutputSink {
           public:
            NativeOutputSink() = default;
            ~NativeOutputSink() override {
                abandon();
            }

            void open_exclusive(const std::filesystem::path& path) {
                /// @note "wbx" 是独占创建：目标已存在时失败，不会截断旧文件。这是会话产物
                ///       不被覆盖的底层保证，没有独立的 exists() 预检查，避免 TOCTOU。Windows
                ///       走 _wfopen_s 宽字符路径，错误为 errno_t；POSIX 用 fopen + errno。
#ifdef _WIN32
                const int error = _wfopen_s(&file_, path.c_str(), L"wbx");
#else
                file_           = std::fopen(path.c_str(), "wbx");
                const int error = file_ ? 0 : errno;
#endif
                if (!file_) {
                    throw std::system_error(error, std::generic_category(), "create output");
                }
            }

            void write(const std::byte* data, std::size_t size) override {
                if (size == 0) {
                    return;
                }
                /// @note fwrite 返回成功写入的元素个数；短写按错误处理，只有全部写入才累计 size_。
                if (std::fwrite(data, 1, size, file_) != size) {
                    throw std::system_error(errno, std::generic_category(), "write output");
                }
                size_ += size;
            }

            void flush() override {
                /// @note fflush 只把 stdio 缓冲交给操作系统，不等于落盘。
                if (std::fflush(file_) != 0) {
                    throw std::system_error(errno, std::generic_category(), "flush output");
                }
            }

            void close() override {
                /// @note 成功返回后 sink 不可再用。fclose 失败时 file_ 已置空，不会在析构时重试。
                std::FILE* file = std::exchange(file_, nullptr);
                if (file && std::fclose(file) != 0) {
                    throw std::system_error(errno, std::generic_category(), "close output");
                }
            }

            void abandon() noexcept override {
                /// @note 析构与失败清理用：忽略 fclose 错误，因为这里无法向外报告。
                if (file_) {
                    std::fclose(std::exchange(file_, nullptr));
                }
            }

            /// @brief 已交给 stdio 的字节数。
            /// @details 可能仍在用户态缓冲里，不代表磁盘上的大小。
            /// @return 已写入字节数。
            std::uint64_t size() const override {
                return size_;
            }

           private:
            std::FILE*    file_ = nullptr;
            std::uint64_t size_ = 0;
        };

        /// @brief 原生 FileSystem 实现。
        /// @details 除 remove() 外，所有失败都以 std::system_error（或其子类
        ///          std::filesystem_error）抛出；Windows 分支用 CRT errno 或
        ///          GetLastError，POSIX 分支统一用 errno。
        class NativeFileSystem final : public FileSystem {
           public:
            std::unique_ptr<OutputSink> create_exclusive(
                const std::filesystem::path& path
            ) override {
                auto sink = std::make_unique<NativeOutputSink>();
                sink->open_exclusive(path);
                return sink;
            }

            void sync_file(const std::filesystem::path& path) override {
                /// @note 按路径重新打开文件再同步，而不是复用 sink 的 FILE*；调用方必须先
                ///       flush/close 对应 sink，否则 stdio 里的字节不在本次同步范围内。两个分支
                ///       都在 close 之前保存错误码，因为 close 可能覆盖 errno。
#ifdef _WIN32
                /// @note _commit 是 CRT 层同步；错误码来自 errno，不是 GetLastError。
                const int descriptor = _wopen(path.c_str(), _O_RDWR | _O_BINARY);
                if (descriptor < 0) {
                    throw std::system_error(errno, std::generic_category(), "open for sync");
                }
                const int result = _commit(descriptor);
                const int error  = errno;
                _close(descriptor);
                if (result != 0) {
                    throw std::system_error(error, std::generic_category(), "sync file");
                }
#else
                /// @note O_CLOEXEC 防止描述符泄漏给子进程。
                const int descriptor = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
                if (descriptor < 0) {
                    throw std::system_error(errno, std::generic_category(), "open for sync");
                }
                const int result = ::fsync(descriptor);
                const int error  = errno;
                ::close(descriptor);
                if (result != 0) {
                    throw std::system_error(error, std::generic_category(), "sync file");
                }
#endif
            }

            void sync_directory(const std::filesystem::path& path) override {
#ifdef _WIN32
                /// @note Windows 没有 fsync 目录的直接等价物。用 FILE_FLAG_BACKUP_SEMANTICS
                ///       打开目录句柄后 FlushFileBuffers，是最接近的语义。注意：FlushFileBuffers
                ///       要求句柄有写权限，这里只请求 FILE_READ_ATTRIBUTES，本机实测返回
                ///       ERROR_ACCESS_DENIED(5)；改为 GENERIC_WRITE 后同一调用成功。所以当前
                ///       Windows 上 Sync 模式会恒定失败。部分文件系统也会拒绝该操作；这里按持久化
                ///       失败上报，而不是静默当作成功。
                const HANDLE handle = CreateFileW(
                    path.c_str(),
                    FILE_READ_ATTRIBUTES,
                    FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                    nullptr,
                    OPEN_EXISTING,
                    FILE_FLAG_BACKUP_SEMANTICS,
                    nullptr
                );
                if (handle == INVALID_HANDLE_VALUE) {
                    throw std::system_error(
                        static_cast<int>(GetLastError()),
                        std::system_category(),
                        "open directory for sync"
                    );
                }
                if (!FlushFileBuffers(handle)) {
                    const auto error = GetLastError();
                    CloseHandle(handle);
                    throw std::system_error(
                        static_cast<int>(error),
                        std::system_category(),
                        "sync directory"
                    );
                }
                CloseHandle(handle);
#else
                /// @note O_DIRECTORY 保证打开的是目录；O_RDONLY 的目录描述符同样可以 fsync。
                const int descriptor = ::open(path.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
                if (descriptor < 0) {
                    throw std::system_error(
                        errno,
                        std::generic_category(),
                        "open directory for sync"
                    );
                }
                const int result = ::fsync(descriptor);
                const int error  = errno;
                ::close(descriptor);
                if (result != 0) {
                    throw std::system_error(error, std::generic_category(), "sync directory");
                }
#endif
            }

            void
            rename(const std::filesystem::path& from, const std::filesystem::path& to) override {
                /// @note 发布步骤：同一目录内 rename，调用方只把成功返回视为发布完成。POSIX 上
                ///       是原子替换；Windows 由 std::filesystem 转调系统 API，失败抛
                ///       std::system_error。
                std::filesystem::rename(from, to);
            }

            void remove(const std::filesystem::path& path) noexcept override {
                /// @note 尽力删除：错误被忽略（可能已不存在，或被其他进程占用），这是 noexcept
                ///       接口的一部分。
                std::error_code ignored;
                std::filesystem::remove(path, ignored);
            }

            std::uint64_t file_size(const std::filesystem::path& path) override {
                /// @note 文件不存在或不可访问时抛 std::filesystem_error。
                return std::filesystem::file_size(path);
            }

            std::string file_sha256(const std::filesystem::path& path) override {
                /// @note 流式读取整个文件计算 SHA-256，内存占用固定为 64 KiB。读到的是调用
                ///       时刻磁盘上的内容：调用方应等对应 sink 关闭后再调用。
                std::FILE*             file = open_read(path);
                detail::Sha256         digest;
                std::vector<std::byte> buffer(64 * 1024);
                /// @note 读循环抛异常时也要释放 FILE*，所以用 try/catch 包住。
                try {
                    for (;;) {
                        const auto read = std::fread(buffer.data(), 1, buffer.size(), file);
                        if (read > 0) {
                            digest.update(buffer.data(), read);
                        }
                        if (read < buffer.size()) {
                            /// @note 短读表示已到 EOF 或出错；只有 ferror 才算失败。
                            if (std::ferror(file) != 0) {
                                throw std::system_error(
                                    errno,
                                    std::generic_category(),
                                    "read input"
                                );
                            }
                            break;
                        }
                    }
                } catch (...) {
                    std::fclose(file);
                    throw;
                }
                if (std::fclose(file) != 0) {
                    throw std::system_error(errno, std::generic_category(), "close input");
                }
                return digest.finalize();
            }

            void create_directories(const std::filesystem::path& path) override {
                /// @note 递归创建，目录已存在视为成功；其他错误（例如同名文件）抛
                ///       std::filesystem_error。
                std::filesystem::create_directories(path);
            }

            bool create_directory_exclusive(const std::filesystem::path& path) override {
                /// @note 只创建单层目录（父目录必须已存在），新建成功返回 true，目录已存在返回
                ///       false 而不是抛异常；同名文件、权限不足等其他错误仍然抛
                ///       std::filesystem_error，由调用方区分。
                return std::filesystem::create_directory(path);
            }
        };

    }  // namespace

    /// @brief 返回进程内共享的原生文件系统单例。
    /// @details 按需初始化。C++11 起函数内静态变量的初始化是线程安全的；测试通过
    ///          RecorderOptions::file_system（直接调用 McapFile::open 时为
    ///          FileOptions::file_system）注入替身，而不是替换这个实例。
    /// @return 非空的 FileSystem。
    std::shared_ptr<FileSystem> native_file_system() {
        static const auto instance = std::make_shared<NativeFileSystem>();
        return instance;
    }

    /// @brief 独占创建、写入并关闭一个文件。
    /// @throws std::exception 创建、写入或关闭失败时抛出；写入或关闭失败会尽力删除半成品。
    void
    write_file(FileSystem& file_system, const std::filesystem::path& path, std::string_view bytes) {
        /// @note 独占创建目标文件，写入全部字节并 close()。创建后任一步失败都会 abandon()、
        ///       尽力删除半成品，再把原异常抛给调用方；remove() 吞掉删除错误，所以失败后
        ///       磁盘上仍可能留下文件。
        auto sink = file_system.create_exclusive(path);
        try {
            if (!bytes.empty()) {
                sink->write(reinterpret_cast<const std::byte*>(bytes.data()), bytes.size());
            }
            sink->close();
        } catch (...) {
            sink->abandon();
            file_system.remove(path);
            throw;
        }
    }

    /// @brief 计算一段数据的 SHA-256。
    /// @param data 待摘要的数据。
    /// @return 64 个小写十六进制字符。
    std::string sha256_hex(std::string_view data) {
        /// @note 返回 64 个小写十六进制字符，与清单里的 sha256 字段格式一致。
        return detail::sha256_hex(data);
    }

}  // namespace robot_mcap
