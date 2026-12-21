#include <fcntl.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <mcap/crc32.hpp>
#include <mcap/reader.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosbag2_storage/storage_factory.hpp>
#include <rosbag2_storage/storage_interfaces/read_write_interface.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <stdexcept>
#include <vector>

#include "robot_mcap/mcap_file.hpp"

namespace fs = std::filesystem;
using Clock  = std::chrono::steady_clock;
void require(bool ok, const std::string& message) {
    if (!ok)
        throw std::runtime_error(message);
}
void check(const robot_mcap::Status& status) {
    require(status.ok(), status.operation + ": " + status.detail);
}
double cpu_seconds(const rusage& u) {
    return u.ru_utime.tv_sec + u.ru_stime.tv_sec + (u.ru_utime.tv_usec + u.ru_stime.tv_usec) / 1e6;
}
void sync_file(const fs::path& path) {
    const int fd = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
    require(fd >= 0, "open for fsync failed");
    const int result = ::fsync(fd);
    const int closed = ::close(fd);
    require(result == 0 && closed == 0, "fsync/close failed");
}

int main(int argc, char** argv) {
    try {
        require(
            argc == 6,
            "usage: storage_compare <ours|rosbag2> <new-dir> <payload-bytes> <total-MiB> "
            "<close|fsync>"
        );
        const std::string side = argv[1], durability = argv[5];
        require(side == "ours" || side == "rosbag2", "invalid side");
        require(durability == "close" || durability == "fsync", "invalid durability");
        const fs::path dir       = fs::absolute(argv[2]);
        const auto     payload   = std::stoull(argv[3]);
        const auto     total_mib = std::stoull(argv[4]);
        require(
            total_mib <= std::numeric_limits<std::uint64_t>::max() / 1048576,
            "total size overflow"
        );
        const auto total_bytes = total_mib * 1024ULL * 1024;
        require(
            payload >= 8 && payload <= 16 * 1024 * 1024 && total_bytes > 0 &&
                total_bytes % payload == 0,
            "invalid payload/total size"
        );
        require(fs::create_directory(dir), "output directory must be new");
        const auto messages = total_bytes / payload;
        /// @note A fixed 16 MiB pre-generated pool is shared by both paths. No payload
        ///       allocation or generation occurs inside the measured write loop.
        const std::size_t pool_count = std::max<std::size_t>(1, 16 * 1024 * 1024 / payload);
        std::vector<std::vector<std::byte>> pool(pool_count, std::vector<std::byte>(payload));
        std::uint32_t                       random = 42;
        for (auto& bytes : pool) {
            for (auto& byte : bytes) {
                random ^= random << 13;
                random ^= random >> 17;
                random ^= random << 5;
                byte = static_cast<std::byte>(random & 255);
            }
        }
        std::vector<std::shared_ptr<rosbag2_storage::SerializedBagMessage>> bag_messages;
        for (auto& bytes : pool) {
            auto msg             = std::make_shared<rosbag2_storage::SerializedBagMessage>();
            msg->topic_name      = "/bench/storage";
            msg->serialized_data = std::make_shared<rcutils_uint8_array_t>();
            msg->serialized_data->buffer          = reinterpret_cast<std::uint8_t*>(bytes.data());
            msg->serialized_data->buffer_length   = bytes.size();
            msg->serialized_data->buffer_capacity = bytes.size();
            bag_messages.push_back(std::move(msg));
        }
        const auto    config = dir / "storage.yaml";
        std::ofstream config_file(config);
        const bool    no_crc_ablation = std::getenv("ROBOT_MCAP_BENCH_NO_CRC") != nullptr;
        require(!no_crc_ablation || side == "rosbag2", "CRC ablation only supports rosbag2");
        config_file << "chunkSize: 1048576\ncompression: None\nnoChunkCRC: "
                    << (no_crc_ablation ? "true" : "false")
                    << "\nnoSummaryCRC: false\nnoMessageIndex: false\nnoChunkIndex: false\n"
                       "noSummary: false\nnoChunking: false\n";
        config_file.close();
        require(bool(config_file), "cannot write config");
        rosbag2_storage::StorageFactory                                          factory;
        std::shared_ptr<rosbag2_storage::storage_interfaces::ReadWriteInterface> storage;
        robot_mcap::McapFile                                                     writer;
        robot_mcap::ChannelId                                                    channel{};
        fs::path output = dir / "data.mcap";
        rusage   before{}, after{};
        ::getrusage(RUSAGE_SELF, &before);
        const auto start = Clock::now();
        if (side == "ours") {
            check(writer.open(output));
            check(writer.register_channel(
                {"/bench/storage",
                 "cdr",
                 robot_mcap::SchemaSpec{"std_msgs/msg/Byte", "ros2msg", "uint8 data\n"},
                 robot_mcap::PublishTimePolicy::SourceRequired},
                channel
            ));
        } else {
            rosbag2_storage::StorageOptions options;
            options.uri                = (dir / "data").string();
            options.storage_id         = "mcap";
            options.storage_config_uri = config.string();
            storage                    = factory.open_read_write(options);
            require(bool(storage), "MCAP plugin open failed");
            storage->create_topic({"/bench/storage", "std_msgs/msg/Byte", "cdr", ""});
            output = storage->get_relative_file_path();
            if (!output.is_absolute())
                output = dir / output.filename();
        }
        const auto write_start = Clock::now();
        for (std::uint64_t i = 0; i < messages; ++i) {
            const auto slot = i % pool_count;
            /// @note The timestamp is also the unique sequence oracle used during readback.
            if (side == "ours") {
                check(writer.write(
                    channel,
                    {i + 1, i + 1, pool[slot].data(), payload, 0, std::nullopt}
                ));
            } else {
                bag_messages[slot]->time_stamp = static_cast<std::int64_t>(i + 1);
                storage->write(bag_messages[slot]);
            }
        }
        const auto write_end = Clock::now();
        if (side == "ours")
            check(writer.finish());
        else
            storage.reset();
        if (durability == "fsync")
            sync_file(output);
        const auto end = Clock::now();
        ::getrusage(RUSAGE_SELF, &after);
        const double seconds    = std::chrono::duration<double>(end - start).count();
        const auto   file_bytes = fs::file_size(output);
        /// @note Validation is outside both elapsed time and CPU accounting. Check every
        ///       payload byte, order, timestamps, count, schema and channel metadata.
        mcap::McapReader reader;
        require(reader.open(output.string()).ok(), "reader open failed");
        require(reader.header().has_value(), "missing MCAP header");
        const auto expected_library = std::getenv("ROBOT_MCAP_BENCH_EXPECT_LIBRARY");
        if (expected_library) {
            require(
                reader.header()->library == expected_library,
                "unexpected MCAP library: " + reader.header()->library
            );
        }
        require(
            reader.readSummary(mcap::ReadSummaryMethod::NoFallbackScan).ok(),
            "summary invalid"
        );
        require(
            reader.statistics() && reader.statistics()->messageCount == messages,
            "summary count mismatch"
        );
        require(!reader.chunkIndexes().empty(), "missing chunk indexes");
        for (const auto& index : reader.chunkIndexes()) {
            require(
                index.compression.empty() && index.messageIndexLength > 0,
                "compression/index settings mismatch"
            );
            require(
                index.uncompressedSize <= 1048576 + payload + 4096,
                "chunk target size mismatch"
            );
            mcap::Record record;
            require(
                mcap::McapReader::ReadRecord(*reader.dataSource(), index.chunkStartOffset, &record)
                    .ok(),
                "cannot read chunk"
            );
            mcap::Chunk chunk;
            require(mcap::McapReader::ParseChunk(record, &chunk).ok(), "cannot parse chunk");
            if (no_crc_ablation)
                require(chunk.uncompressedCrc == 0, "CRC ablation ignored");
            else {
                const auto crc = mcap::internal::crc32Final(
                    mcap::internal::crc32Update(
                        mcap::internal::CRC32_INIT,
                        chunk.records,
                        chunk.uncompressedSize
                    )
                );
                require(chunk.uncompressedCrc == crc && crc != 0, "chunk CRC missing/incorrect");
            }
        }
        std::uint64_t read = 0;
        for (const auto& view : reader.readMessages([](const mcap::Status& s) {
                 throw std::runtime_error("reader: " + s.message);
             })) {
            require(read < messages, "duplicate/extra message");
            const auto& msg = view.message;
            require(
                msg.logTime == read + 1 && msg.publishTime == read + 1,
                "timestamp/order mismatch"
            );
            require(
                msg.dataSize == payload &&
                    std::memcmp(msg.data, pool[read % pool_count].data(), payload) == 0,
                "payload mismatch"
            );
            require(
                view.channel && view.channel->topic == "/bench/storage" &&
                    view.channel->messageEncoding == "cdr",
                "channel mismatch"
            );
            require(view.schema && view.schema->name == "std_msgs/msg/Byte", "schema mismatch");
            ++read;
        }
        require(read == messages, "missing messages");
        const auto library = reader.header()->library;
        reader.close();
        std::cout << "side,payload_bytes,messages,seconds,write_seconds,finish_seconds,mib_per_s,"
                     "cpu_seconds,peak_rss_kib,file_bytes,verified,durability,chunk_crc,library\n";
        std::cout << side << ',' << payload << ',' << messages << ',' << seconds << ','
                  << std::chrono::duration<double>(write_end - write_start).count() << ','
                  << std::chrono::duration<double>(end - write_end).count() << ','
                  << total_bytes / 1048576.0 / seconds << ','
                  << cpu_seconds(after) - cpu_seconds(before) << ',' << after.ru_maxrss << ','
                  << file_bytes << ",true," << durability << ','
                  << (no_crc_ablation ? "false" : "true") << ',' << library << '\n';
        /// @note Only remove the file created by this invocation, after full validation.
        require(fs::remove(output), "cannot remove verified benchmark data");
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "storage comparison failed: " << e.what() << '\n';
        return 1;
    }
}
