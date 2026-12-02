#include "CaptureInformation_generated.h"

#define MCAP_IMPLEMENTATION
#include "mcap/reader.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <unistd.h>

#include <nlohmann/json.hpp>

namespace {

namespace fs = std::filesystem;
using nlohmann::json;

constexpr std::string_view imageTopic = "/Dart";
constexpr uint64_t nanosPerSecond = 1'000'000'000;

class OutputLog {
public:
    explicit OutputLog(const fs::path& output) : output_(output) {
        if (fs::exists(output_)) {
            throw std::runtime_error("output already exists: " + output_.string());
        }
        fs::create_directories(output_.parent_path());
        temporary_ = output_.string() + ".tmp.XXXXXX";
        const int descriptor = mkstemp(temporary_.data());
        if (descriptor < 0) {
            throw std::system_error(errno, std::generic_category(), "creating temporary log");
        }
        file_.reset(fdopen(descriptor, "w"));
        if (!file_) {
            const int error = errno;
            close(descriptor);
            removeTemporary();
            throw std::system_error(error, std::generic_category(), "opening temporary log");
        }
    }

    ~OutputLog() {
        file_.reset();
        removeTemporary();
    }

    void write(const json& frame) {
        const std::string line = frame.dump() + '\n';
        if (std::fwrite(line.data(), 1, line.size(), file_.get()) != line.size()) {
            throw std::system_error(errno, std::generic_category(), "writing log");
        }
    }

    void publish() {
        if (std::fclose(file_.release()) != 0) {
            throw std::system_error(errno, std::generic_category(), "closing log");
        }
        // Publish the complete file without replacing an existing output, even across concurrent runs.
        fs::create_hard_link(temporary_, output_);
    }

private:
    void removeTemporary() noexcept {
        std::error_code error;
        fs::remove(temporary_, error);
    }

    fs::path output_;
    std::string temporary_;
    std::unique_ptr<std::FILE, decltype(&std::fclose)> file_{nullptr, std::fclose};
};

json describeFrame(const mcap::MessageView& view, const std::string& source, uint64_t index) {
    if (!view.schema || view.schema->name != "foxglove.CaptureInformation"
        || view.channel->messageEncoding != "flatbuffer") {
        throw std::runtime_error("unsupported image message schema");
    }

    const auto& message = view.message;
    if (message.dataSize >= FLATBUFFERS_MAX_BUFFER_SIZE) {
        throw std::runtime_error("image message exceeds the FlatBuffers size limit");
    }
    flatbuffers::Verifier verifier(reinterpret_cast<const uint8_t*>(message.data), message.dataSize);
    if (!foxglove::VerifyCaptureInformationBuffer(verifier)) {
        throw std::runtime_error("invalid FlatBuffers payload");
    }

    const auto* image = foxglove::GetCaptureInformation(message.data)->raw_image();
    if (!image || !image->data() || image->width() == 0 || image->height() == 0
        || image->step() == 0 || image->data()->size() != uint64_t{image->step()} * image->height()) {
        throw std::runtime_error("missing or inconsistent raw image data");
    }

    json payloadTime = nullptr;
    if (const auto* timestamp = image->timestamp()) {
        if (timestamp->nsec() >= nanosPerSecond) {
            throw std::runtime_error("invalid image timestamp nanoseconds");
        }
        payloadTime = timestamp->sec() * nanosPerSecond + timestamp->nsec();
    }

    return {
        {"frame_index", index},
        {"image_frame_id", image->frame_id() ? json(image->frame_id()->str()) : json(nullptr)},
        {"source_mcap", source},
        {"source_topic", view.channel->topic},
        {"image_bytes", image->data()->size()},
        {"capture_time_ms", nullptr}, // The legacy writer does not preserve the original camera timestamp.
        {"image_payload_time_ns", payloadTime},
        {"mcap_log_time_ns", message.logTime},
        {"mcap_publish_time_ns", message.publishTime},
    };
}

uint64_t readFrames(const std::string& source, const fs::path& output) {
    mcap::McapReader reader;
    if (const auto status = reader.open(source); !status.ok()) {
        throw std::runtime_error("opening MCAP: " + status.message);
    }

    OutputLog log(output);
    mcap::ReadMessageOptions options;
    options.topicFilter = [](std::string_view topic) { return topic == imageTopic; };
    const auto onProblem = [](const mcap::Status& status) {
        throw std::runtime_error("reading MCAP: " + status.message);
    };

    uint64_t count = 0;
    for (const auto& view : reader.readMessages(onProblem, options)) {
        try {
            log.write(describeFrame(view, source, ++count));
        } catch (const std::exception& error) {
            throw std::runtime_error("frame " + std::to_string(count) + ": " + error.what());
        }
    }
    if (count == 0) {
        throw std::runtime_error("no /Dart image messages in the recording");
    }
    log.publish();
    return count;
}

void printUsage(std::ostream& stream) {
    stream << "Usage: offline_frame_diagnostics RECORDING.mcap [OUTPUT.jsonl]\n"
           << "Default output: " << DEFAULT_LOG_PATH << '\n'
           << "Writes one row per validated /Dart image in MCAP file order.\n"
           << "Replay time basis: mcap_log_time_ns (original MCAP recorder time, Unix epoch).\n"
           << "image_payload_time_ns is the RawImage timestamp, also assigned while recording\n"
           << "by the legacy writer. Original camera acquisition time is unknown (capture_time_ms=null).\n";
}

} // namespace

int main(int argc, char* argv[]) {
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        printUsage(std::cout);
        return 0;
    }
    if (argc < 2 || argc > 3) {
        printUsage(std::cerr);
        return 2;
    }

    try {
        const auto source = fs::canonical(argv[1]);
        if (!fs::is_regular_file(source)) {
            throw std::runtime_error("input must be a regular MCAP file");
        }
        const auto output = fs::absolute(argc == 3 ? argv[2] : DEFAULT_LOG_PATH);
        const auto count = readFrames(source.string(), output);
        std::cout << "[offline-frame-diagnostics] wrote " << count << " frames to "
                  << output.string() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "[offline-frame-diagnostics] " << error.what() << '\n';
        return 1;
    }
}
