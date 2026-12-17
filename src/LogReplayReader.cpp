#include "chargerlib/core/LogReplayReader.hpp"
#include <system_error>

namespace chargerlib {
namespace {
auto OpenLog(std::string_view path) {
    auto buffer = wpi::util::MemoryBuffer::GetFile(path);
    if (!buffer) throw std::system_error{buffer.error(), "Cannot open WPILOG"};
    return std::move(*buffer);
}
}
LogReplayReader::LogReplayReader(std::span<const std::uint8_t> bytes)
    : reader{wpi::util::MemoryBuffer::GetMemBufferCopy(bytes)} {
    if (!reader.IsValid()) throw std::invalid_argument{"Invalid WPILOG buffer"};
}
LogReplayReader::LogReplayReader(std::string_view path) : reader{OpenLog(path)} {
    if (!reader.IsValid()) throw std::invalid_argument{"Invalid WPILOG file"};
}
}