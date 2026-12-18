#pragma once
#include <set>
#include <stdexcept>
#include "wpi/datalog/DataLogReader.hpp"
#include "wpi/util/MemoryBuffer.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {
/// Reads typed WPILOG records without recreating scheduler timing.
class LogReplayReader {
public:
    /// Copy log bytes so the source span may expire.
    explicit LogReplayReader(std::span<const std::uint8_t> bytes);
    /// Open a recorded log by file name.
    explicit LogReplayReader(std::string_view filename);

    // Preserve file order and raw log timestamps, including repeated timestamps.
    /// Visit exact path and type matches in file order as (nanoseconds, snapshot). Return the
    /// count; wrong record sizes throw.
    template<class T, class Visitor, class... Info>
        requires wpi::util::StructSerializable<T, Info...>
    std::size_t ForEach(std::string_view path, Visitor&& visit, const Info&... info) const {
        std::set<int> entries;
        std::size_t count = 0;
        const auto type = wpi::util::GetStructTypeString<T>(info...);
        for (const auto& record : reader) {
            wpi::log::StartRecordData start;
            int finish;
            if (record.GetStartData(&start)) {
                entries.erase(start.entry);
                if (start.name == path && start.type == type) entries.insert(start.entry);
            } else if (record.GetFinishEntry(&finish)) {
                entries.erase(finish);
            } else if (entries.contains(record.GetEntry())) {
                if (record.GetRaw().size() != wpi::util::GetStructSize<T>(info...))
                    throw std::runtime_error{"Wrong WPILOG struct record size"};
                visit(record.GetTimestamp(), wpi::util::UnpackStruct<T>(record.GetRaw(), info...));
                ++count;
            }
        }
        return count;
    }
private:
    wpi::log::DataLogReader reader;
};
}