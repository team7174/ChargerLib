#pragma once

#include <optional>

#include "wpi/units/length.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {

struct DistanceSensorInputs {
    wpi::units::meter_t distance{};
    bool isDetected = false;
    double signalStrength = 0.0;  // Sensor-native scale, not normalized.
    bool connected = false;
};

class DistanceSensorIO {
public:
    virtual ~DistanceSensorIO() = default;
    virtual void UpdateInputs(DistanceSensorInputs& out) const = 0;
};

class DistanceSensorIOSim final : public DistanceSensorIO {
public:
    void SetDistance(wpi::units::meter_t distance);
    void SetDetectionThreshold(std::optional<wpi::units::meter_t> threshold);
    void SetDetected(bool detected);
    void SetSignalStrength(double strength);
    void SetConnected(bool connected);
    void UpdateInputs(DistanceSensorInputs& out) const override;

private:
    DistanceSensorInputs inputs;
    std::optional<wpi::units::meter_t> threshold;
};

}  // namespace chargerlib

template <>
struct wpi::util::Struct<chargerlib::DistanceSensorInputs> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibDistanceSensorInputs"; }
    static constexpr size_t GetSize() { return 18; }
    static constexpr std::string_view GetSchema() {
        return "double distanceMeters;bool isDetected;double signalStrength;bool connected";
    }
    static void Pack(std::span<uint8_t> data, const chargerlib::DistanceSensorInputs& value) {
        wpi::util::PackStruct(data.subspan<0, 8>(), value.distance.value());
        wpi::util::PackStruct(data.subspan<8, 1>(), value.isDetected);
        wpi::util::PackStruct(data.subspan<9, 8>(), value.signalStrength);
        wpi::util::PackStruct(data.subspan<17, 1>(), value.connected);
    }
    static chargerlib::DistanceSensorInputs Unpack(std::span<const uint8_t> data) {
        return {wpi::units::meter_t{wpi::util::UnpackStruct<double>(data.subspan<0, 8>())},
                wpi::util::UnpackStruct<bool>(data.subspan<8, 1>()),
                wpi::util::UnpackStruct<double>(data.subspan<9, 8>()),
                wpi::util::UnpackStruct<bool>(data.subspan<17, 1>())};
    }
};

static_assert(wpi::util::StructSerializable<chargerlib::DistanceSensorInputs>);