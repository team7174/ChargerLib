#pragma once

#include <optional>

#include "wpi/units/length.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {

/// Range in meters, detection flag, signal strength and health.
struct DistanceSensorInputs {
    wpi::units::meter_t distance{};
    bool isDetected = false;
    double signalStrength = 0.0;  // Sensor-native scale, not normalized.
    bool connected = false;
};

/// Reads proximity and distance as a single sample.
class DistanceSensorIO {
public:
    /// Allow destruction through the IO interface.
    virtual ~DistanceSensorIO() = default;
    /// Fill the sensor snapshot; check connected before using the readings.
    virtual void UpdateInputs(DistanceSensorInputs& out) const = 0;
};

/// Simulates manual or threshold-based detection.
class DistanceSensorIOSim final : public DistanceSensorIO {
public:
    /// Inject the measured range in meters.
    void SetDistance(wpi::units::meter_t distance);
    /// Set a range threshold in meters or pass nullopt for manual detection.
    void SetDetectionThreshold(std::optional<wpi::units::meter_t> threshold);
    /// Supply the manual detection state.
    void SetDetected(bool detected);
    /// Inject the sensor signal strength.
    void SetSignalStrength(double strength);
    /// Inject a disconnect or restore connectivity for recovery tests.
    void SetConnected(bool connected);
    /// Fill the sensor snapshot; check connected before using the readings.
    void UpdateInputs(DistanceSensorInputs& out) const override;

private:
    DistanceSensorInputs inputs;
    std::optional<wpi::units::meter_t> threshold;
};

}  // namespace chargerlib

/// WPILib wire codec for DistanceSensorInputs.
template <>
struct wpi::util::Struct<chargerlib::DistanceSensorInputs> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibDistanceSensorInputs"; }
    /// Return the packed byte count, excluding native padding.
    static constexpr size_t GetSize() { return 18; }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() {
        return "double distanceMeters;bool isDetected;double signalStrength;bool connected";
    }
    /// Encode in schema order into at least GetSize() writable bytes.
    static void Pack(std::span<uint8_t> data, const chargerlib::DistanceSensorInputs& value) {
        wpi::util::PackStruct(data.subspan<0, 8>(), value.distance.value());
        wpi::util::PackStruct(data.subspan<8, 1>(), value.isDetected);
        wpi::util::PackStruct(data.subspan<9, 8>(), value.signalStrength);
        wpi::util::PackStruct(data.subspan<17, 1>(), value.connected);
    }
    /// Decode one record from at least GetSize() bytes in schema order.
    static chargerlib::DistanceSensorInputs Unpack(std::span<const uint8_t> data) {
        return {wpi::units::meter_t{wpi::util::UnpackStruct<double>(data.subspan<0, 8>())},
                wpi::util::UnpackStruct<bool>(data.subspan<8, 1>()),
                wpi::util::UnpackStruct<double>(data.subspan<9, 8>()),
                wpi::util::UnpackStruct<bool>(data.subspan<17, 1>())};
    }
};

static_assert(wpi::util::StructSerializable<chargerlib::DistanceSensorInputs>);