#pragma once

#include "wpi/hardware/discrete/DigitalInput.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {

/// Logical switch state and read health.
struct DigitalSensorInputs {
    bool triggered = false;
    bool connected = false;
};

/// Reads a switch after any configured polarity conversion.
class DigitalSensorIO {
public:
    /// Allow destruction through the IO interface.
    virtual ~DigitalSensorIO() = default;
    /// Fill the sensor snapshot; check connected before using the readings.
    virtual void UpdateInputs(DigitalSensorInputs& out) const = 0;
};

// DIO cannot diagnose a broken wire; connected reports successful construction.
/// DIO input; a successful read cannot rule out a broken wire.
class DigitalSensorIODIO final : public DigitalSensorIO {
public:
    /// Select the channel and invert for active-low wiring.
    explicit DigitalSensorIODIO(int channel, bool inverted = false);
    /// Fill the sensor snapshot; check connected before using the readings.
    void UpdateInputs(DigitalSensorInputs& out) const override;

private:
    wpi::DigitalInput input;
    bool inverted;
};

/// Controllable switch for desktop tests.
class DigitalSensorIOSim final : public DigitalSensorIO {
public:
    /// Inject the logical switch state after polarity conversion.
    void SetTriggered(bool triggered);
    /// Inject a disconnect or restore connectivity for recovery tests.
    void SetConnected(bool connected);
    /// Fill the sensor snapshot; check connected before using the readings.
    void UpdateInputs(DigitalSensorInputs& out) const override;

private:
    DigitalSensorInputs inputs;
};

}  // namespace chargerlib

/// WPILib wire codec for DigitalSensorInputs.
template <>
struct wpi::util::Struct<chargerlib::DigitalSensorInputs> {
    /// Return the stable wire name used to match recorded data.
    static constexpr std::string_view GetTypeName() { return "ChargerLibDigitalSensorInputs"; }
    /// Return the packed byte count, excluding native padding.
    static constexpr size_t GetSize() { return 2; }
    /// Describe serialized fields in wire order.
    static constexpr std::string_view GetSchema() { return "bool triggered;bool connected"; }
    /// Encode in schema order into at least GetSize() writable bytes.
    static void Pack(std::span<uint8_t> data, const chargerlib::DigitalSensorInputs& value) {
        wpi::util::PackStruct(data.subspan<0, 1>(), value.triggered);
        wpi::util::PackStruct(data.subspan<1, 1>(), value.connected);
    }
    /// Decode one record from at least GetSize() bytes in schema order.
    static chargerlib::DigitalSensorInputs Unpack(std::span<const uint8_t> data) {
        return {wpi::util::UnpackStruct<bool>(data.subspan<0, 1>()),
                wpi::util::UnpackStruct<bool>(data.subspan<1, 1>())};
    }
};

static_assert(wpi::util::StructSerializable<chargerlib::DigitalSensorInputs>);