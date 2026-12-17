#pragma once

#include "wpi/hardware/discrete/DigitalInput.hpp"
#include "wpi/util/struct/Struct.hpp"

namespace chargerlib {

struct DigitalSensorInputs {
    bool triggered = false;
    bool connected = false;
};

class DigitalSensorIO {
public:
    virtual ~DigitalSensorIO() = default;
    virtual void UpdateInputs(DigitalSensorInputs& out) const = 0;
};

// DIO cannot diagnose a broken wire; connected reports successful construction.
class DigitalSensorIODIO final : public DigitalSensorIO {
public:
    explicit DigitalSensorIODIO(int channel, bool inverted = false);
    void UpdateInputs(DigitalSensorInputs& out) const override;

private:
    wpi::DigitalInput input;
    bool inverted;
};

class DigitalSensorIOSim final : public DigitalSensorIO {
public:
    void SetTriggered(bool triggered);
    void SetConnected(bool connected);
    void UpdateInputs(DigitalSensorInputs& out) const override;

private:
    DigitalSensorInputs inputs;
};

}  // namespace chargerlib

template <>
struct wpi::util::Struct<chargerlib::DigitalSensorInputs> {
    static constexpr std::string_view GetTypeName() { return "ChargerLibDigitalSensorInputs"; }
    static constexpr size_t GetSize() { return 2; }
    static constexpr std::string_view GetSchema() { return "bool triggered;bool connected"; }
    static void Pack(std::span<uint8_t> data, const chargerlib::DigitalSensorInputs& value) {
        wpi::util::PackStruct(data.subspan<0, 1>(), value.triggered);
        wpi::util::PackStruct(data.subspan<1, 1>(), value.connected);
    }
    static chargerlib::DigitalSensorInputs Unpack(std::span<const uint8_t> data) {
        return {wpi::util::UnpackStruct<bool>(data.subspan<0, 1>()),
                wpi::util::UnpackStruct<bool>(data.subspan<1, 1>())};
    }
};

static_assert(wpi::util::StructSerializable<chargerlib::DigitalSensorInputs>);