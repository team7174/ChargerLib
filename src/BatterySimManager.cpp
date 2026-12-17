#include "chargerlib/core/BatterySimManager.hpp"

#include <array>
#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>

#include "wpi/framework/RobotBase.hpp"
#include "wpi/simulation/BatterySim.hpp"
#include "wpi/simulation/RoboRioSim.hpp"

namespace chargerlib {

struct BatterySimManager::Registry {
    std::map<std::size_t, CurrentSupplier> suppliers;
    std::size_t nextId = 0;
};

BatterySimManager::Registration::Registration(const std::shared_ptr<Registry>& registry, std::size_t id)
    : registry{registry}, id{id} {}

BatterySimManager::Registration::~Registration() {
    Reset();
}

BatterySimManager::Registration::Registration(Registration&& other) noexcept
    : registry{std::move(other.registry)}, id{other.id} {}

BatterySimManager::Registration& BatterySimManager::Registration::operator=(Registration&& other) noexcept {
    if (this != &other) {
        Reset();
        registry = std::move(other.registry);
        id = other.id;
    }
    return *this;
}

void BatterySimManager::Registration::Reset() noexcept {
    if (auto state = registry.lock()) {
        state->suppliers.erase(id);
    }
    registry.reset();
}

BatterySimManager::BatterySimManager() : registry{std::make_shared<Registry>()} {}

BatterySimManager::Registration BatterySimManager::Register(CurrentSupplier supplier) {
    if (!supplier) {
        throw std::invalid_argument{"Battery current supplier must not be empty"};
    }
    const auto id = registry->nextId++;
    registry->suppliers.emplace(id, std::move(supplier));
    return Registration{registry, id};
}

void BatterySimManager::Update() {
    if (!wpi::RobotBase::IsSimulation()) {
        return;
    }
    wpi::units::ampere_t total{};
    for (const auto& entry : registry->suppliers) {
        const auto current = entry.second();
        if (std::isfinite(current.value()) && current.value() >= 0.0) {
            total += current;
        }
    }
    const std::array loads{total};
    wpi::sim::RoboRioSim::SetVInVoltage(
        wpi::sim::BatterySim::Calculate(std::span<const wpi::units::ampere_t>{loads}));
}

}  // namespace chargerlib