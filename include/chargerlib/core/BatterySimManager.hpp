#pragma once

#include <cstddef>
#include <functional>
#include <memory>

#include "wpi/units/current.hpp"

namespace chargerlib {

// Use on the simulation thread. Suppliers must not mutate the registry during Update().
/// Aggregates loads on the simulation thread. Never mutate registrations from a supplier.
class BatterySimManager {
    struct Registry;

public:
    /// Return live supply amps, not motor phase current.
    using CurrentSupplier = std::function<wpi::units::ampere_t()>;

    /// Move-only load handle; destroy before anything its supplier borrows.
    class Registration {
    public:
        /// Remove this load from subsequent updates.
        ~Registration();
        /// Transfer the load without registering it twice.
        Registration(Registration&& other) noexcept;
        /// Release the old load and take ownership of the incoming one.
        Registration& operator=(Registration&& other) noexcept;
        /// Keep a single owner; copying is disabled.
        Registration(const Registration&) = delete;
        /// Keep a single owner; copying is disabled.
        Registration& operator=(const Registration&) = delete;

    private:
        friend class BatterySimManager;
        Registration(const std::shared_ptr<Registry>& registry, std::size_t id);
        void Reset() noexcept;

        std::weak_ptr<Registry> registry;
        std::size_t id;
    };

    /// Create the shared load registry for one robot.
    BatterySimManager();
    /// Keep a single owner; copying is disabled.
    BatterySimManager(const BatterySimManager&) = delete;
    /// Keep a single owner; copying is disabled.
    BatterySimManager& operator=(const BatterySimManager&) = delete;

    /// Retain the returned handle for as long as this load contributes current.
    [[nodiscard]] Registration Register(CurrentSupplier supplier);
    /// Sample all loads once after stepping every plant and update battery voltage.
    void Update();

private:
    std::shared_ptr<Registry> registry;
};

}  // namespace chargerlib