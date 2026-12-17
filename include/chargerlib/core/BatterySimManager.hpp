#pragma once

#include <cstddef>
#include <functional>
#include <memory>

#include "wpi/units/current.hpp"

namespace chargerlib {

// Use on the simulation thread. Suppliers must not mutate the registry during Update().
class BatterySimManager {
    struct Registry;

public:
    using CurrentSupplier = std::function<wpi::units::ampere_t()>;

    class Registration {
    public:
        ~Registration();
        Registration(Registration&& other) noexcept;
        Registration& operator=(Registration&& other) noexcept;
        Registration(const Registration&) = delete;
        Registration& operator=(const Registration&) = delete;

    private:
        friend class BatterySimManager;
        Registration(const std::shared_ptr<Registry>& registry, std::size_t id);
        void Reset() noexcept;

        std::weak_ptr<Registry> registry;
        std::size_t id;
    };

    BatterySimManager();
    BatterySimManager(const BatterySimManager&) = delete;
    BatterySimManager& operator=(const BatterySimManager&) = delete;

    [[nodiscard]] Registration Register(CurrentSupplier supplier);
    void Update();

private:
    std::shared_ptr<Registry> registry;
};

}  // namespace chargerlib