#pragma once

#include <utility>

namespace chargerlib::ctre::detail {

// Read only after the whole batch succeeds. Do not reuse partially refreshed signals.
template <typename Inputs>
class ConnectedSample {
public:
    template <typename Refresh, typename Read>
    Inputs Poll(bool configured, Refresh&& refresh, Read&& read) {
        if (!configured || !std::forward<Refresh>(refresh)()) {
            auto disconnected = lastGood;
            disconnected.connected = false;
            return disconnected;
        }
        lastGood = std::forward<Read>(read)();
        lastGood.connected = true;
        return lastGood;
    }

private:
    Inputs lastGood{};
};

}  // namespace chargerlib::ctre::detail