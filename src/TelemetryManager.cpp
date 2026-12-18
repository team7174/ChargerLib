#include "chargerlib/core/TelemetryManager.hpp"
#include "chargerlib/core/BatteryHealthMonitor.hpp"
#include "chargerlib/core/UnitMetadata.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <format>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include "wpi/hal/HAL.h"
#include "wpi/nt/IntegerTopic.hpp"
#include "wpi/util/Alert.hpp"

#include "wpi/driverstation/DriverStation.hpp"
#include "wpi/driverstation/MatchState.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/system/DataLogManager.hpp"
#include "wpi/system/RobotController.hpp"
#include "wpi/system/WPILibVersion.hpp"

#ifndef CHARGERLIB_GIT_SHA
#define CHARGERLIB_GIT_SHA "unknown"
#endif
#ifndef CHARGERLIB_GIT_BRANCH
#define CHARGERLIB_GIT_BRANCH "unknown"
#endif
#ifndef CHARGERLIB_GIT_DIRTY
#define CHARGERLIB_GIT_DIRTY "unknown"
#endif

namespace chargerlib {

CanBusSample CanBusMonitor::Read(wpi::CANPort port) {
    try {
        const auto s = wpi::RobotController::GetCANStatus(port);
        return {true, false, s.percentBusUtilization, -1, -1, s.busOffCount, s.txFullCount,
                s.receiveErrorCount, s.transmitErrorCount};
    } catch (const std::exception&) { return {}; }
}

BuildInfo BuildInfo::Current() {
#if defined(CHARGERLIB_BUILD_CONFIG)
    constexpr auto configuration = CHARGERLIB_BUILD_CONFIG;
#elif defined(_DEBUG)
    constexpr auto configuration = "Debug";
#elif defined(NDEBUG) || defined(_MSC_VER)
    constexpr auto configuration = "Release";
#elif defined(__OPTIMIZE__)
    // SystemCore GCC defines the same macros for -Og -g and -O2.
    constexpr auto configuration = "Optimized";
#else
    constexpr auto configuration = "Unoptimized";
#endif
#if defined(__linux__) && defined(__aarch64__)
    constexpr auto target = "Linux ARM64";
#elif defined(_WIN32)
    constexpr auto target = "Windows";
#elif defined(__APPLE__)
    constexpr auto target = "macOS";
#elif defined(__linux__)
    constexpr auto target = "Linux";
#else
    constexpr auto target = "unknown";
#endif
    return {CHARGERLIB_GIT_SHA, CHARGERLIB_GIT_BRANCH, CHARGERLIB_GIT_DIRTY,
            __DATE__ " " __TIME__, configuration, target};
}

namespace {
std::string OSVersion() {
#ifdef __linux__
    std::string release;
    if (std::getline(std::ifstream{"/proc/sys/kernel/osrelease"}, release)) return "Linux " + release;
#endif
    return std::string{BuildInfo::Current().target};
}

template<class Entry, class Publisher>
struct Metric {
    Entry entry;
    Publisher publisher;
    ~Metric() { entry = {}; }
    void Write(const auto& value) { entry.Append(value); publisher.Set(value); }
};
}

struct TelemetryManager::Diagnostics {
    using Alert = wpi::util::Alert;
    using Number = Metric<wpi::log::DoubleLogEntry, wpi::nt::DoublePublisher>;
    using Count = Metric<wpi::log::IntegerLogEntry, wpi::nt::IntegerPublisher>;
    using Text = Metric<wpi::log::StringLogEntry, wpi::nt::StringPublisher>;
    wpi::log::DataLog& log;
    wpi::nt::NetworkTableInstance nt;
    wpi::CANPort bus;
    Text StringMetric(std::string_view key) {
        const auto path = std::format("/ChargerLib/System/{}", key);
        return {{log, path}, nt.GetStringTopic(path).Publish()};
    }
    Text os = StringMetric("OSVersion"), version = StringMetric("WPILibVersion"),
         buildVersion = StringMetric("BuildVersion"), network = StringMetric("Network/Status");
    using Flag = Metric<wpi::log::BooleanLogEntry, wpi::nt::BooleanPublisher>;
    Flag Boolean(std::string_view key) {
        const auto path = std::format("/ChargerLib/System/{}", key);
        return {{log, path}, nt.GetBooleanTopic(path).Publish()};
    }
    Flag active = Boolean("LoopAlertActive"), imuConnected = Boolean("IMU/Connected");
    Number Numeric(std::string_view key, std::string_view unit) {
        const auto path = std::format("/ChargerLib/System/{}", key);
        return {{log, path, UnitMetadata::Json(unit)}, UnitMetadata::Publish(nt.GetDoubleTopic(path), unit)};
    }
    Count Counter(std::string_view key) {
        const auto path = std::format("/ChargerLib/System/{}", key);
        return {{log, path, UnitMetadata::Json("count")}, UnitMetadata::Publish(nt.GetIntegerTopic(path), "count")};
    }
    struct Bus {
        Diagnostics& d;
        std::string root;
        Flag available = d.Boolean(root + "Available"), fd = d.Boolean(root + "CanFD");
        Number load = d.Numeric(root + "Utilization", "ratio"), maxRate = d.Numeric(root + "MaxBandwidth", "bits/s"),
               frames = d.Numeric(root + "FramesPerSecond", "Hz");
        Count off = d.Counter(root + "BusOffCount"), full = d.Counter(root + "TxFullCount"),
              rx = d.Counter(root + "ReceiveErrorCount"), tx = d.Counter(root + "TransmitErrorCount");
        void Write(CanBusSample s) {
            if (!s.available || !(s.utilization >= 0 && s.utilization <= 1)) s = {};
            available.Write(s.available); fd.Write(s.canFD); load.Write(s.utilization);
            auto rate = [](double x) { return std::isfinite(x) && x >= 0 ? x : -1.; };
            maxRate.Write(rate(s.maxBandwidth)); frames.Write(rate(s.framesPerSecond));
            off.Write(s.busOffCount); full.Write(s.txFullCount);
            rx.Write(s.receiveErrorCount); tx.Write(s.transmitErrorCount);
        }
    };
    Bus buses[5]{{*this, "CAN/can_s0/"}, {*this, "CAN/can_s1/"}, {*this, "CAN/can_s2/"},
                 {*this, "CAN/can_s3/"}, {*this, "CAN/can_s4/"}};
    Flag reachable = Boolean("Radio/Available"), linked = Boolean("Radio/Linked"), poor = Boolean("Radio/BadLink");
    Text mode = StringMetric("Radio/Mode"), ssid = StringMetric("Radio/SSID");
    Number channel = Numeric("Radio/Channel", "count"), rssi = Numeric("Radio/RSSI", "dBm"),
           snr = Numeric("Radio/SNR", "dB"), up = Numeric("Radio/TxBandwidth", "Mbps"),
           down = Numeric("Radio/RxBandwidth", "Mbps");
    BatteryHealthMonitor battery;
    Number Power(std::string_view key, std::string_view unit) {
        const auto path = std::format("/ChargerLib/Power/{}", key);
        return {{log, path, UnitMetadata::Json(unit)}, UnitMetadata::Publish(nt.GetDoubleTopic(path), unit)};
    }
    Number resistance = Power("EstimatedInternalResistanceOhms", "ohms"), rest = Power("RestingVolts", "volts"),
           minimum = Power("MinVoltage", "volts"), amps = Power("TotalCurrent", "amps");
    Flag weak{{log, "/ChargerLib/Power/WeakBattery"}, nt.GetBooleanTopic("/ChargerLib/Power/WeakBattery").Publish()};
    void Battery(double volts, double current) {
        const auto h = battery.Update(wpi::units::volt_t{volts}, wpi::units::ampere_t{current});
        amps.Write(std::isfinite(current) && current >= 0 ? current : -1.);
        resistance.Write(h.estimatedInternalResistanceOhms); rest.Write(h.restingVolts);
        minimum.Write(h.minVoltage); weak.Write(h.weakBattery);
    }
    Number yaw = Numeric("IMU/YawTurns", "turns"), pitch = Numeric("IMU/PitchTurns", "turns"),
           roll = Numeric("IMU/RollTurns", "turns"), yawRate = Numeric("IMU/YawRateTurnsPerSecond", "turns/s");
    Number loop = Numeric("LoopTimeSeconds", "seconds"), utilization = Numeric("CAN/Utilization", "ratio"),
           cpu = Numeric("CPUPercent", "percent"), ram = Numeric("RAMPercent", "percent"),
           temperature = Numeric("TemperatureCelsius", "celsius"), disk = Numeric("DiskFreePercent", "percent"),
           thresholdSeconds = Numeric("LoopThresholdSeconds", "seconds"),
           excess = Numeric("LoopOverrunSeconds", "seconds"), fps = Numeric("CAN/FramesPerSecond", "Hz");
    Count overruns = Counter("LoopOverruns"), clients = Counter("NTClientCount"),
          off = Counter("CAN/BusOff"), full = Counter("CAN/TxFull"),
          rx = Counter("CAN/RxErrors"), tx = Counter("CAN/TxErrors");
    Metric<wpi::log::StringLogEntry, wpi::nt::StringPublisher> names{
        {log, "/ChargerLib/System/NTClients"}, nt.GetStringTopic("/ChargerLib/System/NTClients").Publish()};
    wpi::log::StringLogEntry console{log, "/ChargerLib/Console"}, messages{log, "messages"};
    Alert slow{"ChargerLib", "Loop", "Robot loop overrun", Alert::Level::MEDIUM};
    Alert can{"ChargerLib", "CAN", "Repeated CAN bus-off or TX-full", Alert::Level::MEDIUM};
    Alert lowDisk{"ChargerLib", "Disk", "Less than 10% disk space available", Alert::Level::MEDIUM};
    std::optional<int64_t> last, lastHost;
    int64_t overrunCount = 0;
    int lastOff = 0, lastFull = 0, streak = 0;
#ifdef __linux__
    double previousTotal = 0, previousIdle = 0;
#endif
    Diagnostics(wpi::log::DataLog& sink, wpi::nt::NetworkTableInstance instance, wpi::CANPort port)
        : log{sink}, nt{instance}, bus{port} {}
    ~Diagnostics() {
        console = {};
        messages = {};
        slow.Set(false); can.Set(false); lowDisk.Set(false);
    }

    void Host() {
        double load = -1, memory = -1, degrees = -1;
#ifdef __linux__
        std::string key;
        double user, nice, system, idle, wait, irq, soft, steal;
        if (std::ifstream{"/proc/stat"} >> key >> user >> nice >> system >> idle >> wait >> irq >> soft >> steal) {
            const double total = user + nice + system + idle + wait + irq + soft + steal;
            if (previousTotal > 0 && total > previousTotal)
                load = std::clamp(100 * (1 - (idle + wait - previousIdle) / (total - previousTotal)), 0., 100.);
            previousTotal = total;
            previousIdle = idle + wait;
        }
        std::ifstream info{"/proc/meminfo"};
        double value, totalRam = 0;
        std::string units;
        while (info >> key >> value >> units) {
            if (key == "MemTotal:") totalRam = value;
            if (key == "MemAvailable:" && totalRam > 0) {
                memory = std::clamp(100 * (1 - value / totalRam), 0., 100.);
                break;
            }
        }
        if (std::ifstream{"/sys/class/thermal/thermal_zone0/temp"} >> value) degrees = value / 1000;
#endif
        cpu.Write(load); ram.Write(memory); temperature.Write(degrees);
        std::error_code ec;
        const auto space = std::filesystem::space(".", ec);
        const double available = !ec && space.capacity ? 100.0 * static_cast<double>(space.available) /
            static_cast<double>(space.capacity) : -1;
        disk.Write(available);
        lowDisk.Set(available >= 0 && available < 10);
        const auto connections = nt.GetConnections();
        clients.Write(static_cast<int64_t>(connections.size()));
        std::string list;
        for (const auto& client : connections) {
            if (!list.empty()) list += ", ";
            list += client.remote_id + "@" + client.remote_ip;
        }
        names.Write(list);
    }
    void Update(double threshold, const SystemInputs& samples) {
        const auto now = HAL_GetMonotonicTime();
        const double elapsed = last && now > *last ? static_cast<double>(now - *last) * 1e-9 : 0;
        last = now;
        loop.Write(elapsed);
        slow.Set(elapsed > threshold);
        active.Write(elapsed > threshold);
        thresholdSeconds.Write(threshold);
        excess.Write(std::max(0., elapsed - threshold));
        const double rate = samples.canFramesPerSecond.value_or(-1);
        fps.Write(std::isfinite(rate) && rate >= 0 ? rate : -1.);
        const auto radio = samples.radio.value_or(RadioStatus{});
        reachable.Write(radio.available); linked.Write(radio.linked); poor.Write(radio.badLink);
        mode.Write(radio.mode); ssid.Write(radio.ssid); channel.Write(radio.channel);
        rssi.Write(radio.rssi); snr.Write(radio.snr); up.Write(radio.txMbps); down.Write(radio.rxMbps);
        const std::string_view link = !radio.available ? "unavailable" : !radio.linked ? "disconnected" :
                                      radio.badLink ? "degraded" : "connected";
        network.Write(samples.networkStatus.empty() ? link : samples.networkStatus);
        auto orientation = samples.imu.value_or(GyroInputs{});
        if (!std::isfinite(orientation.yaw.value()) || !std::isfinite(orientation.pitch.value()) ||
            !std::isfinite(orientation.roll.value()) || !std::isfinite(orientation.yawRate.value()))
            orientation = {};
        imuConnected.Write(orientation.connected);
        yaw.Write(orientation.yaw.value());
        pitch.Write(orientation.pitch.value());
        roll.Write(orientation.roll.value());
        yawRate.Write(orientation.yawRate.value());
        if (elapsed > threshold) ++overrunCount;
        overruns.Write(overrunCount);
        const auto status = CanBusMonitor::Read(bus);
        for (std::size_t i = 0; i < samples.canBuses.size(); ++i) {
            const auto port = static_cast<wpi::CANPort>(i);
            buses[i].Write(samples.canBuses[i] ? *samples.canBuses[i] :
                           port == bus ? status : CanBusMonitor::Read(port));
        }
        utilization.Write(status.utilization);
        off.Write(status.busOffCount); full.Write(status.txFullCount);
        rx.Write(status.receiveErrorCount); tx.Write(status.transmitErrorCount);
        streak = status.busOffCount > lastOff || status.txFullCount > lastFull ? std::min(3, streak + 1) : 0;
        can.Set(streak == 3);
        lastOff = status.busOffCount; lastFull = status.txFullCount;
        if (!lastHost || now < *lastHost || now - *lastHost >= 1'000'000'000) {
            Host();
            lastHost = now;
        }
    }
};

TelemetryManager::TelemetryManager() = default;
TelemetryManager::~TelemetryManager() { Close(); }
void TelemetryManager::SetLoopThreshold(wpi::units::second_t value) {
    if (!std::isfinite(value.value()) || value.value() <= 0) throw std::invalid_argument{"Invalid loop threshold"};
    loopThreshold = value;
}
bool TelemetryManager::LoopAlertActive() const { return diagnostics && diagnostics->slow.Get(); }
void TelemetryManager::LogConsole(std::string_view message) {
    if (!diagnostics) return;
    diagnostics->messages.Append(message);
    diagnostics->console.Append(message);
}

void TelemetryManager::Start(std::optional<wpi::CANPort> port) {
    if (started) {
        return;
    }
    wpi::DataLogManager::Start();
    auto& log = wpi::DataLogManager::GetLog();
    wpi::DriverStation::StartDataLog(log, true);
    Start(port, log, wpi::nt::NetworkTableInstance::GetDefault());
}

void TelemetryManager::Start(std::optional<wpi::CANPort> port, wpi::log::DataLog& log,
                             wpi::nt::NetworkTableInstance instance, BuildInfo build) {
    if (started) return;
    constexpr auto timePath = "/ChargerLib/Match/TimeSeconds";
    constexpr auto voltsPath = "/ChargerLib/Power/BatteryVolts";
    constexpr auto disabledPath = "/ChargerLib/Robot/Disabled";
    matchTime = wpi::log::DoubleLogEntry{log, timePath, UnitMetadata::Json("seconds")};
    batteryVolts = wpi::log::DoubleLogEntry{log, voltsPath, UnitMetadata::Json("volts")};
    disabled = wpi::log::BooleanLogEntry{log, disabledPath};
    timePublisher = UnitMetadata::Publish(instance.GetDoubleTopic(timePath), "seconds");
    voltagePublisher = UnitMetadata::Publish(instance.GetDoubleTopic(voltsPath), "volts");
    disabledPublisher = instance.GetBooleanTopic(disabledPath).Publish();
    constexpr std::array names{"Commit", "Ref", "Dirty", "Timestamp", "Configuration", "Target"};
    const std::array values{build.commit, build.ref, build.dirty, build.timestamp, build.configuration, build.target};
    for (std::size_t i = 0; i < values.size(); ++i) {
        const auto path = std::format("/ChargerLib/Build/{}", names[i]);
        wpi::log::StringLogEntry entry{log, path};
        if (entry.GetIndex() != 0) {
            entry.Append(values[i]);
            entry.Finish();
        }
        metadata[i] = instance.GetStringTopic(path).Publish();
        metadata[i].Set(values[i]);
    }
    diagnostics = std::make_unique<Diagnostics>(log, instance, port.value_or(wpi::CANPort::CAN_S0));
    diagnostics->os.Write(OSVersion());
    diagnostics->version.Write(std::string_view{GetWPILibVersion()});
    diagnostics->buildVersion.Write(std::format("{} {} {}", build.commit, build.timestamp, build.configuration));
    started = true;

    if (!port) {
        return;
    }
    try {
        power.emplace(*port);
        channelCount = power->GetNumChannels();
        if (channelCount <= 0) {
            power.reset();
            wpi::DataLogManager::Log("ChargerLib: power distribution reported no channels");
            return;
        }
        constexpr auto path = "/ChargerLib/Power/ChannelAmps";
        channelAmps = wpi::log::DoubleArrayLogEntry{log, path, UnitMetadata::Json("amps")};
        currentPublisher = UnitMetadata::Publish(instance.GetDoubleArrayTopic(path), "amps");
    } catch (const std::exception& error) {
        power.reset();
        wpi::DataLogManager::Log(std::format("ChargerLib: power logging unavailable: {}", error.what()));
    }
}

void TelemetryManager::Close() {
    diagnostics.reset();
    started = false;
    // Alpha 8 DataLogEntry move assignment finishes the previous registration
    // and clears its log pointer. Calling Finish() as well would double-release it.
    matchTime = {};
    batteryVolts = {};
    disabled = {};
    channelAmps = {};
    timePublisher = {};
    voltagePublisher = {};
    disabledPublisher = {};
    currentPublisher = {};
    metadata = {};
    power.reset();
    channelCount = 0;
}

void TelemetryManager::Update() {
    Update(SystemInputs{});
}

void TelemetryManager::Update(const SystemInputs& system) {
    if (!started) {
        return;
    }
    diagnostics->Update(loopThreshold.value(), system);
    const auto time = wpi::MatchState::GetMatchTime().value();
    const bool isDisabled = wpi::RobotState::IsDisabled();
    const auto volts = wpi::RobotController::GetBatteryVoltage().value();
    matchTime.Append(time);
    timePublisher.Set(time);
    disabled.Append(isDisabled);
    disabledPublisher.Set(isDisabled);
    batteryVolts.Append(volts);
    voltagePublisher.Set(volts);
    diagnostics->Battery(volts, system.totalCurrent ? system.totalCurrent->value() :
                               power ? power->GetTotalCurrent() : -1.);
    if (power) {
        const auto currents = power->GetAllCurrents();
        if (currents.size() == static_cast<std::size_t>(channelCount) &&
            std::ranges::all_of(currents, [](double current) { return std::isfinite(current) && current >= 0.0; })) {
            channelAmps.Append(currents);
            currentPublisher.Set(currents);
        }
    }
}

}  // namespace chargerlib