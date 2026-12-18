#include "chargerlib/core/RadioStatusPoller.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <format>
#include <regex>
#include <stdexcept>
#include "wpi/net/TCPConnector.h"
#include "wpi/system/RobotController.hpp"
#include "wpi/util/Logger.hpp"
#include "wpi/util/json.hpp"

namespace chargerlib {
namespace {
using namespace std::chrono_literals;
using Json = wpi::util::json;

RadioStatusPoller::Fetch Http(std::string url) {
    if (url.empty()) {
        const int team = wpi::RobotController::GetTeamNumber();
        url = std::format("http://10.{}.{}.1/status", team / 100, team % 100);
    }
    // Numeric IPv4 only: a blocking resolver would bypass the connect deadline.
    const std::regex pattern{R"(http://((\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3}))(:([0-9]{1,5}))?(/[^\s]*))"};
    std::smatch m;
    if (url.size() > 512 || !std::regex_match(url, m, pattern)) throw std::invalid_argument{"Invalid radio URL"};
    for (int n = 2; n <= 5; ++n) {
        const auto octet = m[n].str();
        if (std::stoi(octet) > 255 || (octet.size() > 1 && octet.front() == '0'))
            throw std::invalid_argument{"Invalid radio address"};
    }
    const int port = m[7].matched ? std::stoi(m[7].str()) : 80;
    if (!port || port > 65535) throw std::invalid_argument{"Invalid radio port"};
    const auto request = std::format("GET {} HTTP/1.0\r\nHost: {}{}\r\nConnection: close\r\n\r\n",
                                     m[8].str(), m[1].str(), m[6].str());
    return [host = m[1].str(), port, request]() -> std::optional<std::string> {
        wpi::util::Logger logger;
        auto stream = wpi::net::TCPConnector::connect(host.c_str(), port, logger, 1);
        if (!stream || !stream->setBlocking(false)) return {};
        using Error = wpi::net::NetworkStream::Error;
        Error error{};
        if (stream->send(request.data(), request.size(), &error) != request.size()) return {};
        const auto end = std::chrono::steady_clock::now() + 400ms;
        std::string response;
        char chunk[2048];
        while (std::chrono::steady_clock::now() < end && response.size() < 65536) {
            error = Error::CONNECTION_CLOSED;
            const auto count = stream->receive(chunk, sizeof(chunk), &error);
            if (count) response.append(chunk, count);
            else if (error == Error::WOULD_BLOCK) std::this_thread::sleep_for(5ms);
            else {
                const auto split = response.find("\r\n\r\n");
                if (error != Error::CONNECTION_CLOSED || split == std::string::npos ||
                    !(response.starts_with("HTTP/1.0 200 ") || response.starts_with("HTTP/1.1 200 "))) return {};
                return response.substr(split + 4);
            }
        }
        return {};
    };
}

RadioStatus Parse(const std::string& body) {
    if (body.size() > 65536) return {};
    auto root = Json::parse(body);
    if (!root || !root->is_object()) return {};
    auto six = root->value("networkStatus6", nullptr);
    auto local = root->value("networkStatus24", nullptr);
    Json* net = six.is_object() ? &six : &*root;
    if (local.is_object() && (!six.is_object() || (local.value("isLinked", false) == Json{true} &&
        six.value("isLinked", false) != Json{true}))) net = &local;
    auto link = net->value("isLinked", net->value("linked", net->value("connected", nullptr)));
    if (!link.is_bool()) return {};
    auto text = [](const Json& v) { return v.is_string() ? v.get_string() : std::string{}; };
    auto number = [](const Json& v, double fallback) {
        return v.is_number() && std::isfinite(v.get_number()) ? v.get_number() : fallback;
    };
    RadioStatus s;
    s.available = true;
    s.linked = link.get_bool();
    s.mode = text(root->value("mode", root->value("radioMode", nullptr)));
    s.ssid = text(net->value("ssid", nullptr));
    s.channel = number(net->value("channel", root->value("channel", nullptr)), -1);
    s.rssi = number(net->value("signalDbm", net->value("rssi", nullptr)), -200);
    s.snr = number(net->value("signalNoiseRatio", net->value("snr", nullptr)), -200);
    s.txMbps = number(net->value("txRateMbps", net->value("txMbps", nullptr)), -1);
    s.rxMbps = number(net->value("rxRateMbps", net->value("rxMbps", nullptr)), -1);
    const auto quality = text(net->value("connectionQuality", nullptr));
    s.badLink = !s.linked || (s.rssi != -200 && s.rssi < -80) || (s.snr != -200 && s.snr < 10) ||
                quality == "poor" || quality == "warning" || quality == "bad";
    return s;
}
}

RadioStatusPoller::RadioStatusPoller(std::string url, Fetch callback)
    : fetch{callback ? std::move(callback) : Http(std::move(url))} {}

void RadioStatusPoller::Start() {
    if (worker.joinable()) return;
    worker = std::jthread{[this](std::stop_token stop) {
        std::condition_variable_any wake;
        std::mutex waitMutex;
        std::unique_lock lock{waitMutex};
        while (!stop.stop_requested()) {
            PollOnce();
            wake.wait_for(lock, stop, std::chrono::seconds{1}, [] { return false; });
        }
    }};
}

void RadioStatusPoller::PollOnce() {
    RadioStatus sample;
    try {
        if (auto body = fetch()) sample = Parse(*body);
    } catch (...) { sample = {}; }
    std::lock_guard lock{mutex};
    latest = std::move(sample);
    failures = latest.available && !latest.badLink ? 0 : std::min(3, failures + 1);
    alert.Set(failures == 3);
}

RadioStatus RadioStatusPoller::Latest() const {
    std::lock_guard lock{mutex};
    return latest;
}

bool RadioStatusPoller::AlertActive() const {
    std::lock_guard lock{mutex};
    return alert.Get();
}
}