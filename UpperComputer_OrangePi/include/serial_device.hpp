#pragma once

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace icar_serial {
struct Device {
    std::string path;
    std::string vendor;
    std::string product;
    bool isCh340() const {
        return vendor == "1a86" &&
               (product == "7523" || product == "5523" || product == "7522");
    }
};

inline std::string readToken(const std::filesystem::path &file) {
    std::ifstream input(file);
    std::string value;
    input >> value;
    return value;
}

inline std::vector<Device> listDevices(
    const std::filesystem::path &sysClass = "/sys/class/tty",
    const std::filesystem::path &devRoot = "/dev") {
    std::vector<Device> devices;
    std::error_code error;
    std::filesystem::directory_iterator it(sysClass, error), end;
    if (error) throw std::runtime_error("Cannot inspect " + sysClass.string() + ": " + error.message());
    for (; it != end; it.increment(error)) {
        if (error) throw std::runtime_error("USB serial enumeration failed: " + error.message());
        const std::string name = it->path().filename().string();
        if (name.rfind("ttyUSB", 0) != 0 && name.rfind("ttyACM", 0) != 0) continue;
        auto parent = std::filesystem::canonical(it->path() / "device", error);
        if (error) { error.clear(); continue; }
        Device device{(devRoot / name).string(), {}, {}};
        while (!parent.empty() && parent != parent.root_path()) {
            device.vendor = readToken(parent / "idVendor");
            device.product = readToken(parent / "idProduct");
            if (!device.vendor.empty() && !device.product.empty()) break;
            parent = parent.parent_path();
        }
        devices.push_back(device);
    }
    std::sort(devices.begin(), devices.end(), [](const Device &a, const Device &b) {
        return a.path < b.path;
    });
    return devices;
}

inline std::string resolveDevice(
    const std::string &requested, int legacyIndex = 0,
    const std::filesystem::path &sysClass = "/sys/class/tty",
    const std::filesystem::path &devRoot = "/dev") {
    if (requested.empty()) {
        if (legacyIndex < 0) throw std::runtime_error("ttyUsb must be non-negative");
        return (devRoot / ("ttyUSB" + std::to_string(legacyIndex))).string();
    }
    if (requested != "auto") return requested;
    std::vector<std::string> candidates;
    for (const auto &device : listDevices(sysClass, devRoot)) {
        if (device.isCh340()) candidates.push_back(device.path);
    }
    if (candidates.size() == 1) return candidates.front();
    if (candidates.empty()) {
        throw std::runtime_error("No CH340 serial device found. Check USB cable/power, ch341 driver and /dev/ttyUSB*. Set serial.device explicitly if needed.");
    }
    std::string message = "Multiple CH340 devices found:";
    for (const auto &path : candidates) message += " " + path;
    throw std::runtime_error(message + ". Set serial.device to the TC264 board path (/dev/serial/by-path/... is also supported).");
}
} // namespace icar_serial
