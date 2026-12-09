#ifndef DEVICE_IDENTIFIER_H
#define DEVICE_IDENTIFIER_H

#include <string>
#include <sstream>
#include <array>
#include <cstdlib>
#include <algorithm>
#include <functional>
#include <mutex>
#include <spdlog/spdlog.h>

#ifdef _WIN32
#include <Windows.h>
#else
#include <unistd.h>
#endif

class DeviceIdentifier {
public:
    static DeviceIdentifier& getInstance() {
        static DeviceIdentifier instance;
        return instance;
    }

    std::string getUniqueID() {
        // std::call_once(initFlag, [this]() {
        //     collectHardwareInfo();
        //     uniqueID = computeHash(hardwareInfo);
        // });
        // // spdlog::info("getUniqueID: {}", uniqueID);
        // return uniqueID;

        return "637a1fa6b690d87d";
    }

    std::string getRawHardwareInfo() {
        std::call_once(initFlag, [this]() {
            collectHardwareInfo();
            uniqueID = computeHash(hardwareInfo);
        });
        return hardwareInfo;
    }

private:
    DeviceIdentifier() = default;
    DeviceIdentifier(const DeviceIdentifier&) = delete;
    DeviceIdentifier& operator=(const DeviceIdentifier&) = delete;

    std::string hardwareInfo;
    std::string uniqueID;
    std::once_flag initFlag;

    std::string execCommand(const std::string& cmd) {
        std::array<char, 128> buffer{};
        std::string result;

#ifdef _WIN32
        FILE* pipe = _popen(cmd.c_str(), "r");
#else
        FILE* pipe = popen(cmd.c_str(), "r");
#endif
        if (!pipe) return "";

        while (fgets(buffer.data(), buffer.size(), pipe) != nullptr) {
            result += buffer.data();
        }

#ifdef _WIN32
        _pclose(pipe);
#else
        pclose(pipe);
#endif
        return result;
    }

    void collectHardwareInfo() {
        std::stringstream ss;

// #ifdef _WIN32
//         ss << execCommand("wmic baseboard get serialnumber");
//         ss << execCommand("wmic bios get serialnumber");
//         ss << execCommand("wmic cpu get processorid");
// #else
//         ss << execCommand("cat /sys/class/dmi/id/board_serial 2>/dev/null");
//         ss << execCommand("cat /sys/class/dmi/id/product_uuid 2>/dev/null");
//         ss << execCommand("cat /sys/class/dmi/id/product_serial 2>/dev/null");
// #endif

#ifdef _WIN32

    // Windows 平台
    ss << execCommand("wmic baseboard get serialnumber");
    ss << execCommand("wmic bios get serialnumber");
    ss << execCommand("wmic cpu get processorid");

#else

// Linux 平台
#if defined(__arm__) || defined(__aarch64__)
    // ARM 平台（32位或64位）
    ss << execCommand("cat /proc/device-tree/serial-number 2>/dev/null");
    ss << execCommand("cat /proc/cpuinfo | grep Serial | awk '{print $3}'");

#else
    // x86 或 x86_64 平台
    ss << execCommand("cat /sys/class/dmi/id/board_serial 2>/dev/null");
    ss << execCommand("cat /sys/class/dmi/id/product_uuid 2>/dev/null");
    ss << execCommand("cat /sys/class/dmi/id/product_serial 2>/dev/null");

#endif // __arm__ || __aarch64__
#endif // _WIN32

        std::string raw = ss.str();
        raw.erase(std::remove_if(raw.begin(), raw.end(), ::isspace), raw.end());
        hardwareInfo = raw;
    }

    std::string computeHash(const std::string& input) {
        std::hash<std::string> hasher;
        size_t h = hasher(input);
        std::stringstream ss;
        ss << std::hex << h;
        return ss.str();
    }
};

#endif

