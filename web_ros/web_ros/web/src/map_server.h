#ifndef MAP_SERVER_H
#define MAP_SERVER_H

#include <nlohmann/json.hpp>
#include <vector>
#include <string>
#include <map>
#include <unordered_set>
#include <filesystem>
#include <fstream>
#include <algorithm>
#include <rclcpp/rclcpp.hpp>

namespace fs = std::filesystem;
using json = nlohmann::json;

class MapManager {
public:
    static MapManager& getInstance() {
        static MapManager instance;
        return instance;
    }

    MapManager(const MapManager&) = delete;
    MapManager& operator=(const MapManager&) = delete;

    std::string base_path;

    std::string get_path(){
        return base_path;
    }

    void set_path(std::string path){
        base_path = path;
    }

    json manager_info;

    void loadMapFolders() {
        json map_folders = json::array();
        std::unordered_set<std::string> serial_numbers_seen;
        for (const auto& dir : fs::directory_iterator(base_path)) {
            if (fs::is_directory(dir)) {
                std::string serial_number = dir.path().filename().string();
                if (serial_numbers_seen.count(serial_number)) continue;
                serial_numbers_seen.insert(serial_number);

                json folder_info = {
                    {"serial_number", serial_number},
                    {"maps", json::array()}
                };

                for (const auto& map_dir : fs::directory_iterator(dir)) {
                    if (fs::is_directory(map_dir)) {
                        folder_info["maps"].push_back(map_dir.path().filename().string());
                    }
                }
                map_folders.push_back(folder_info);
            }
        }
        manager_info["map_folders"] = map_folders;
        RCLCPP_INFO(rclcpp::get_logger("MapManager"), "Loaded map folders successfully.");
    }

    bool loadManagerInfo() {
        std::ifstream file(base_path + "/manager.json");
        if (!file.is_open()) {
            RCLCPP_WARN(rclcpp::get_logger("MapManager"), "manager.json not found, initializing.");
            manager_info = {
                {"map_folders", json::array()},
                {"current_map", json()}
            };
            return saveManagerInfo();
        }

        try {
            file >> manager_info;
            loadMapFolders();
        } catch (const json::parse_error& e) {
            RCLCPP_ERROR(rclcpp::get_logger("MapManager"), "Failed to parse manager.json: %s", e.what());
            return false;
        }

        RCLCPP_INFO(rclcpp::get_logger("MapManager"), "Loaded manager.json successfully.");
        return true;
    }

    bool saveManagerInfo() {
        try {
            if (!fs::exists(base_path)) {
                fs::create_directories(base_path);
                printf("文件不存在 创建 %s\r\n", base_path.c_str());
            }
            loadMapFolders();
            std::ofstream file(base_path + "/manager.json");
            file << manager_info.dump(4);
            RCLCPP_INFO(rclcpp::get_logger("MapManager"), "Saved manager.json successfully.");
        } catch (const std::exception& e) {
            RCLCPP_ERROR(rclcpp::get_logger("MapManager"), "Failed to save manager.json: %s", e.what());
            return false;
        }
        return true;
    }

    bool getCurrentMap(std::string& serial_number, std::string& map_id) {
        if (manager_info.contains("current_map")) {
            const auto& current_map = manager_info["current_map"];
            if (current_map.contains("serial_number") && current_map.contains("map_id")) {
                serial_number = current_map["serial_number"];
                map_id = current_map["map_id"];
                return true;
            }
        }
        RCLCPP_WARN(rclcpp::get_logger("MapManager"), "No current map set.");
        return false;
    }

    bool copyFileSet(const std::string& src_dir, const std::string& dest_dir,
                     const std::vector<std::string>& filenames) {
        try {
            if (!fs::exists(dest_dir)) {
                fs::create_directories(dest_dir);
            }
            for (const auto& name : filenames) {
                fs::path src = src_dir + "/" + name;
                fs::path dst = dest_dir + "/" + name;
                if (!fs::exists(src)) {
                    RCLCPP_ERROR(rclcpp::get_logger("MapManager"), "Source file not found: %s", src.c_str());
                    return false;
                }
                if (fs::exists(dst)) fs::remove(dst);
                fs::copy(src, dst, fs::copy_options::overwrite_existing);
                RCLCPP_INFO(rclcpp::get_logger("MapManager"), "Copied: %s", dst.c_str());
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(rclcpp::get_logger("MapManager"), "Copy error: %s", e.what());
            return false;
        }
        return true;
    }

    bool copyPgmFile(const std::string& src_dir, const std::string& dest_dir) {
        return copyFileSet(src_dir, dest_dir, {"map.pgm", "map.yaml"});
    }

    bool copyPcdFile(const std::string& src_dir, const std::string& dest_dir) {
        return copyFileSet(src_dir, dest_dir, {"scans.pcd", "pose.txt"});
    }

    bool setCurrentMap(const std::string& serial_number, const std::string& map_id) {
        manager_info["current_map"] = 
        {
            {"serial_number", serial_number},
            {"map_id", map_id}
        };
        if (saveManagerInfo()) 
        {
            RCLCPP_INFO(rclcpp::get_logger("MapManager"), "Set current map to %s/%s", serial_number.c_str(), map_id.c_str());
            return true;
        }
        return false;
    }

private:
    MapManager() = default;
};

#endif // MAP_SERVER_H
